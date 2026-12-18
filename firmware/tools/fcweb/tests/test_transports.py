"""Тесты транспортов fcweb: UsbTransport (прямой поток) и BlimpnetTransport
(консоль шлюза esp1: tx-инъекции, ask-опрос, разбор служебных строк)."""

import threading
import time

import mavcodec
import pytest
from transports import (BlimpnetTransport, TransportError, UsbTransport)


class FakeSerial:
    """Фейковый serial-порт: запись — в written, чтение — из очереди."""

    def __init__(self, on_write=None):
        self.written = bytearray()
        self._chunks = []
        self._on_write = on_write
        self.closed = False
        self._lock = threading.Lock()

    def read(self, n):
        with self._lock:
            if self._chunks:
                chunk = self._chunks[0][:n]
                self._chunks[0] = self._chunks[0][len(chunk):]
                if not self._chunks[0]:
                    self._chunks.pop(0)
                return chunk
        return b""

    def write(self, data):
        self.written.extend(data)
        if self._on_write:
            self._on_write(self, data)
        return len(data)

    def close(self):
        self.closed = True

    def reset_input_buffer(self):
        with self._lock:
            self._chunks.clear()

    def feed(self, data: bytes):
        with self._lock:
            self._chunks.append(bytes(data))


class ConsoleEmu:
    """Эмулятор консоли esp1: каждая команда — блок вывода + промпт '\\n> '."""

    def __init__(self, pull_hex: str = ""):
        self.pull_hex = pull_hex
        self.commands = []
        self.ser = FakeSerial(on_write=self._on_write)
        self._partial = b""

    def _on_write(self, ser, data):
        self._partial += data
        while b"\n" in self._partial:
            line, self._partial = self._partial.split(b"\n", 1)
            self._dispatch(ser, line.strip())

    def _dispatch(self, ser, line: bytes):
        self.commands.append(line)
        if line.startswith(b"tx "):
            ser.feed("tx -> 0x0001 type=0x10 seq 1 (33 Б)\r\n> ".encode())
        elif line.startswith(b"ask "):
            noise = b"rx: type=0x10 src=0x0001 len=55\r\n"
            resp = self.pull_hex.encode() + b"\r\n"
            ser.feed(noise + resp + b"> ")
        elif line == b"":
            ser.feed(b"> ")
        else:
            ser.feed("неизвестная команда (help)\r\n> ".encode())


def make_factory(emu_or_serial):
    ser = emu_or_serial.ser if isinstance(emu_or_serial, ConsoleEmu) \
        else emu_or_serial

    def factory(port_path, baud, timeout):
        return ser

    return factory


def wait_for(predicate, timeout=2.0, message="условие не выполнено"):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError(message)


# ---------------------------------------------------------------- USB


def test_usb_passthrough():
    ser = FakeSerial()
    tr = UsbTransport("/dev/ttyACM1", serial_factory=make_factory(ser))
    tr.open()
    tr.write(b"\xfd\x01\x02")
    assert bytes(ser.written) == b"\xfd\x01\x02"
    ser.feed(b"\x10\x20")
    assert tr.read() == b"\x10\x20"
    ser.feed(b"\x33")
    assert tr.read() == b"\x33"
    assert tr.stats()["tx_bytes"] == 3
    assert tr.stats()["rx_bytes"] == 3
    tr.close()
    assert ser.closed


def test_usb_open_error_wrapped():
    def factory(port, baud, timeout):
        raise OSError("no such port")

    tr = UsbTransport("/dev/none", serial_factory=factory)
    with pytest.raises(TransportError):
        tr.open()


# ---------------------------------------------------------------- blimpnet


def test_blimpnet_open_syncs_prompt():
    emu = ConsoleEmu()
    tr = BlimpnetTransport("/dev/ttyACM0", serial_factory=make_factory(emu),
                           poll_period=0.01)
    tr.open()
    assert b"\n" in bytes(emu.ser.written)  # синхронизация промптом
    tr.close()


def test_blimpnet_write_tx_injection():
    emu = ConsoleEmu()
    tr = BlimpnetTransport("/dev/ttyACM0", serial_factory=make_factory(emu),
                           poll_period=0.01)
    tr.open()
    frame = mavcodec.encode("PARAM_REQUEST_LIST", {"target_system": 1,
                                                   "target_component": 0})
    tr.write(frame)
    wait_for(lambda: any(c.startswith(b"tx ") for c in emu.commands))
    tx_lines = [c for c in emu.commands if c.startswith(b"tx ")]
    assert len(tx_lines) >= 1
    # Формат: tx 0x0001 0x10 01<hex> — payload = подтип 0x01 + MAVLink
    prefix = b"tx 0x0001 0x10 01"
    assert tx_lines[0].startswith(prefix)
    payload = bytes.fromhex(tx_lines[0][len(prefix):].decode())
    assert payload == frame
    assert tr.stats()["tx_bytes"] == len(frame)
    tr.close()


def test_blimpnet_write_chunks_long_stream():
    emu = ConsoleEmu()
    tr = BlimpnetTransport("/dev/ttyACM0", serial_factory=make_factory(emu),
                           poll_period=0.01)
    tr.open()
    stream = bytes(range(256)) * 2  # 512 Б -> 5 чанков по 110
    tr.write(stream)
    wait_for(lambda: len([c for c in emu.commands if c.startswith(b"tx ")]) >= 5)
    tx_lines = [c for c in emu.commands if c.startswith(b"tx ")]
    assert len(tx_lines) == 5
    prefix = b"tx 0x0001 0x10 01"  # в префиксе уже учтён байт подтипа 0x01
    chunks = [bytes.fromhex(c[len(prefix):].decode()) for c in tx_lines]
    joined = b"".join(chunks)
    assert joined == stream
    tr.close()


def test_blimpnet_read_pull_hex():
    emu = ConsoleEmu(pull_hex="fd090102aabb")
    tr = BlimpnetTransport("/dev/ttyACM0", serial_factory=make_factory(emu),
                           poll_period=0.01)
    tr.open()
    wait_for(lambda: tr.stats()["rx_bytes"] >= 6)
    assert tr.read() == bytes.fromhex("fd090102aabb")
    assert tr.stats()["asks_ok"] >= 1
    tr.close()


def test_blimpnet_gateway_rx_lines_counted():
    emu = ConsoleEmu(pull_hex="")
    tr = BlimpnetTransport("/dev/ttyACM0", serial_factory=make_factory(emu),
                           poll_period=0.01)
    tr.open()
    wait_for(lambda: tr.stats()["gw_msgs"] >= 1)
    stats = tr.stats()
    assert stats["gw_by_type"].get("0x10", 0) >= 1
    tr.close()


def test_blimpnet_error_line_counted():
    class ErrEmu(ConsoleEmu):
        def _dispatch(self, ser, line):
            self.commands.append(line)
            if line.startswith(b"ask "):
                ser.feed(b"err hex\r\n> ")
            elif line.startswith(b"tx "):
                ser.feed(b"tx -> ok\r\n> ")
            else:
                ser.feed(b"> ")

    emu = ErrEmu()
    tr = BlimpnetTransport("/dev/ttyACM0", serial_factory=make_factory(emu),
                           poll_period=0.01)
    tr.open()
    wait_for(lambda: tr.stats()["errors"] >= 1)
    assert tr.stats()["last_error"] == "err hex"
    tr.close()


def test_blimpnet_prompt_resync_with_noise():
    """Мусор/бут-лог перед промптом не ломает синхронизацию."""
    def respond(ser, data):
        if data == b"\n":
            ser.feed(b"I (123) boot: ...\r\nblimp node console ready (help)\r\n> ")

    ser = FakeSerial(on_write=respond)
    tr = BlimpnetTransport("/dev/ttyACM0", serial_factory=make_factory(ser),
                           poll_period=0.01)
    tr.open()  # синхронизация проходит через мусор
    tr.close()


def test_blimpnet_close_flushes_pending_tx():
    """close() выгружает очередь ДО остановки потока: safety-release из
    disconnect() не должен теряться (REV MAJOR-2)."""
    emu = ConsoleEmu()
    tr = BlimpnetTransport("/dev/ttyACM0", serial_factory=make_factory(emu),
                           poll_period=0.01)
    tr.open()
    frame = mavcodec.encode("RC_CHANNELS_OVERRIDE", {
        "target_system": 1, "target_component": 1,
        **{f"chan{i}_raw": 65535 for i in range(1, 19)},
        "chan3_raw": 1000, "chan5_raw": 1000})
    tr.write(frame)
    tr.close()  # сразу — без паузы: кадр должен уйти в консоль
    assert any(c.startswith(b"tx ") for c in emu.commands), \
        "очередь не выгружена при close()"


def test_blimpnet_close_stops_worker():
    emu = ConsoleEmu()
    tr = BlimpnetTransport("/dev/ttyACM0", serial_factory=make_factory(emu),
                           poll_period=0.01)
    tr.open()
    wait_for(lambda: any(c.startswith(b"ask ") for c in emu.commands))
    tr.close()
    count = len(emu.commands)
    time.sleep(0.1)
    assert len(emu.commands) == count  # поток остановлен
    assert emu.ser.closed
