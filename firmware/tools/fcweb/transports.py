"""Транспорты FC-конфигуратора: USB (прямой serial-порт FC) и blimpnet
(через шлюз-узел esp1, его консоль 115200).

FcTransport — общая граница: наружу/внутрь идёт РОВНО MAVLink-поток FC
(как из USB CDC борта), вся транспортная обвязка скрыта за ней.

BlimpnetTransport — обвязка консоли узла-шлюза (docs/p2p-network.md,
handoff-fc-configurator «Ловушки»):
  - PC -> FC: команды `tx 0x0001 0x10 01<hex>` — blimpnet-сообщение TELEMETRY
    с куском MAVLink внутри (контракт net_mavlink_bridge.hpp); куски <= 110 Б
    (буфер строки консоли 256), FC собирает поток из кусков;
  - FC -> PC: команда `ask 0x0001 x` — RPC-запрос шлюза к FC (MavlinkTunnel
    в прошивке): ответ RPC печатается в консоль hex-текстом (это ЕДИНСТВЕННЫЙ
    канал «FC -> PC» через такой шлюз: payload TELEMETRY в консоль не
    попадают, а режим `bridge` консоли уходит в ESP-NOW и FC не достигает);
  - служебные строки консоли (`rx: type=...`, `tx -> ...`, «нет ответа»)
    разбираются в статистику/журнал и не мешают данным.

Потокобезопасность: write() копирует байты в очередь (не блокирует),
фоновый поток владеет портом и опрашивает туннель (~10-15 Гц).

Фрейминг консоли: каждая команда завершается промптом ("\n> "); маркер
именно такой (в выводе есть «-> », поэтому одиночный "> ") — рабочий
цикл ждёт РОВНО столько блоков, сколько команд отправил (каждая tx-
инъекция тоже даёт блок-эхо) — это и flow control, и синхронизация.
"""

from __future__ import annotations

import re
import threading
import time
from collections import deque

# ---------------------------------------------------------------- константы

USB_BAUD = 115200
BLIMPNET_BAUD = 115200

# Узлы стенда (docs/p2p-network.md; handoff-fc-configurator «Допущения» №6).
FC_NODE_ID = 0x0001
GATEWAY_NODE_ID = 0x0012

# Порт строки консоли шлюза — 256 Б; `tx 0x0001 0x10 ` + hex(1+len) + \n.
# Кусок MAVLink-потока в одном tx: 110 Б (с запасом).
TX_CHUNK = 110

# Период опроса возвратного канала, с (RPC round-trip ~60-110 мс).
POLL_PERIOD_S = 0.0

# Сколько RPC-опросов конвейером за цикл (шлюз выполняет последовательно).
ASK_PIPELINE = 2

# Максимум tx-инъекций за цикл: консоль шлюза выполняет команды
# последовательно и ВХОДНОЙ буфер UART0 (4 КБ) переполняется при всплеске
# строк, пока консоль занята блокирующим `ask` (проверено на стенде:
# фронт из десятков строк терял команды). Остальное — следующим циклом.
MAX_TX_PER_CYCLE = 4

# Ожидание ответа `ask` (команда консоли ждёт RPC до 3 с).
ASK_TIMEOUT_S = 3.5

# Хвост журнала служебных строк консоли.
LOG_LIMIT = 100

# Строка `rx: type=0x10 src=0x0001 len=55` (телеметрия FC, увиденная шлюзом).
_RX_LINE_RE = re.compile(
    r"^rx: type=0x([0-9A-Fa-f]{2}) src=0x([0-9A-Fa-f]{1,4}) len=(\d+)")
# Строка ответа RPC: только hex (пустая — пустой поток).
_HEX_LINE_RE = re.compile(r"^[0-9a-f]*$")

# Конец блока вывода команды консоли: пустая строка + промпт.
_PROMPT_MARK = b"\n> "


class TransportError(Exception):
    """Ошибка транспорта (порт занят/отвалился/не отвечает)."""


class FcTransport:
    """Граница «MAVLink-поток FC» (интерфейс, наследники — ниже)."""

    kind = "?"

    def open(self) -> None:  # pragma: no cover - интерфейс
        raise NotImplementedError

    def close(self) -> None:  # pragma: no cover - интерфейс
        raise NotImplementedError

    def read(self) -> bytes:
        """Накопленный входящий MAVLink-поток (может быть пустым)."""
        return b""

    def write(self, data: bytes) -> None:
        """Отправить кусок исходящего MAVLink-потока (не блокирует)."""

    def stats(self) -> dict:
        """Счётчики транспорта (rx/tx байт, пакеты, ошибки, ссылки)."""
        return {}


# ---------------------------------------------------------------- USB


class UsbTransport(FcTransport):
    """Прямой serial-порт FC (USB CDC «Blimp FC», MAVLink-поток 115200)."""

    kind = "usb"

    def __init__(self, port_path: str, baud: int = USB_BAUD,
                 serial_factory=None) -> None:
        self.port_path = port_path
        self.baud = baud
        self._serial_factory = serial_factory
        self._ser = None
        self._rx_bytes = 0
        self._tx_bytes = 0
        self._errors = 0

    def open(self) -> None:
        if self._ser is not None:
            return
        factory = self._serial_factory or _default_serial_factory()
        try:
            self._ser = factory(self.port_path, self.baud, timeout=0.05)
        except Exception as e:  # noqa: BLE001 - транспорт оборачивает
            raise TransportError(f"не удалось открыть {self.port_path}: {e}") from e

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None

    def read(self) -> bytes:
        if self._ser is None:
            return b""
        try:
            data = self._ser.read(4096)
        except Exception as e:  # noqa: BLE001
            self._errors += 1
            raise TransportError(f"ошибка чтения {self.port_path}: {e}") from e
        self._rx_bytes += len(data)
        return data

    def write(self, data: bytes) -> None:
        if self._ser is None:
            return
        try:
            self._ser.write(data)
        except Exception as e:  # noqa: BLE001
            self._errors += 1
            raise TransportError(f"ошибка записи {self.port_path}: {e}") from e
        self._tx_bytes += len(data)

    def stats(self) -> dict:
        return {
            "port": self.port_path,
            "baud": self.baud,
            "rx_bytes": self._rx_bytes,
            "tx_bytes": self._tx_bytes,
            "errors": self._errors,
        }


# ---------------------------------------------------------------- blimpnet


class BlimpnetTransport(FcTransport):
    """Транспорт blimpnet через консоль узла-шлюза esp1 (см. докстринг)."""

    kind = "blimpnet"

    def __init__(self, port_path: str, baud: int = BLIMPNET_BAUD,
                 node_id: int = FC_NODE_ID,
                 gateway_id: int = GATEWAY_NODE_ID,
                 serial_factory=None, poll_period: float = POLL_PERIOD_S) -> None:
        self.port_path = port_path
        self.baud = baud
        self.node_id = node_id
        self.gateway_id = gateway_id
        self.poll_period = poll_period
        self._serial_factory = serial_factory

        self._ser = None
        self._rx = bytearray()
        self._tx = bytearray()
        self._lock = threading.Lock()
        self._io_lock = threading.Lock()  # сериализация записи в порт
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

        self._rx_bytes = 0       # байт MAVLink из возвратного канала
        self._tx_bytes = 0       # байт MAVLink в tx-инъекции
        self._asks_ok = 0
        self._asks_failed = 0
        self._gw_msgs = 0        # сообщений FC, увиденных шлюзом (rx:-строки)
        self._gw_by_type: dict[str, int] = {}
        self._errors = 0
        self._last_error = ""
        self._log: deque[str] = deque(maxlen=LOG_LIMIT)
        self._carry = bytearray()  # хвост потока консоли между циклами
        self._blocks = 0           # завершённых блоков команд (синхронизация)

    # -- жизненный цикл

    def open(self) -> None:
        if self._ser is not None:
            return
        factory = self._serial_factory or _default_serial_factory()
        try:
            self._ser = factory(self.port_path, self.baud, timeout=0.02)
        except Exception as e:  # noqa: BLE001
            raise TransportError(f"не удалось открыть {self.port_path}: {e}") from e
        self._sync_console()
        self._stop.clear()
        self._thread = threading.Thread(target=self._worker, daemon=True,
                                        name="fcweb-blimpnet")
        self._thread.start()

    def close(self) -> None:
        # Сначала — выгрузка очереди (например, safety-release из disconnect):
        # СИНХРОННО пишем остаток сами (не дожидаясь потока — его цикл может
        # ждать медленный RPC round-trip), затем останавливаем поток.
        with self._lock:
            out = bytes(self._tx)
            self._tx.clear()
        for off in range(0, len(out), TX_CHUNK):
            chunk = out[off:off + TX_CHUNK]
            payload = b"\x01" + chunk
            try:
                self._write_raw(
                    f"tx 0x{self.node_id:04X} 0x10 {payload.hex()}\n"
                    .encode("ascii"))
                self._tx_bytes += len(chunk)
            except TransportError:
                break  # порт уже мёртв — выгрузить некуда
        self._stop.set()
        thread = self._thread
        self._thread = None
        if thread is not None:
            thread.join(timeout=2.0)
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None

    # -- граница FcTransport

    def read(self) -> bytes:
        with self._lock:
            data = bytes(self._rx)
            self._rx.clear()
        return data

    def write(self, data: bytes) -> None:
        with self._lock:
            self._tx.extend(data)

    def stats(self) -> dict:
        with self._lock:
            pending_tx = len(self._tx)
            gw_by_type = dict(self._gw_by_type)
        return {
            "port": self.port_path,
            "baud": self.baud,
            "node_id": self.node_id,
            "gateway_id": self.gateway_id,
            "rx_bytes": self._rx_bytes,
            "tx_bytes": self._tx_bytes,
            "asks_ok": self._asks_ok,
            "asks_failed": self._asks_failed,
            "gw_msgs": self._gw_msgs,
            "gw_by_type": gw_by_type,
            "pending_tx": pending_tx,
            "errors": self._errors,
            "last_error": self._last_error,
        }

    def log_tail(self) -> list[str]:
        """Последние служебные строки консоли (диагностика)."""
        return list(self._log)

    # -- консоль шлюза

    def _write_raw(self, data: bytes) -> None:
        # Запись сериализована: close() может писать из чужого потока
        # (синхронная выгрузка release) — строки консоли не должны
        # перемешиваться (REV-fix1 NIT-6).
        with self._io_lock:
            ser = self._ser
            if ser is None:
                raise TransportError("порт закрыт")
            ser.write(data)

    def _read_raw(self) -> bytes:
        ser = self._ser
        if ser is None:
            return b""
        try:
            return ser.read(4096) or b""
        except Exception as e:  # noqa: BLE001
            self._errors += 1
            self._last_error = f"чтение: {e}"
            return b""

    def _sync_console(self) -> None:
        """Привести консоль к известному состоянию: дренаж + маркер промпта."""
        assert self._ser is not None
        try:
            self._ser.reset_input_buffer()
        except Exception:  # noqa: BLE001 - фейковый порт в тестах
            pass
        self._write_raw(b"\n")
        deadline = time.monotonic() + 2.0
        buf = bytearray()
        while time.monotonic() < deadline:
            buf.extend(self._read_raw())
            if _PROMPT_MARK in buf or buf.startswith(b"> "):
                self._carry.clear()
                self._blocks = 0
                return
        raise TransportError(
            f"консоль {self.port_path} не отвечает промптом '> ' (не esp1?)")

    def _worker(self) -> None:
        """Фоновый поток: инъекции tx + опрос возвратного канала."""
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                self._cycle()
            except TransportError:
                break  # порт умер — фиксируем в stats, выходим
            elapsed = time.monotonic() - started
            self._stop.wait(max(0.0, self.poll_period - elapsed))

    def _cycle(self) -> None:
        # 1) Исходящий MAVLink-поток -> инъекции `tx` (TELEMETRY «внутри»).
        commands = self._flush_tx()

        # 2) Опрос возвратного канала: конвейер из ASK_PIPELINE команд
        # `ask <id> x` (шлюз выполняет их последовательно, ответы — блоками:
        # пропускная способность ограничена RPC round-trip, а не паузами).
        ask_line = f"ask 0x{self.node_id:04X} x\n".encode("ascii")
        for _ in range(ASK_PIPELINE):
            self._write_raw(ask_line)
        commands += ASK_PIPELINE
        self._wait_blocks(commands)

    def _flush_tx(self) -> int:
        """Выгрузить tx-очередь строками консоли; возвращает число строк."""
        with self._lock:
            take = min(len(self._tx), MAX_TX_PER_CYCLE * TX_CHUNK)
            out = bytes(self._tx[:take])
            del self._tx[:take]
        commands = 0
        for off in range(0, len(out), TX_CHUNK):
            chunk = out[off:off + TX_CHUNK]
            payload = b"\x01" + chunk  # подтип TELEMETRY: MAVLink внутри
            line = f"tx 0x{self.node_id:04X} 0x10 {payload.hex()}\n"
            self._write_raw(line.encode("ascii"))
            self._tx_bytes += len(chunk)
            commands += 1
        return commands

    def _wait_blocks(self, commands: int) -> None:
        """Дождаться блоков вывода для отправленных команд (flow control).

        Срочные данные в tx-очереги выгружаются ПРЯМО В ОЖИДАНИИ (иначе
        safety-release/инъекции ждали бы конца медленного RPC round-trip).
        """
        target = self._blocks + commands
        deadline = time.monotonic() + ASK_TIMEOUT_S
        while self._blocks < target and time.monotonic() < deadline \
                and not self._stop.is_set():
            self._carry.extend(self._read_raw())
            self._drain_blocks()
            target += self._flush_tx()  # срочная выгрузка + её блоки
            if self._blocks < target:
                time.sleep(0.002)
        if self._blocks < target and not self._stop.is_set():
            self._asks_failed += 1
            self._last_error = "консоль не отвечает (нет промптов)"

    def _drain_blocks(self) -> None:
        """Разобрать завершённые блоки консоли (до маркера промпта)."""
        while True:
            idx = self._carry.find(_PROMPT_MARK)
            if idx < 0:
                return
            block = bytes(self._carry[:idx])
            del self._carry[:idx + len(_PROMPT_MARK)]
            self._blocks += 1
            self._demux(block)

    def _demux(self, block: bytes) -> None:
        """Строки блока: hex -> данные, rx: -> статистика, прочее -> журнал."""
        got_data = False
        for raw in block.split(b"\n"):
            line = raw.strip().lstrip(b">").strip()
            if not line:
                continue  # пустая строка (пустой ответ) или мусор
            text = line.decode("ascii", "replace")
            match = _RX_LINE_RE.match(text)
            if match:
                self._gw_msgs += 1
                key = f"0x{int(match.group(1), 16):02X}"
                self._gw_by_type[key] = self._gw_by_type.get(key, 0) + 1
                continue
            if _HEX_LINE_RE.match(text) and len(text) % 2 == 0:
                data = bytes.fromhex(text)
                with self._lock:
                    self._rx.extend(data)
                self._rx_bytes += len(data)
                got_data = True
                continue
            if text.startswith("err "):
                self._errors += 1
                self._last_error = text
            elif text.startswith("нет ответа"):
                self._asks_failed += 1
                self._last_error = text
            self._log.append(text)
        if got_data or not block.strip():
            self._asks_ok += 1  # ответ туннеля получен (данные или пусто)


def _default_serial_factory():
    """Ленивый импорт pyserial (не нужен юнит-тестам с фейковым портом)."""
    try:
        import serial  # noqa: PLC0415 - лениво
    except ImportError as e:  # pragma: no cover
        raise TransportError("нужен pyserial (firmware/requirements.txt)") from e

    def factory(port_path: str, baud: int, timeout: float):
        return serial.Serial(port_path, baud, timeout=timeout)

    return factory
