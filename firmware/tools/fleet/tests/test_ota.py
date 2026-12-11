"""Тесты OTA-клиента (tools/fleet/ota.py): надёжная отправка FILE_*,
ретрансмиссии при потерях ACK, отказ приёмника."""

import struct
import unittest
import zlib
from unittest import mock

import _ctx  # noqa: F401
import ota
from blimpnet import codec

TARGET = 0x0011
IMAGE = bytes((i * 31 + 7) & 0xFF for i in range(5000))


class FakeLink:
    """Фейковый serial шлюза + эфир с узлом-приёмником (семантика ota.cpp).

    Чанки принимаются по offset (как OtaAccumulator в net_ota.hpp): повтор
    уже записанного не пишется, ответ — текущий прогресс (issue #22).
    """

    def __init__(self, drop_first_chunk_reply: bool = False,
                 reject: bool = False):
        self.rx = bytearray()      # байты для PC (read)
        self.bridged = False
        self.image = bytearray()
        self.expect_size = 0
        self.expect_crc = 0
        self.got_end = False
        self.chunks = 0
        self.seen: set[tuple[int, int]] = set()  # дедуп (src, seq) как в ядре
        self.drop = drop_first_chunk_reply
        self.reject = reject

    # -- serial API
    def write(self, data: bytes) -> int:
        if not self.bridged:
            if b"bridge" in data:
                self.bridged = True
                self.rx += b"bridge: ok - raw\n"
            return len(data)
        return self._on_air(data)

    def read(self, n: int = 1) -> bytes:
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def reset_input_buffer(self) -> None:
        self.rx.clear()

    def flush(self) -> None:
        pass

    def close(self) -> None:
        pass

    # -- «эфир»: ответы узлом-приёмником
    def _on_air(self, data: bytes) -> int:
        for f in self._frames(data):
            self._reply(codec.encode_frame(self._handle(f)))
        return len(data)

    @staticmethod
    def _frames(data: bytes):
        buf = data
        while buf:
            f = codec.decode_frame(buf)
            if f is None:
                break
            yield f
            buf = buf[11 + f.len + 2:]

    def _handle(self, f: codec.Frame) -> codec.Frame:
        ack = codec.Frame(src=TARGET, dst=0, ttl=8,
                          type=int(codec.MsgType.ACK), seq=f.seq)
        key = (f.src, f.seq)
        if key in self.seen:
            return ack            # дубликат-ретрансмиссия: пере-ACK без обработки
        self.seen.add(key)
        if f.type == codec.MsgType.FILE_START:
            _, self.expect_size, self.expect_crc = struct.unpack(
                "<BII", f.payload[:9])
            self.image.clear()
        elif f.type == codec.MsgType.FILE_CHUNK:
            offset = int.from_bytes(f.payload[:4], "little")
            data = f.payload[4:]
            if offset == len(self.image):
                self.image += data
                self.chunks += 1
            # иначе — повтор/дырка (семантика net_ota.hpp): данные не пишем,
            # но прогресс отвечаем (клиент ресинхронизируется по written)
            prog = codec.Frame(src=TARGET, dst=0, ttl=8,
                               type=int(codec.MsgType.FILE_END))
            prog.payload = struct.pack("<BI", 0, len(self.image)) + b"\x00"
            if self.drop:          # ответ на чанк теряется целиком
                self.drop = False
                return codec.Frame()  # мусор вместо ACK (прогресс не шлём)
            self._reply(codec.encode_frame(prog))
        elif f.type == codec.MsgType.FILE_END:
            self.got_end = True
            ok = (len(self.image) == self.expect_size
                  and zlib.crc32(self.image) & 0xFFFFFFFF == self.expect_crc)
            status = 5 if (self.reject or not ok) else 0
            resp = codec.Frame(src=TARGET, dst=0, ttl=8,
                               type=int(codec.MsgType.FILE_END))
            resp.payload = struct.pack("<BI", status,
                                       len(self.image)) + b"\x00"
            self._reply(codec.encode_frame(resp))
        return ack

    def _reply(self, raw: bytes) -> None:
        self.rx += raw


class TestOtaSender(unittest.TestCase):
    def _run(self, link, image=IMAGE):
        with mock.patch.object(ota.safeio, "open_checked", return_value=link):
            ota.ota_update("/dev/ttyACM0", TARGET, image, log=lambda m: None)
        return link

    def test_happy_path(self):
        link = self._run(FakeLink())
        self.assertEqual(bytes(link.image), IMAGE)      # образ цел
        self.assertEqual(len(link.image), 5000)
        self.assertTrue(link.got_end)
        self.assertEqual(link.chunks, -(-5000 // ota.CHUNK_DATA))

    def test_chunk_reply_retry(self):
        # Ответ на чанк теряется (issue #22): в режиме «отправь-жди» (окно 1)
        # клиент повторяет чанк НОВЫМ seq; приёмник (идемпотентно, как
        # net_ota) не задваивает данные и отвечает текущим прогрессом
        with mock.patch.object(ota.OtaSender, "kWindow", 1):
            link = self._run(FakeLink(drop_first_chunk_reply=True))
        self.assertEqual(bytes(link.image), IMAGE)
        self.assertEqual(link.chunks, -(-5000 // ota.CHUNK_DATA))

    def test_receiver_rejects(self):
        with self.assertRaises(ota.OtaError):
            self._run(FakeLink(reject=True))

    def test_no_bridge(self):
        class DeadLink(FakeLink):
            def write(self, data):
                return len(data)   # молчит
        with self.assertRaises(ota.OtaError):
            self._run(DeadLink())

    def test_empty_image(self):
        with self.assertRaises(ota.OtaError):
            self._run(FakeLink(), image=b"")


if __name__ == "__main__":
    unittest.main()
