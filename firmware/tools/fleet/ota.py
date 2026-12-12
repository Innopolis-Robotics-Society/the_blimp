"""fleet ota — прошивка узла blimpnet по воздуху через шлюз-соседа.

Путь образа: PC --(UART, мост `bridge`)--> шлюз --(ESP-NOW, flood)--> узел.

PC работает как узел 0x0000 («база», адресация docs/p2p-network.md) на
зеркале протокола tools/blimpnet: кадры FILE_START/FILE_CHUNK/FILE_END с
need_ack и ретрансмиссиями, ответ — FILE_END-статусом. Приёмник (esp/main/
ota.cpp) проверяет crc32 и переключает OTA-слот; битый образ не стартует.

Скорость ограничена консолью шлюза (115200): образ ~770 КБ — около минуты.

Восстановление (issue #22, «OTA глохнет после ~9 обменов»): продвижение окна
идёт по прикладному прогрессу приёмника (cumulative `written`), а НЕ по ACK
ядра (на стенде ACK терялись при живых данных). Потерянный ответ-прогресс
восстанавливается ПОВТОРОМ ЧАНКА С НОВЫМ seq: повтор ядра с тем же seq
приёмник пере-ACK'ает, но приложение его не видит (дедуп) — прогресс бы
замёрз навсегда. Повтор с новым seq доходит до приложения: приёмник
идемпотентен (net_ota.hpp: Status::Duplicate) и отвечает текущим written —
окно двигается с места обрыва. END повторяется так же (ответ кэшируется
приёмником до ребута)."""

from __future__ import annotations

import struct
import sys
import time
import zlib
from pathlib import Path

# Зеркало протокола (tools/blimpnet) и ядро инструментов (tools/fleet).
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import blimpnet.codec as codec  # noqa: E402
import blimpnet.transports as transports  # noqa: E402

import nodeconsole  # noqa: E402
import safeio  # noqa: E402

CONSOLE_BAUD = nodeconsole.CONSOLE_BAUD
PC_NODE_ID = 0x0000   # «база» — наш node id в сети
TTL = 8
CHUNK_DATA = 235      # данных в чанке (payload кадра <= 240 Б)
ACK_TIMEOUT = 0.6     # ожидание ACK на кадр, с
ACK_RETRIES = 4       # всего передач кадра (как в ядре: 3x500 мс + запас)
STATUS_TIMEOUT = 5.0  # ожидание FILE_END-статуса после последнего чанка
START_SETTLE_S = 1.5  # после START: цель стирает OTA-слот (WiFi глухой)
STALL_TIMEOUT = 15.0  # тишина прогресса: честный отказ вместо вечного цикла


class OtaError(RuntimeError):
    """Ошибка прошивки (шлюз/связь/отказ приёмника)."""


class OtaSender:
    """Клиентская сторона переноса: надёжная отправка FILE_* одному узлу.

    Оконная передача (окно kWindow): следующие чанки уходят, не дожидаясь
    ACK предыдущего; подтверждения — ПРИКЛАДНЫЙ ПРОГРЕСС приёмника
    (cumulative written). Неподтверждённые кадры повторяются С НОВЫМ seq
    (см. module-докстринг): приложение приёмника видит повтор и отвечает
    текущим прогрессом. kWindow=1 — режим «отправь-жди».
    """

    kWindow = 4

    def __init__(self, transport, target: int, log=print):
        self.t = transport
        self.target = target
        self.log = log
        self.seq = 0
        self.status_frame: codec.Frame | None = None  # пойманный FILE_END-статус
        self.status_log: list[tuple[float, codec.Frame]] = []  # (время приёма, кадр)
        self.acked: set[int] = set()  # подтверждённые seq

    def _next_seq(self) -> int:
        self.seq = (self.seq + 1) & 0xFFFF
        return self.seq

    def _drain(self) -> None:
        """Собрать входящее: ACK -> acked, FILE_END-статус/прогресс -> последний."""
        now = time.time()
        for r in self.t.poll():
            if (r.type == codec.MsgType.ACK and r.src == self.target
                    and r.seq not in self.acked):
                self.acked.add(r.seq)
            elif (r.type == codec.MsgType.FILE_END and r.src == self.target
                    and r.len >= 5):
                self.status_frame = r  # всегда самый свежий
                self.status_log.append((now, r))

    def _send_reliable(self, msg_type: int, payload: bytes) -> bool:
        """Отправить кадр и дождаться его ACK (окно: пока ждём — крутим drain)."""
        seq = self._next_seq()
        f = codec.Frame(src=PC_NODE_ID, dst=self.target, ttl=TTL,
                        type=int(msg_type), seq=seq, payload=payload)
        f.need_ack = True
        raw = codec.encode_frame(f)
        for attempt in range(ACK_RETRIES):
            self.t.send_frame(raw)
            deadline = time.time() + ACK_TIMEOUT
            while time.time() < deadline:
                self._drain()
                if seq in self.acked:
                    return True
                time.sleep(0.005)
            self.log(f"  повтор {attempt + 1}/{ACK_RETRIES} (нет ACK)")
        return False

    def file_start(self, size: int, crc32: int) -> None:
        payload = struct.pack("<BII", 0, size, crc32)
        if not self._send_reliable(codec.MsgType.FILE_START, payload):
            raise OtaError("FILE_START: нет ACK от узла")
        self.log(f"OTA: старт, {size} Б, crc32={crc32:08x}")

    def _chunk_frame(self, offset: int, data: bytes) -> tuple[int, bytes]:
        """Кадр чанка (отправка/повтор — на стороне окна)."""
        seq = self._next_seq()
        f = codec.Frame(src=PC_NODE_ID, dst=self.target, ttl=TTL,
                        type=int(codec.MsgType.FILE_CHUNK), seq=seq,
                        payload=struct.pack("<I", offset) + data)
        f.need_ack = True
        return seq, codec.encode_frame(f)

    def transfer(self, image: bytes) -> None:
        """Оконная передача чанков: окно kWindow, продвижение — по ПРИКЛАДНОМУ
        прогрессу приёмника (FILE_END-статус [0][written] после каждого чанка).

        Не по ACK ядра: на стенде потеря служебных ACK при живых данных рвала
        передачу (данные доходят надёжно, ACK — нет). Неподтверждённые
        повторяются С НОВЫМ seq (issue #22): повтор ядра с тем же seq приёмник
        пере-ACK'ает, но приложение его не видит — потерянный прогресс замёрз
        бы навсегда («confirmed не двигается, тишина»). Повтор с новым seq
        приложение видит: приёмник идемпотентен и отвечает ТЕКУЩИМ written
        (cumulative ACK) — окно двигается с места обрыва. Тишина прогресса
        дольше STALL_TIMEOUT — честный OtaError вместо вечного цикла.
        """
        offset = 0
        inflight: dict[int, tuple[int, float, bytes]] = {}  # seq -> (offset, sent_at, raw)
        confirmed = 0               # подтверждено прогрессом, Б
        next_report = 10
        last_progress_at = time.time()
        while offset < len(image) or inflight:
            # дозаполнить окно от подтверждённой границы
            while offset < len(image) and len(inflight) < self.kWindow:
                chunk = image[offset:offset + CHUNK_DATA]
                seq, raw = self._chunk_frame(offset, chunk)
                self.t.send_frame(raw)
                inflight[seq] = (offset, time.time(), raw)
                offset += len(chunk)
            # прогресс от приёмника: written растёт по мере записи чанков
            self._drain()
            if self.status_frame is not None:
                status, written = struct.unpack("<BI", self.status_frame.payload[:5])
                self.status_frame = None
                if status != 0:
                    raise OtaError(
                        f"приёмник отверг данные: статус {status}, записано {written} Б")
                if written > confirmed:
                    confirmed = written
                    last_progress_at = time.time()
            done = [s for s, (off, _, _) in inflight.items()
                    if off < confirmed]
            for s in done:
                del inflight[s]
            # повтор самого старого неподтверждённого чанка — НОВЫЙ seq
            # (см. докстринг): приёмник ответит текущим прогрессом
            now = time.time()
            for s, (off, sent_at, raw) in list(inflight.items()):
                if now - sent_at > ACK_TIMEOUT:
                    seq, raw = self._chunk_frame(off, image[off:off + CHUNK_DATA])
                    self.t.send_frame(raw)
                    del inflight[s]
                    inflight[seq] = (off, now, raw)
                    self.log(f"  повтор чанка {off} (нет прогресса)")
                    break
            if offset >= len(image) and not inflight:
                break
            if time.time() - last_progress_at > STALL_TIMEOUT:
                raise OtaError(
                    f"тишина обратного пути {STALL_TIMEOUT:.0f} с: "
                    f"confirmed={confirmed}/{len(image)} Б")
            time.sleep(0.01)
            percent = min(100, confirmed * 100 // max(len(image), 1))
            if percent >= next_report:
                next_report += 10
                self.log(f"OTA: {confirmed}/{len(image)} ({percent}%)")

    def file_end(self) -> tuple[int, int]:
        """END -> (статус, записано Б). Статус 0 — успех.

        Успех подтверждается ВТОРЫМ ОБМЕНОМ (ревью MAJOR-3): на проводе
        `[status][written]` неотличим от запоздавшего прогресса дубля чанка,
        поэтому одиночного ответа мало. Считаются только ответы, пришедшие
        ПОСЛЕ очередной отправки запроса (запоздалый прогресс, уже лежавший
        в буфере порта, отбрасывается предварительным drain), а успех —
        ответ на ПОДТВЕРЖДАЮЩИЙ запрос после первого. Запросы повторяются с
        новым seq до ответа (приёмник идемпотентен: повтор END отвечает
        кэшем тем же статусом)."""

        def send_end() -> float:
            seq = self._next_seq()
            f = codec.Frame(src=PC_NODE_ID, dst=self.target, ttl=TTL,
                            type=int(codec.MsgType.FILE_END), seq=seq)
            f.need_ack = True
            self.t.send_frame(codec.encode_frame(f))
            return time.time()

        self._drain()          # запоздалые ответы/прогресс — до запроса, stale
        self.status_log.clear()
        deadline = time.time() + STATUS_TIMEOUT
        sent_at = send_end()
        candidate: tuple[int, int] | None = None
        while time.time() < deadline:
            self._drain()
            # Свежесть: ответ «не раньше отправки» (w >= sent_at). Метка w —
            # время poll'а; при синхронном транспорте ответ на первый запрос
            # поллит'ся в том же тике — строгое > отбрасывало бы его как
            # stale и навязывало лишний обмен (ревью-fix1 NIT-2). Отсев
            # настоящих запоздавших — предварительным drain выше.
            fresh = [fr for (w, fr) in self.status_log if w >= sent_at]
            if fresh:
                status, written = struct.unpack("<BI", fresh[-1].payload[:5])
                if status != 0:
                    raise OtaError(f"приёмник отверг образ: статус {status}, "
                                   f"записано {written} Б")
                if candidate is None or written != candidate[1]:
                    candidate = (status, written)  # ещё не подтверждено
                    sent_at = send_end()           # подтверждающий END
                else:
                    return status, written         # подтверждено вторым обменом
            if time.time() - sent_at > ACK_TIMEOUT:
                sent_at = send_end()   # ответа нет — повтор запроса
            time.sleep(0.02)
        raise OtaError("нет FILE_END-статуса от узла")


def ota_update(gateway_port: str, target: int, image: bytes,
               log=print) -> None:
    """Прошить узел target образом image через шлюз на gateway_port.

    Бросает OtaError при любой ошибке; успех — молча (лог пишет прогресс).
    """
    if not image:
        raise OtaError("пустой образ")
    crc = zlib.crc32(image) & 0xFFFFFFFF

    ser = safeio.open_checked(gateway_port, baud=CONSOLE_BAUD)
    try:
        ser.write(b"bridge\n")
        ser.flush()
        ser.flush()
        buf = b""
        deadline = time.time() + 5.0
        while time.time() < deadline and b"bridge: ok" not in buf:
            buf += ser.read(256) or b""
        if b"bridge: ok" not in buf:
            raise OtaError("шлюз не включил мост (bridge: ok не получен)")
        time.sleep(0.2)
        ser.reset_input_buffer()  # хвост текстового режима/HELLO до сырого

        transport = transports.SerialTransport(ser)
        sender = OtaSender(transport, target, log=log)

        sender.file_start(len(image), crc)
        time.sleep(START_SETTLE_S)  # цель стирает OTA-слот — WiFi/приём глухие
        sender.transfer(image)

        status, written = sender.file_end()
        if status != 0:
            raise OtaError(f"приёмник отверг образ: статус {status}, "
                           f"записано {written}/{len(image)} Б")
        if written != len(image):
            raise OtaError(f"приёмник подтвердил {written}/{len(image)} Б")
        log(f"OTA: образ принят ({written} Б); узел перезагрузится")
    except OtaError:
        raise
    finally:
        try:
            # маркер выхода из моста (мост шлюза парсер его бросит, в эфир
            # не уйдёт); иначе self-heal 60 с — следующий запуск подождёт
            ser.write(b"exit\n")
            ser.flush()
        except Exception:  # noqa: BLE001
            pass
        ser.close()
