"""OTA через симулированное звено стенда: воспроизведение зависания (issue #22).

«OTA глохнет после ~9 обменов»: данные PC→цель доходят все, после ~9 обменов
(~2 КБ) глохнет обратный путь (прогресс/статусы target→шлюз→PC). Последний
замер: confirmed=2115 Б (= 9 чанков × 235 Б), тишина. Свежие seq — та же
картина; мусор/образ — одинаково. Факты стенда (НЕ перепроверялись):

- burst 12–16 чанков: доходят все, обратно теряется 0–1 кадр из 16;
- send-wait стабильно виснет на ~9-м обмене;
- клиентский поток в момент замирания ЖИВ — глохнет именно ответный трафик.

Модель звена (SimLink) повторяет характеристики стенда:
- встречный трафик: чанк 252 Б вперёд / ACK 13 Б + прогресс 15 Б назад;
- полудуплексная очередь (подозрение из issue): обратные кадры умирают
  бёрстами (очередь TX шлюза при встречном трафике) и одиночно (0–1 из 16);
- прямой путь надёжен (burst доходит весь);
- мост шлюза UART<->эфир (как `bridge` в esp/main/console.cpp).

ДО ФИКСА (legacy=True — семантика esp/main/ota.cpp и ota.py до правок):
  a) повтор тем же seq — дедуп ядра пере-ACK'ает, но ПРОГРЕСС не повторяет
     (одноразовый respond на чанк) → окно клиента замерзает навсегда:
     «confirmed=2115 Б, тишина» (test_stall_pre_fix_same_seq);
  b) повтор с новым seq («свежие seq») — приложение видит чанк с чужим
     offset и РВЁТ сессию (ErrOffset → abort + молчание) — «та же картина»
     (test_stall_pre_fix_fresh_seq).

ПОСЛЕ ФИКСА (net_ota.hpp Status::Duplicate + esp/main/ota.cpp «ответ текущим
прогрессом» + ota.py «повтор с новым seq»): те же потери — передача стабильно
доходит до конца (TestFixed, TestStableOverLossyLink).
"""

from __future__ import annotations

import contextlib
import random
import struct
import unittest
import zlib
from unittest import mock

import _ctx  # noqa: F401
import ota
from blimpnet import codec
from blimpnet import router as blimp_router

TARGET = 0x0011
IMAGE = bytes((i * 31 + 7) & 0xFF for i in range(5000))
CHUNKS = -(-len(IMAGE) // ota.CHUNK_DATA)  # 22 чанка

# Статусы OtaAccumulator — ЗЕРКАЛО src/core/net/net_ota.hpp (сверка:
# enum class Status: Ok=0, ErrBusy=1, ErrState=2, ErrSize=3, ErrOffset=4,
# ErrCrc=5; Duplicate=6 — внутренний, на провод не кодируется).
ST_OK, ST_BUSY, ST_STATE, ST_SIZE, ST_OFFSET, ST_CRC = range(6)
ST_DUPLICATE = 6  # внутренний статус (после фикса)


class _Acc:
    """Зеркало OtaAccumulator (net_ota.hpp).

    legacy=True — семантика прошивки ДО фикса: любой offset != written —
    ошибка (рвёт сессию), END не идемпотентен.
    """

    def __init__(self, legacy: bool = False) -> None:
        self.legacy = legacy
        self.active = False
        self.ended = False
        self.end_status = ST_OK
        self.size = 0
        self.expect_crc = 0
        self.written = 0
        self.crc = 0

    def start(self, size: int, crc32: int) -> int:
        if self.active:
            return ST_BUSY
        self.size, self.expect_crc = size, crc32
        self.written = self.crc = 0
        self.ended = False
        self.active = True
        return ST_OK

    def chunk(self, offset: int, data: bytes) -> int:
        if not self.active:
            return ST_STATE
        if not data:
            return ST_SIZE
        if offset < self.written:
            if self.legacy:
                return ST_OFFSET  # до фикса: повтор = ошибка сессии
            return (ST_OFFSET if offset + len(data) > self.written
                    else ST_DUPLICATE)
        if offset != self.written:
            return ST_OFFSET
        if self.written + len(data) > self.size:
            return ST_SIZE
        self.crc = zlib.crc32(data, self.crc) & 0xFFFFFFFF
        self.written += len(data)
        return ST_OK

    def end(self) -> int:
        if self.ended and not self.legacy:
            return self.end_status  # идемпотентно (после фикса)
        if not self.active:
            return ST_STATE
        self.active = False
        self.ended = True
        if self.written != self.size:
            self.end_status = ST_SIZE
        else:
            self.end_status = ST_OK if self.crc == self.expect_crc else ST_CRC
        return self.end_status

    def abort(self) -> None:
        self.active = False
        self.ended = False
        self.written = 0


class _TargetTransport:
    """Транспорт для Router цели: кадр -> эфир (обратный путь)."""

    def __init__(self, target) -> None:
        self.target = target

    def send_frame(self, raw: bytes) -> bool:
        self.target.link.from_air(raw)
        return True


class SimTarget:
    """Узел-приёмник: ядро blimpnet (дедуп/ACK — tools/blimpnet/router.py,
    зеркало net_router.hpp) + OTA-обработчик по семантике esp/main/ota.cpp.

    legacy=True — прошивка ДО фикса: прогресс один раз на чанк (повторы не
    отвечают прогрессом), offset != written рвёт сессию (report_error:
    abort + ОДИН ответ, дальше молчание).
    """

    def __init__(self, legacy: bool = False) -> None:
        self.legacy = legacy
        self.acc = _Acc(legacy=legacy)
        self.image = bytearray()
        self.expect_size = 0
        self.expect_crc = 0
        self.max_written = 0   # сколько Б реально принято (для проверок)
        self.end_reply = None  # кэш ответа FILE_END (после фикса)
        self.error_reported = False
        self.end_requests = 0          # сколько END-запросов дошло до приложения
        self.cache_responses = 0       # ответов из кэша END (повторы END)
        self.accepted = False          # образ принят, загрузка переключена
        self.rebooted = False
        self.reboot_after_end_requests = None  # None — ребут не моделировать
        self.link = None
        cfg = blimp_router.NetConfig(node_id=TARGET)
        self.router = blimp_router.Router(cfg, _TargetTransport(self))

    def reboot(self) -> None:
        """Перезагрузка узла: свежая сессия (кэш END, приём и дедуп-кеш ядра
        — с нуля, как в прошивке после esp_restart). accepted/max_written
        сохраняются (загрузка уже переключена)."""
        self.acc = _Acc(legacy=self.legacy)
        self.image = bytearray()
        self.end_reply = None
        self.error_reported = False
        self.rebooted = True
        cfg = blimp_router.NetConfig(node_id=TARGET)
        self.router = blimp_router.Router(cfg, _TargetTransport(self))

    # -- эфир -> ядро -> OTA-обработчик (как recv_cb -> router -> ota_task)
    def on_air_frame(self, raw: bytes) -> None:
        for msg in self.router.on_frame(raw):
            self._on_message(msg)

    def _respond(self, status: int, written: int) -> None:
        self.router.send(0, int(codec.MsgType.FILE_END),
                         struct.pack("<BI", status, written))

    def _on_message(self, msg) -> None:
        # FILE_END с данными — ОТВЕТ-статус, не запрос (как ota_on_message).
        if msg.type == codec.MsgType.FILE_END and len(msg.data) != 0:
            return
        if msg.type == codec.MsgType.FILE_START:
            self._handle_start(msg)
        elif msg.type == codec.MsgType.FILE_CHUNK:
            self._handle_chunk(msg)
        elif msg.type == codec.MsgType.FILE_END:
            self._handle_end(msg)

    def _handle_start(self, msg) -> None:
        if self.accepted and not self.rebooted:
            # образ принят, узел ждёт ребут: явный отказ (ревью-fix1
            # MAJOR-1: молчание + кэш давали ложный успех повторного запуска)
            self._respond(ST_BUSY, 0)
            return
        if len(msg.data) != 9:
            self._respond(ST_SIZE, 0)
            return
        _, size, crc = struct.unpack("<BII", msg.data[:9])
        if self.acc.active:
            self.acc.abort()  # предыдущий приём оборван
        st = self.acc.start(size, crc)
        if st != ST_OK:
            self._respond(st, 0)
            return
        self.expect_size, self.expect_crc = size, crc
        self.image = bytearray()
        self.error_reported = False
        self.end_reply = None

    def _handle_chunk(self, msg) -> None:
        offset = int.from_bytes(msg.data[:4], "little")
        data = msg.data[4:]
        st = self.acc.chunk(offset, data)
        if st == ST_DUPLICATE or (not self.legacy and st == ST_OFFSET):
            # Повтор/дырка (после фикса): не рвём сессию, отвечаем ТЕКУЩИМ
            # ПРОГРЕССОМ (issue #22 — восстановление потерянного ответа).
            self.max_written = max(self.max_written, self.acc.written)
            self._respond(ST_OK, self.acc.written)
            return
        if st == ST_STATE and not self.legacy:
            # Вне сессии (ревью MAJOR-2/MAJOR-1): ErrState на провод не
            # уходим, но и кэшем не отвечаем (чанк новой сессии неотличим
            # от повтора завершённой — ответ кэшем был бы ложным прогрессом).
            # Молчим: у клиента честная тишина/таймаут.
            return
        if st != ST_OK:
            self._report_error(st, self.acc.written)  # legacy: любой сбой
            return
        self.image += data
        self.max_written = max(self.max_written, self.acc.written)
        self._respond(ST_OK, self.acc.written)

    def _handle_end(self, msg) -> None:
        self.end_requests += 1
        if (self.reboot_after_end_requests is not None
                and self.end_requests >= self.reboot_after_end_requests):
            self.reboot()  # узел перезагрузился ДО обработки (свежая сессия)
        if self.end_reply is not None and not self.legacy:
            self._respond(*self.end_reply)  # повтор END — тем же (кэш)
            self.cache_responses += 1
            return
        written = self.acc.written
        st = self.acc.end()
        if st == ST_STATE and not self.legacy:
            return  # END вне сессии — молчим (ревью MAJOR-2)
        self.end_reply = (st, written)
        self._respond(st, written)
        if st == ST_OK:
            self.accepted = True  # загрузка переключена (esp_ota_set_boot)

    # Ответ об ошибке — ОДИН за сессию, дальше молчание (report_error).
    def _report_error(self, st: int, written: int) -> None:
        self.max_written = max(self.max_written, written)
        self.acc.abort()
        self.image = bytearray()
        if not self.error_reported:
            self.error_reported = True
            self._respond(st, written)


class ReverseLoss:
    """Потери обратного пути (target -> PC).

    drop_indices — явный план (калибровка под последний замер issue:
    confirmed=2115 Б). drop_if(raw) — правило по СОДЕРЖИМОМУ кадра
    (надёжнее к сдвигам нумерации), срабатывает до срабатывания один раз
    (одноразовость — забота замыкания). p/burst_p/burst_len — случайные
    потери (seed): одиночные ~0–1 из 16 + бёрсты (потолок очереди TX при
    встречном трафике — несколько ответов умирают разом). Без seed —
    детерминированно.
    """

    def __init__(self, drop_indices=(), seed=None, p=0.0,
                 burst_p=0.0, burst_len=(2, 5), drop_if=None) -> None:
        self.drop_indices = set(drop_indices)
        self.rng = random.Random(seed)
        self.p = p
        self.burst_p = burst_p
        self.burst_len = burst_len
        self.drop_if = drop_if
        self.count = 0       # сколько обратных кадров порождено
        self.dropped = 0
        self._burst_left = 0

    def drop(self, raw: bytes) -> bool:
        self.count += 1
        if self.count in self.drop_indices:
            self.dropped += 1
            return True
        if self.drop_if is not None and self.drop_if(raw):
            self.dropped += 1
            return True
        if self._burst_left > 0:
            self._burst_left -= 1
            self.dropped += 1
            return True
        if self.rng.random() < self.burst_p:
            self._burst_left = self.rng.randint(*self.burst_len) - 1
            self.dropped += 1
            return True
        if self.rng.random() < self.p:
            self.dropped += 1
            return True
        return False


class SimLink:
    """PC --UART--> шлюз (мост `bridge`) --эфир--> цель; обратно — через
    потери обратного пути (ReverseLoss). Serial API — как у pyserial
    (см. FakeLink в test_ota.py); всё синхронно — потери детерминированы.
    """

    def __init__(self, target: SimTarget, loss: ReverseLoss) -> None:
        self.target = target
        self.target.link = self
        self.loss = loss
        self.rx = bytearray()      # байты для PC (read)
        self.bridged = False
        self.forward = 0           # кадров PC->цель (прямой путь)
        self.pc_end_requests = 0   # запросов FILE_END от PC (см. drop_if)
        self.drop_fwd_if = None    # правило потерь ПРЯМОГО пути (по кадру)
        self._parser = codec.StreamParser()

    # -- serial API
    def write(self, data: bytes) -> int:
        if not self.bridged:
            if b"bridge" in data:
                self.bridged = True
                self.rx += b"bridge: ok - raw\n"
            return len(data)
        for f in self._parser.feed(data):
            self.forward += 1
            if (f.type == codec.MsgType.FILE_END and f.len == 0
                    and f.src == 0):
                self.pc_end_requests += 1
            if self.drop_fwd_if is not None and self.drop_fwd_if(f):
                continue  # кадр потерян на прямом пути (как в фактах — редко)
            self.target.on_air_frame(codec.encode_frame(f))
        return len(data)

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

    # -- эфир -> PC (обратный путь: мост шлюза пишет кадр в UART)
    def from_air(self, raw: bytes) -> None:
        if not self.loss.drop(raw):
            self.rx += raw


class _VTime:
    """Виртуальные часы для ota.py: sleep() продвигает время — повторы и
    таймауты клиента детерминированы (иначе джиттер реального времени
    меняет порядок кадров и потери перестают воспроизводиться)."""

    def __init__(self) -> None:
        self.t = 1000.0

    def time(self) -> float:
        return self.t

    def sleep(self, s: float) -> None:
        self.t += s


@contextlib.contextmanager
def _fast_time():
    """Ускоренные таймауты + виртуальные часы: тесты не ждут реальные
    0.6/1.5/15 с и не зависят от загрузки машины."""
    with mock.patch.object(ota, "ACK_TIMEOUT", 0.05), \
            mock.patch.object(ota, "START_SETTLE_S", 0.0), \
            mock.patch.object(ota, "STALL_TIMEOUT", 1.5), \
            mock.patch.object(ota, "STATUS_TIMEOUT", 1.5), \
            mock.patch.object(ota, "time", _VTime()):
        yield


def _run(link: SimLink, image: bytes = IMAGE, k_window: int | None = None):
    """Прогон ota_update; (сообщения-лога, текст ошибки или None)."""
    msgs: list[str] = []
    with _fast_time():
        patch = (mock.patch.object(ota.OtaSender, "kWindow", k_window)
                 if k_window is not None else contextlib.nullcontext())
        with patch, mock.patch.object(ota.safeio, "open_checked",
                                      return_value=link):
            try:
                ota.ota_update("/dev/ttyACM0", TARGET, image, log=msgs.append)
            except ota.OtaError as e:
                return msgs, str(e)
    return msgs, None


def _last_progress(msgs: list[str]) -> str:
    """Последняя строка прогресса «OTA: N/size (P%)» (как в замере issue)."""
    lines = [m for m in msgs if m.startswith("OTA: ") and "%" in m]
    return lines[-1] if lines else ""


def _is_end_status(raw: bytes) -> bool:
    """Ответ-статус FILE_END цели ([status][written]): прогресс и ответ END
    на проводе неотличимы — различаются только контекстом обмена."""
    f = codec.decode_frame(raw)
    return (f is not None and f.src == TARGET
            and f.type == codec.MsgType.FILE_END and f.len >= 5)


def _drop_first_end_status(link):
    """Ронять ПЕРВЫЙ ответ-статус после ухода запроса END — по содержимому
    кадра, не по номеру (нумерация хрупка, ревью MAJOR-1)."""
    state = {"dropped": False}

    def rule(raw: bytes) -> bool:
        if (not state["dropped"] and link.pc_end_requests > 0
                and _is_end_status(raw)):
            state["dropped"] = True
            return True
        return False

    return rule


def _drop_end_status_while(link, until_reboot: bool = False):
    """Ронять ВСЕ ответы-статусы после ухода первого запроса END; при
    until_reboot=True — только пока узел не перезагрузился (ответы свежего
    узла пропускаем — иначе тест не поймает ложный отказ)."""

    def rule(raw: bytes) -> bool:
        if link.pc_end_requests == 0:
            return False
        if until_reboot and link.target.rebooted:
            return False
        return _is_end_status(raw)

    return rule


class TestStallPreFix(unittest.TestCase):
    """Воспроизведение зависания ДО фикса (legacy — прошивка и клиент до
    правок) на звене с потерями обратного пути. Калибровка: потеря кадра №21
    — это прогресс 10-го чанка (0-based индекс 9); застревающий
    confirmed=2115 Б = 9×235 — ПОСЛЕДНИЙ доставленный прогресс (9-го чанка,
    индекс 8) — последний замер issue."""

    def test_stall_pre_fix_same_seq(self):
        # Повтор ТЕМ ЖЕ кадром (клиент до фикса): дедуп пере-ACK'ает, но
        # прогресс не повторяет -> окно замерзает на confirmed=2115, тишина.
        # Потерян РОВНО ОДИН обратный кадр (как в фактах: 0–1 из 16).
        link = SimLink(SimTarget(legacy=True),
                       ReverseLoss(drop_indices={21}))
        cache: dict[int, tuple[int, bytes]] = {}
        real = ota.OtaSender._chunk_frame

        def same_seq(self, offset, data):
            if offset not in cache:
                cache[offset] = real(self, offset, data)
            return cache[offset]

        with mock.patch.object(ota.OtaSender, "_chunk_frame", same_seq):
            msgs, err = _run(link, k_window=1)
        self.assertIsNotNone(err, "до фикса передача обязана зависнуть")
        self.assertIn("confirmed=2115/5000", err)   # «confirmed=2115 Б, тишина»
        self.assertEqual(_last_progress(msgs), "OTA: 2115/5000 (42%)")
        # прямой путь ЖИВ: все 10 чанков дошли до приёмника
        self.assertEqual(link.target.max_written, 2350)
        self.assertEqual(len(link.target.image), 2350)
        self.assertTrue(link.loss.dropped >= 1)

    def test_stall_pre_fix_fresh_seq(self):
        # «свежие seq — та же картина»: повтор с новым seq приложение видит,
        # но offset != written -> приёмник РВЁТ сессию (ErrOffset) и молчит.
        link = SimLink(SimTarget(legacy=True),
                       ReverseLoss(drop_indices={21}))
        msgs, err = _run(link, k_window=1)
        self.assertIsNotNone(err, "до фикса передача обязана упасть")
        self.assertIn("статус 4", err)              # Status::ErrOffset
        self.assertIn("записано 2350", err)         # данные дошли все
        self.assertEqual(_last_progress(msgs), "OTA: 2115/5000 (42%)")
        self.assertEqual(link.target.max_written, 2350)


class TestFixed(unittest.TestCase):
    """После фикса: ТЕ ЖЕ потери — передача доходит до конца."""

    def test_fixed_send_wait_completes(self):
        # Тот же сценарий, что test_stall_pre_fix_same_seq (потеря обратного
        # кадра №21 = прогресс 10-го чанка; confirmed зависает на 2115 = 9×235),
        # но стек после фикса.
        link = SimLink(SimTarget(), ReverseLoss(drop_indices={21}))
        msgs, err = _run(link, k_window=1)
        self.assertIsNone(err, err)
        self.assertEqual(bytes(link.target.image), IMAGE)
        self.assertEqual(link.loss.dropped, 1)      # потеря была
        self.assertTrue(any("повтор чанка 2115" in m for m in msgs), msgs)

    def test_fixed_window_completes(self):
        # Окно kWindow=4 (как в fleet ota) на том же плане потерь.
        link = SimLink(SimTarget(), ReverseLoss(drop_indices={21}))
        msgs, err = _run(link, k_window=4)
        self.assertIsNone(err, err)
        self.assertEqual(bytes(link.target.image), IMAGE)

    def test_fixed_window_burst_loss(self):
        # Бёрст потерь (полудуплексная очередь): весь прогресс одного окна
        # (кадры 19/21/23/25) умирает разом — фикс восстанавливается
        # повторами с новым seq (приёмник отвечает текущим written).
        link = SimLink(SimTarget(), ReverseLoss(drop_indices={19, 21, 23, 25}))
        msgs, err = _run(link, k_window=4)
        self.assertIsNone(err, err)
        self.assertEqual(bytes(link.target.image), IMAGE)

    def test_end_status_lost_recovers(self):
        # Потерян ИМЕННО ОТВЕТ-статус END (не ACK запроса — ревью MAJOR-1:
        # правило по содержимому кадра, не по номеру): повтор END с новым
        # seq — приёмник отвечает кэшем, успех подтверждён вторым обменом.
        # Счётчики завязаны на потерю: без неё было бы 2 запроса/1 кэш,
        # с потерей — 3/2 (ревью-fix1 NIT-1).
        link = SimLink(SimTarget(), ReverseLoss())
        link.loss.drop_if = _drop_first_end_status(link)
        msgs, err = _run(link, k_window=4)
        self.assertIsNone(err, err)
        self.assertEqual(bytes(link.target.image), IMAGE)
        self.assertTrue(link.target.accepted)               # загрузка переключена
        self.assertGreaterEqual(link.loss.dropped, 1)       # потеря была
        self.assertGreaterEqual(link.target.end_requests, 3)    # запрос + повтор + подтверждение
        self.assertGreaterEqual(link.target.cache_responses, 2)  # ответы кэшем

    def test_confirm_response_lost_requires_second_answer(self):
        # Ревью-fix2 MAJOR-1 / эксперимент E: потерян ответ ПОДТВЕРЖДАЮЩЕГО
        # END — успех не может быть засчитан одним ответом (дубль-засчитывание
        # ломало гарантию второго обмена): клиент повторяет, пока не получит
        # ВТОРОЙ настоящий ответ.
        link = SimLink(SimTarget(), ReverseLoss())
        state = {"seen": 0}

        def drop_second_end_status(raw: bytes) -> bool:
            if _is_end_status(raw) and link.pc_end_requests > 0:
                state["seen"] += 1
                return state["seen"] == 2   # ответ подтверждающего END
            return False

        link.loss.drop_if = drop_second_end_status
        msgs, err = _run(link, k_window=4)
        self.assertIsNone(err, err)
        self.assertEqual(bytes(link.target.image), IMAGE)
        self.assertTrue(link.target.accepted)
        self.assertGreaterEqual(link.loss.dropped, 1)
        # успех — только после ПОВТОРА за потерянным подтверждением:
        # с дубль-засчитыванием было бы end_requests=2 (1 ответ)
        self.assertGreaterEqual(link.target.end_requests, 3)
        self.assertGreaterEqual(link.target.cache_responses, 2)

    def test_inflight_progress_and_lost_end_requests_timeout(self):
        # Ревью-fix2 MAJOR-1 / эксперимент E2: запоздавший прогресс-дубль
        # [0][5000] ещё В ПУТИ (прилетает после первой отправки END), а все
        # запросы END теряются на ПРЯМОМ пути (drop_fwd_if): один кадр не
        # может быть и ответом, и своим же «подтверждением» — честный
        # таймаут, НЕ ложный успех (до фикса — SUCCESS при end_requests=0).
        link = SimLink(SimTarget(), ReverseLoss())
        msgs: list[str] = []
        with _fast_time():
            link.write(b"bridge\n")
            sender = ota.OtaSender(ota.transports.SerialTransport(link),
                                   TARGET, log=msgs.append)
            sender.file_start(len(IMAGE), zlib.crc32(IMAGE) & 0xFFFFFFFF)
            sender.transfer(IMAGE)
            self.assertEqual(link.target.max_written, len(IMAGE))
            state = {"stale_sent": False}

            def drop_end_requests(f) -> bool:
                if f.type == codec.MsgType.FILE_END and f.len == 0:
                    if not state["stale_sent"]:
                        state["stale_sent"] = True
                        # «запоздавший прогресс дубля чанка» — в пути,
                        # прилетает, пока клиент ждёт ответ на свой END
                        stale = codec.Frame(src=TARGET, dst=0, ttl=8,
                                            type=int(codec.MsgType.FILE_END))
                        stale.payload = struct.pack("<BI", 0, len(IMAGE))
                        link.rx += codec.encode_frame(stale)
                    return True    # запрос END потерян — приёмник его не видит
                return False

            link.drop_fwd_if = drop_end_requests
            with self.assertRaises(ota.OtaError) as cm:
                sender.file_end()
        self.assertIn("нет FILE_END-статуса", str(cm.exception))
        self.assertEqual(link.target.end_requests, 0)  # END НИКОГДА не доходил
        self.assertFalse(link.target.accepted)         # образ не переключался

    def test_end_lost_and_rebooted_honest_timeout(self):
        # Ревью MAJOR-2: все ответы END потеряны, узел перезагрузился
        # (свежая сессия) — повторы END не должны дать ЛОЖНЫЙ отказ
        # «приёмник отверг образ»: свежий узел молчит (ErrState на провод
        # не уходит), клиент даёт честное «нет FILE_END-статуса».
        link = SimLink(SimTarget(), ReverseLoss())
        link.loss.drop_if = _drop_end_status_while(link, until_reboot=True)
        link.target.reboot_after_end_requests = 2
        msgs, err = _run(link, k_window=4)
        self.assertIsNotNone(err)
        self.assertIn("нет FILE_END-статуса", err)   # честный таймаут
        self.assertNotIn("отверг", err)              # НЕ ложный отказ
        self.assertTrue(link.target.accepted)        # образ реально принят
        self.assertTrue(link.target.rebooted)
        self.assertEqual(link.target.max_written, len(IMAGE))

    def test_late_progress_not_end_response(self):
        # Ревью MAJOR-3: запоздалый прогресс дубля чанка [0][5000] на проводе
        # неотличим от ответа END — не должен считаться ответом на END.
        # Сценарий: прогресс уже лежит в буфере порта, ОТВЕТЫ END теряются —
        # file_end обязан дать таймаут, а не ложный успех.
        link = SimLink(SimTarget(), ReverseLoss())
        link.loss.drop_if = _drop_end_status_while(link)
        msgs: list[str] = []
        with _fast_time():
            link.write(b"bridge\n")  # мост, как в ota_update
            sender = ota.OtaSender(ota.transports.SerialTransport(link),
                                   TARGET, log=msgs.append)
            sender.file_start(len(IMAGE), zlib.crc32(IMAGE) & 0xFFFFFFFF)
            sender.transfer(IMAGE)
            self.assertEqual(link.target.max_written, len(IMAGE))
            # «запоздавший прогресс»: ответ дубля чанка уже в буфере порта
            stale = codec.Frame(src=TARGET, dst=0, ttl=8,
                                type=int(codec.MsgType.FILE_END))
            stale.payload = struct.pack("<BI", 0, len(IMAGE))
            link.rx += codec.encode_frame(stale)
            with self.assertRaises(ota.OtaError) as cm:
                sender.file_end()
        self.assertIn("нет FILE_END-статуса", str(cm.exception))
        self.assertNotIn("отверг", str(cm.exception))


class TestRerunBeforeReboot(unittest.TestCase):
    """Регрессия ревью-fix1 MAJOR-1: повторный запуск OTA до ребута узла
    (кэш END жив, reboot_pending) — НЕ ложный успех, а явная ошибка;
    после ребута — честный приём новой сессии.

    Повторный запуск идёт напрямую через OtaSender с уникальным диапазоном
    seq: в реальности (образ ~770 КБ) seq первого запуска вытесняются из
    дедуп-кеша узла (32) и повторный START реально доходит до приложения
    (иначе его съедает дедуп-повтор с re-ACK — отдельный маскировщик).
    """

    @staticmethod
    def _image2() -> bytes:
        # ТОТ ЖЕ размер, другие данные — худший случай для ложного успеха
        return bytes((i * 17 + 3) & 0xFF for i in range(len(IMAGE)))

    @staticmethod
    def _run_direct(link, image, seq_start=500):
        """Прогон ota-обмена напрямую (как ota_update, без safeio/моста в
        модуле) — с seq_start, не коллидирующими с дедуп-кешем узла."""
        msgs: list[str] = []
        with _fast_time():
            link.write(b"bridge\n")
            sender = ota.OtaSender(ota.transports.SerialTransport(link),
                                   TARGET, log=msgs.append)
            sender.seq = seq_start
            try:
                sender.file_start(len(image), zlib.crc32(image) & 0xFFFFFFFF)
                sender.transfer(image)
                status, written = sender.file_end()
                if status != 0:
                    raise ota.OtaError(f"приёмник отверг образ: статус {status}")
                if written != len(image):
                    raise ota.OtaError(f"подтвердил {written}/{len(image)} Б")
                msgs.append(f"OTA: образ принят ({written} Б)")
            except ota.OtaError as e:
                return msgs, str(e)
        return msgs, None

    def test_rerun_before_reboot_refused(self):
        # Воспроизведение ревью-fix1: повторный запуск в окне до ребута.
        # Требуется: явный отказ [ErrBusy] (не «образ принят»), образ 2 не
        # записан.
        link = SimLink(SimTarget(), ReverseLoss())
        msgs1, err1 = _run(link)
        self.assertIsNone(err1, err1)
        self.assertTrue(link.target.accepted)
        self.assertEqual(bytes(link.target.image), IMAGE)
        image2 = self._image2()
        msgs2, err2 = self._run_direct(link, image2)
        self.assertIsNotNone(err2, "повторный запуск до ребута обязан упасть")
        self.assertIn("статус 1", err2)      # явный отказ [ErrBusy][0]
        self.assertNotIn("образ принят", "\n".join(msgs2))
        self.assertNotEqual(bytes(link.target.image), image2)  # НЕ записан
        self.assertEqual(link.target.max_written, len(IMAGE))  # только образ 1

    def test_rerun_busy_reply_lost_still_no_false_success(self):
        # Ответ [ErrBusy] потерян: клиент считает старт успешным
        # (kernel-ACK), но чанки без сессии — МОЛЧАНИЕ (не ответ кэшем
        # старой сессии!) => честный ступор, а не ложный успех (дыра,
        # закрытая в fix-2: ответ кэшем на чанк был ложным прогрессом).
        link = SimLink(SimTarget(), ReverseLoss())
        msgs1, err1 = _run(link)
        self.assertIsNone(err1, err1)   # первый прогон обязан быть успешным
        image2 = self._image2()
        state = {"dropped": False}

        def drop_busy_reply(raw: bytes) -> bool:
            f = codec.decode_frame(raw)
            if (not state["dropped"] and f is not None and f.len >= 5
                    and f.payload[0] == ST_BUSY):
                state["dropped"] = True
                return True
            return False

        link.loss.drop_if = drop_busy_reply
        msgs2, err2 = self._run_direct(link, image2)
        self.assertIsNotNone(err2, "чанки без сессии не дают успеха")
        self.assertIn("тишина", err2)        # честный таймаут прогресса
        self.assertNotIn("образ принят", "\n".join(msgs2))
        self.assertNotEqual(bytes(link.target.image), image2)
        self.assertEqual(link.target.max_written, len(IMAGE))

    def test_rerun_after_reboot_accepted(self):
        # После ребута повторный запуск — честный приём (образ реально пишется).
        link = SimLink(SimTarget(), ReverseLoss())
        _run(link)
        link.target.reboot()
        link.bridged = False
        image2 = self._image2()
        msgs2, err2 = _run(link, image=image2)
        self.assertIsNone(err2, err2)
        self.assertEqual(bytes(link.target.image), image2)


class TestStableOverLossyLink(unittest.TestCase):
    """Критерий: fleet ota стабильно завершается многократно (>=N прогонов)
    на звене с потерями обратного пути (0–1 из 16 + бёрсты)."""

    def test_stable_multiple_runs(self):
        runs = 6  # x2 режима (отправь-жди / окно) = 12 прогонов
        for seed in range(runs):
            for k_window in (1, 4):
                with self.subTest(seed=seed, k_window=k_window):
                    link = SimLink(
                        SimTarget(),
                        ReverseLoss(seed=seed, p=1 / 16,
                                    burst_p=0.05, burst_len=(2, 5)))
                    msgs, err = _run(link, k_window=k_window)
                    self.assertIsNone(err,
                                      f"seed={seed} window={k_window}: {err}")
                    self.assertEqual(bytes(link.target.image), IMAGE)
        # потери в прогонах действительно были (модель не пустая)
        self.assertGreater(link.loss.dropped, 0)


if __name__ == "__main__":
    unittest.main()
