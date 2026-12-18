"""Тесты бэкенда fcweb: модель телеметрии, параметры (PARAM_*), CLI,
safety-gate моторов."""

import threading
import time

import backend as backend_mod
import mavcodec
import pytest
from backend import BackendError, FcBackend
from transports import FcTransport, TransportError


class FakeTransport(FcTransport):
    """Скриптуемый транспорт: запись — в список кадров, чтение — из очереди."""

    kind = "fake"

    def __init__(self):
        self.written = bytearray()
        self._feed = bytearray()
        self._lock = threading.Lock()
        self.opened = False
        self.fail_read = False  # True — читатель «умирает» (обрыв транспорта)
        self.read_block = None  # Event — держим читателя (окно teardown)
        self.read_waiting = False  # читатель реально сидит в read_block.wait

    def open(self):
        self.opened = True

    def close(self):
        self.opened = False

    def read(self):
        if self.fail_read:
            raise TransportError("обрыв чтения (тест)")
        if self.read_block is not None:
            self.read_waiting = True
            try:
                self.read_block.wait(3.0)
            finally:
                self.read_waiting = False
        with self._lock:
            data = bytes(self._feed)
            self._feed.clear()
        return data

    def write(self, data):
        with self._lock:
            self.written.extend(data)

    def stats(self):
        return {"port": "fake", "rx_bytes": 0, "tx_bytes": len(self.written)}

    # -- хелперы тестов

    def feed(self, frame_bytes: bytes):
        with self._lock:
            self._feed.extend(frame_bytes)

    def sent(self):
        """Разобранные отправленные кадры."""
        return mavcodec.MavlinkParser().feed(bytes(self.written))


def make_backend():
    fake = FakeTransport()
    backend = FcBackend(transport_factory=lambda kind, port: fake)
    return backend, fake


def connect(backend, fake):
    backend.connect("usb", "fake:port")
    assert fake.opened


def wait_for(predicate, timeout=2.0, message="условие не выполнено"):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError(message)


# ---------------------------------------------------------------- телеметрия


def test_connect_disconnect_lifecycle():
    backend, fake = make_backend()
    status = backend.status()
    assert status["connected"] is False

    connect(backend, fake)
    status = backend.status()
    assert status["connected"] is True
    assert status["transport"] == "usb"
    # При подключении запрошен полный список параметров.
    names = [f.name for f in fake.sent()]
    assert "PARAM_REQUEST_LIST" in names

    backend.disconnect()
    assert backend.status()["connected"] is False
    assert not fake.opened
    # Идемпотентность.
    backend.disconnect()


def test_telemetry_model_updates():
    backend, fake = make_backend()
    connect(backend, fake)

    fake.feed(mavcodec.encode("HEARTBEAT", dict(
        type=6, autopilot=0, base_mode=128 | 1, custom_mode=0,
        system_status=4, mavlink_version=3)))
    fake.feed(mavcodec.encode("ATTITUDE", dict(
        time_boot_ms=12500, roll=0.1, pitch=-0.2, yaw=1.5,
        rollspeed=0.01, pitchspeed=0.02, yawspeed=0.03)))
    fake.feed(mavcodec.encode("RC_CHANNELS", dict(
        time_boot_ms=12500, **{f"chan{i}_raw": 1000 + i for i in range(1, 19)},
        chancount=16, rssi=200)))
    fake.feed(mavcodec.encode("SERVO_OUTPUT_RAW", dict(
        time_usec=12500000, servo1_raw=100, servo2_raw=200, servo3_raw=300,
        servo4_raw=400, **{f"servo{i}_raw": 0 for i in range(5, 17)}, port=0)))
    fake.feed(mavcodec.encode("SYS_STATUS", dict(
        onboard_control_sensors_present=7, onboard_control_sensors_enabled=7,
        onboard_control_sensors_health=5, load=0, voltage_battery=11100,
        current_battery=-1, battery_remaining=-1, drop_rate_comm=0,
        errors_comm=0, errors_count1=0, errors_count2=0, errors_count3=0,
        errors_count4=0)))
    fake.feed(mavcodec.encode("BLIMP_UWB_STATUS", dict(
        time_usec=1, x_m=1.0, y_m=2.0, z_m=3.0, age_ms=10, quality=80,
        valid=1)))
    fake.feed(mavcodec.encode("STATUSTEXT", dict(
        severity=6, text="blimp_fc: start", id=0, chunk_seq=0)))

    wait_for(lambda: backend.telemetry()["uptime_s"] > 0)
    tel = backend.telemetry()
    assert tel["armed"] is True
    assert tel["uptime_s"] == pytest.approx(12.5)
    assert tel["attitude"]["roll_rad"] == pytest.approx(0.1)
    assert tel["attitude"]["yaw_rad"] == pytest.approx(1.5)
    assert tel["rc_us"][0] == 1001
    assert tel["rc_us"][15] == 1016
    assert tel["motors"] == [100, 200, 300, 400]
    assert tel["battery_mv"] == 11100
    assert tel["uwb"]["valid"] is True
    assert tel["uwb"]["y_m"] == pytest.approx(2.0)
    assert tel["fw_banner"] == "blimp_fc: start"
    assert backend.status()["frames_total"] >= 7

    backend.disconnect()


def test_statustext_goes_to_log():
    backend, fake = make_backend()
    connect(backend, fake)
    fake.feed(mavcodec.encode("STATUSTEXT", dict(
        severity=4, text="RC: LINK LOST", id=0, chunk_seq=0)))
    wait_for(lambda: any(e["text"] == "RC: LINK LOST"
                         for e in backend.log(0)["entries"]))
    entries = backend.log(0)["entries"]
    fc_entries = [e for e in entries if e["source"] == "fc"]
    assert any(e["text"] == "RC: LINK LOST" for e in fc_entries)
    assert fc_entries[-1]["severity"] == "WARNING"
    backend.disconnect()


# ---------------------------------------------------------------- параметры


def test_params_read_and_set():
    backend, fake = make_backend()
    connect(backend, fake)
    fake.written.clear()

    backend.params_read()
    names = [f.name for f in fake.sent()]
    assert names == ["PARAM_REQUEST_LIST"]

    # Кэш заполняется из PARAM_VALUE.
    fake.feed(mavcodec.encode("PARAM_VALUE", dict(
        param_id="PID_ROLL_KP", param_value=1.5, param_type=9, param_count=2,
        param_index=0)))
    fake.feed(mavcodec.encode("PARAM_VALUE", dict(
        param_id="PID_ROLL_KI", param_value=0.3, param_type=9, param_count=2,
        param_index=1)))
    wait_for(lambda: len(backend.params()) == 2)
    params = {p["name"]: p for p in backend.params()}
    assert params["PID_ROLL_KP"]["value"] == pytest.approx(1.5)
    assert params["PID_ROLL_KP"]["ram_only"] is True
    assert params["PID_ROLL_KP"]["complete"] is True

    # Запись: PARAM_SET уходит с нужными полями.
    fake.written.clear()
    backend.params_set("PID_ROLL_KI", 0.7)
    frames = fake.sent()
    assert [f.name for f in frames] == ["PARAM_SET"]
    assert frames[0].fields["param_id"] == "PID_ROLL_KI"
    assert frames[0].fields["param_value"] == pytest.approx(0.7)

    # Эхо PARAM_VALUE обновляет кэш.
    fake.feed(mavcodec.encode("PARAM_VALUE", dict(
        param_id="PID_ROLL_KI", param_value=0.7, param_type=9, param_count=2,
        param_index=1)))
    wait_for(lambda: {p["name"]: p["value"] for p in backend.params()}
             .get("PID_ROLL_KI") == pytest.approx(0.7))
    backend.disconnect()


def test_params_set_validation():
    backend, fake = make_backend()
    connect(backend, fake)
    with pytest.raises(BackendError):
        backend.params_set("", 1.0)
    with pytest.raises(BackendError):
        backend.params_set("X" * 17, 1.0)
    with pytest.raises(BackendError):
        backend.params_set("OK", "не число")


def test_params_set_rejects_non_finite():
    """NaN/Inf не доходят до PARAM_SET (REV MAJOR-1: зажим их пропускает)."""
    backend, fake = make_backend()
    connect(backend, fake)
    for bad in (float("nan"), float("inf"), float("-inf")):
        fake.written.clear()
        with pytest.raises(BackendError):
            backend.params_set("PID_ROLL_KP", bad)
        assert not any(f.name == "PARAM_SET" for f in fake.sent())
    # Обычные значения проходят.
    backend.params_set("PID_ROLL_KP", 1.0)
    assert [f.name for f in fake.sent()] == ["PARAM_SET"]


def test_params_requires_connection():
    backend, _fake = make_backend()
    with pytest.raises(BackendError):
        backend.params_set("A", 1.0)


def test_params_repair_requests_missing_by_index():
    """Потерянные в потоке PARAM_VALUE дозапрашиваются по индексу."""
    backend, fake = make_backend()
    connect(backend, fake)
    fake.written.clear()
    backend.params_read()

    # Из списка пришли только 0 и 2 (1 — потерян).
    fake.feed(mavcodec.encode("PARAM_VALUE", dict(
        param_id="A", param_value=1.0, param_type=9, param_count=3,
        param_index=0)))
    fake.feed(mavcodec.encode("PARAM_VALUE", dict(
        param_id="C", param_value=3.0, param_type=9, param_count=3,
        param_index=2)))
    wait_for(lambda: len(backend.params()) == 2)

    # Ремонт: PARAM_REQUEST_READ с param_index=1.
    wait_for(lambda: any(
        f.name == "PARAM_REQUEST_READ" and f.fields["param_index"] == 1
        for f in fake.sent()), timeout=3.0,
        message="дозапрос потерянного параметра не ушёл")

    # Ответ пришёл -> ремонт завершён (повторов больше нет).
    fake.feed(mavcodec.encode("PARAM_VALUE", dict(
        param_id="B", param_value=2.0, param_type=9, param_count=3,
        param_index=1)))
    wait_for(lambda: len(backend.params()) == 3)
    fake.written.clear()
    time.sleep(0.6)
    assert not any(f.name == "PARAM_REQUEST_READ" for f in fake.sent())
    backend.disconnect()


# ---------------------------------------------------------------- CLI


def test_cli_commands():
    backend, fake = make_backend()
    connect(backend, fake)
    fake.written.clear()

    out = backend.cli("help")["output"]
    assert any("reboot" in line for line in out)
    assert fake.sent() == []  # локальная команда

    out = backend.cli("status")["output"]
    assert any("uptime" in line for line in out)

    backend.cli("reboot")
    frames = fake.sent()
    assert frames[0].name == "COMMAND_LONG"
    assert frames[0].fields["command"] == mavcodec.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
    assert frames[0].fields["param1"] == pytest.approx(1.0)

    fake.written.clear()
    backend.cli("dfu")
    frames = fake.sent()
    assert frames[0].fields["param1"] == pytest.approx(3.0)

    fake.written.clear()
    backend.cli("cmd 42 0.5 0 0 0 0 0 0")
    frames = fake.sent()
    assert frames[0].fields["command"] == 42
    assert frames[0].fields["param1"] == pytest.approx(0.5)

    with pytest.raises(BackendError):
        backend.cli("какая-то ерунда")
    with pytest.raises(BackendError):
        backend.cli("")
    backend.disconnect()


def test_cli_command_ack_logged():
    backend, fake = make_backend()
    connect(backend, fake)
    fake.feed(mavcodec.encode("COMMAND_ACK", dict(
        command=246, result=0, progress=0, result_param2=0, target_system=0,
        target_component=0)))
    wait_for(lambda: any("COMMAND_ACK 246" in e["text"]
                         for e in backend.log(0)["entries"]))
    backend.disconnect()


# ---------------------------------------------------------------- моторы


def test_motor_gate_requires_confirm():
    backend, fake = make_backend()
    connect(backend, fake)
    with pytest.raises(BackendError):
        backend.motor_test({"enable": True})
    assert backend.status()["motor_test"]["enabled"] is False
    backend.disconnect()


def test_motor_gate_enable_throttle_release():
    backend, fake = make_backend()
    connect(backend, fake)

    state = backend.motor_test({"enable": True, "confirm": True})
    assert state["enabled"] is True
    assert state["deadline"] > time.monotonic()

    # Тяга: RC-инъекция ch3 (тяга) + ch5 (арминг) идёт пачками.
    backend.motor_test({"throttle": 0.5})
    wait_for(lambda: any(
        f.name == "RC_CHANNELS_OVERRIDE" and f.fields["chan3_raw"] == 1500
        for f in fake.sent()))
    frames = [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]
    assert frames[-1].fields["chan5_raw"] == 2000  # арминг
    # ch1..4 не трогаем: 65535 — «ignore» по спеке MAVLink
    assert frames[-1].fields["chan1_raw"] == 65535
    assert frames[-1].fields["chan3_raw"] == 1500

    # Выключение -> «отпуск» (ch3/ch5 = 1000).
    fake.written.clear()
    backend.motor_test({"enable": False})
    frames = [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]
    assert frames and frames[-1].fields["chan3_raw"] == 1000
    assert frames[-1].fields["chan5_raw"] == 1000
    assert backend.status()["motor_test"]["enabled"] is False

    # Тяга без режима — отказ.
    with pytest.raises(BackendError):
        backend.motor_test({"throttle": 0.5})
    backend.disconnect()


def test_motor_gate_auto_off_by_timeout(monkeypatch):
    monkeypatch.setattr(backend_mod, "MOTOR_TEST_TIMEOUT_S", 0.15)
    backend, fake = make_backend()
    connect(backend, fake)

    backend.motor_test({"enable": True, "confirm": True})
    wait_for(lambda: backend.status()["motor_test"]["enabled"] is False,
             timeout=2.0, message="авто-выключение не сработало")
    state = backend.status()["motor_test"]
    assert state["auto_off"] is True
    # Отпуск отправлен.
    frames = [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]
    assert frames[-1].fields["chan3_raw"] == 1000
    backend.disconnect()


def test_motor_gate_release_on_disconnect():
    """REV MAJOR-2: при disconnect() — «отпуск» ПОКА порт жив + сброс гейта."""
    backend, fake = make_backend()
    connect(backend, fake)
    backend.motor_test({"enable": True, "confirm": True})
    backend.motor_test({"throttle": 0.8})
    wait_for(lambda: any(
        f.name == "RC_CHANNELS_OVERRIDE" and f.fields["chan3_raw"] == 1800
        for f in fake.sent()))

    fake.written.clear()
    backend.disconnect()

    # Отпуск ушёл ДО закрытия порта: ch3/ch5 = 1000 (стоп/разарминг).
    assert fake.opened is False
    frames = [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]
    assert frames, "release-инъекция не отправлена при disconnect"
    assert frames[-1].fields["chan3_raw"] == 1000
    assert frames[-1].fields["chan5_raw"] == 1000
    # Состояние гейта сброшено — reconnect начинает чистым.
    assert backend.status()["motor_test"]["enabled"] is False
    assert backend.status()["motor_test"]["throttle"] == 0.0


def test_motor_gate_release_when_reader_dead(monkeypatch):
    """REV MAJOR-2: авто-off срабатывает и БЕЗ живого read-потока."""
    monkeypatch.setattr(backend_mod, "MOTOR_TEST_TIMEOUT_S", 0.15)
    backend, fake = make_backend()
    connect(backend, fake)
    fake.fail_read = True  # читатель «умирает» (обрыв транспорта)
    time.sleep(0.1)
    backend.motor_test({"enable": True, "confirm": True})
    backend.motor_test({"throttle": 0.5})
    time.sleep(0.3)  # таймаут истёк, но авто-off в _read_loop недоступен

    fake.written.clear()
    status = backend.status()  # проверка таймаута в API-пути
    assert status["motor_test"]["enabled"] is False
    assert status["motor_test"]["auto_off"] is True
    frames = [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]
    assert frames, "release-инъекция не отправлена при мёртвом читателе"
    assert frames[-1].fields["chan3_raw"] == 1000
    assert frames[-1].fields["chan5_raw"] == 1000
    backend.disconnect()


def test_motor_gate_enable_sends_disarm_first():
    """Перед армингом — явный «вниз» (полный цикл переключателя): после
    failsafe-Kill латч снимается ТОЛЬКО положением ch5 < 1300."""
    backend, fake = make_backend()
    connect(backend, fake)
    fake.written.clear()
    backend.motor_test({"enable": True, "confirm": True})
    backend.motor_test({"throttle": 0.5})
    wait_for(lambda: any(
        f.name == "RC_CHANNELS_OVERRIDE" and f.fields["chan5_raw"] == 2000
        for f in fake.sent()))
    frames = [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]
    # ПЕРВЫЙ кадр — «вниз» (ch3/ch5 = 1000), дальше — поток с армингом.
    assert frames[0].fields["chan5_raw"] == 1000
    assert frames[0].fields["chan3_raw"] == 1000
    assert any(f.fields["chan5_raw"] == 2000 for f in frames[1:])
    backend.disconnect()


def test_motor_gate_release_is_last_rc_frame_race(monkeypatch):
    """REV-fix1 MAJOR-1 (детерминированная гонка): протухшая инъекция
    АРМИНГ+ТЯГА не может уйти в транспорт ПОСЛЕ release.

    Оркестрация препции ровно в окне «кадр собран, не записан»: пока
    читатель замер в encode, disconnect отправляет «отпуск». С фиксом
    (гейт + атомарная запись под локом) release всегда последний кадр.
    """
    backend, fake = make_backend()
    connect(backend, fake)
    backend.motor_test({"enable": True, "confirm": True})
    backend.motor_test({"throttle": 0.8})
    wait_for(lambda: any(
        f.name == "RC_CHANNELS_OVERRIDE" and f.fields["chan5_raw"] == 2000
        for f in fake.sent()), message="поток инъекций не пошёл")

    in_window = threading.Event()
    proceed = threading.Event()
    orig_encode = backend_mod.encode

    def blocking_encode(name, fields, seq=0, sysid=255, compid=1):
        if (name == "RC_CHANNELS_OVERRIDE"
                and fields.get("chan5_raw") == 2000
                and not in_window.is_set()):
            in_window.set()
            proceed.wait(3.0)  # ОКНО гонки: кадр собран, запись не прошла
        return orig_encode(name, fields, seq=seq, sysid=sysid, compid=compid)

    monkeypatch.setattr(backend_mod, "encode", blocking_encode)
    wait_for(lambda: in_window.is_set(), message="окно гонки не достигнуто")

    disc = threading.Thread(target=backend.disconnect)
    disc.start()
    time.sleep(0.3)   # disconnect продвинулся (или заблокирован локом — ок)
    proceed.set()
    disc.join(timeout=5)
    assert not disc.is_alive()

    frames = [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]
    release_idx = [i for i, f in enumerate(frames)
                   if f.fields["chan5_raw"] == 1000]
    assert release_idx, "release не отправлен"
    last = release_idx[-1]
    stale = [f for f in frames[last + 1:] if f.fields["chan5_raw"] == 2000]
    assert not stale, \
        "RC-инъекция АРМИНГ ушла ПОСЛЕ release (гонка воспроизведена)"


def assert_release_is_last(frames) -> None:
    """Инвариант: после ПОСЛЕДНЕГО кадра-«отпуска» нет кадра АРМИНГ."""
    rel = [i for i, f in enumerate(frames) if f.fields["chan5_raw"] == 1000]
    assert rel, "кадр release не найден"
    stale = [f for f in frames[rel[-1] + 1:] if f.fields["chan5_raw"] == 2000]
    assert not stale, "RC-инъекция АРМИНГ ушла ПОСЛЕ release"


def test_motor_gate_enable_during_teardown_rejected():
    """REV-fix2 MAJOR-1 (детерминированно): motor_test(enable) в окне
    teardown disconnect() ОТКЛОНЯЕТСЯ структурно (conn_state=closing) —
    иначе гейт переоткрывался и АРМИНГ+ТЯГА шли ПОСЛЕ «отпуска»,
    а release нового «сеанса» терялся (FC держал тягу до 15 с)."""
    backend, fake = make_backend()
    connect(backend, fake)
    backend.motor_test({"enable": True, "confirm": True})
    backend.motor_test({"throttle": 0.5})
    wait_for(lambda: any(
        f.name == "RC_CHANNELS_OVERRIDE" and f.fields["chan5_raw"] == 2000
        for f in fake.sent()), message="поток инъекций не пошёл")

    # Держим читателя: disconnect застревает в reader.join — окно teardown
    # (после release, до transport=None) шириной ~2 с. Ждём, пока читатель
    # РЕАЛЬНО сядет в read(), иначе он может выйти по _stop без блокировки.
    fake.read_block = threading.Event()
    wait_for(lambda: fake.read_waiting, message="читатель не сел в read()")
    disc = threading.Thread(target=backend.disconnect)
    disc.start()
    wait_for(lambda: backend.status()["conn_state"] == "closing",
             message="disconnect не вошёл в closing")
    wait_for(lambda: any(
        f.name == "RC_CHANNELS_OVERRIDE" and f.fields["chan5_raw"] == 1000
        for f in fake.sent()), message="release не ушёл в closing")

    # Попытки в окне teardown — структурный отказ.
    with pytest.raises(BackendError):
        backend.motor_test({"enable": True, "confirm": True})
    with pytest.raises(BackendError):
        backend.motor_test({"throttle": 0.9})

    fake.read_block.set()
    disc.join(timeout=5)
    assert not disc.is_alive()

    frames = [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]
    assert_release_is_last(frames)
    # Состояние чистое — «зависший» тест не переезжает в следующую сессию.
    state = backend.status()["motor_test"]
    assert state["enabled"] is False
    assert state["throttle"] == 0.0


def test_motor_gate_enable_during_idle_teardown_rejected():
    """REV-fix2 MAJOR-1, худший случай: enable при idle-сессии (used==False)
    в окне teardown — отказ, НИ ОДНОГО RC-кадра (прежде release не шёл
    вообще, а арминг-кадры нового «сеанса» уходили в транспорт)."""
    backend, fake = make_backend()
    connect(backend, fake)
    fake.written.clear()

    fake.read_block = threading.Event()
    wait_for(lambda: fake.read_waiting, message="читатель не сел в read()")
    disc = threading.Thread(target=backend.disconnect)
    disc.start()
    wait_for(lambda: backend.status()["conn_state"] == "closing",
             message="disconnect не вошёл в closing")

    with pytest.raises(BackendError):
        backend.motor_test({"enable": True, "confirm": True})

    fake.read_block.set()
    disc.join(timeout=5)
    time.sleep(0.2)  # дать читателю дорваться до конца
    frames = [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]
    assert not frames, f"RC-кадры ушли при idle-teardown: {len(frames)}"


def test_motor_off_without_use_and_double_off():
    """REV-fix2 MINOR-2 (остаток): release только при реальном переходе
    enabled->off — off без использования и двойной off кадров не шлют."""
    backend, fake = make_backend()
    connect(backend, fake)
    fake.written.clear()
    backend.motor_test({"enable": False})  # off без использования
    assert not [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]

    backend.motor_test({"enable": True, "confirm": True})
    backend.motor_test({"enable": False})   # «вниз» + release
    frames = [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]
    assert len([f for f in frames if f.fields["chan5_raw"] == 1000]) == 2
    n = len(frames)
    backend.motor_test({"enable": False})   # повторный off — молча
    time.sleep(0.2)
    assert len([f for f in fake.sent()
                if f.name == "RC_CHANNELS_OVERRIDE"]) == n
    backend.disconnect()


def test_disconnect_no_release_when_gate_unused():
    """REV-fix1 MINOR-4: без использования теста release не шлётся —
    кадр ch3/ch5=1000 срезал бы тягу пилоту от радио на время радиокадра."""
    backend, fake = make_backend()
    connect(backend, fake)
    fake.written.clear()
    backend.disconnect()
    frames = [f for f in fake.sent() if f.name == "RC_CHANNELS_OVERRIDE"]
    assert not frames, "release отправлен при неиспользованном гейте"


def test_motor_gate_remaining_s_counts_down(monkeypatch):
    """REV-fix1 MINOR-3: remaining_s из бэкенда уменьшается и обнуляется."""
    monkeypatch.setattr(backend_mod, "MOTOR_TEST_TIMEOUT_S", 5.0)
    backend, fake = make_backend()
    connect(backend, fake)
    state = backend.motor_test({"enable": True, "confirm": True})
    assert 0.0 < state["remaining_s"] <= 5.0
    time.sleep(0.3)
    later = backend.status()["motor_test"]
    assert later["remaining_s"] < state["remaining_s"]
    off = backend.motor_test({"enable": False})
    assert off["enabled"] is False
    assert off["remaining_s"] == 0.0
    backend.disconnect()


def test_params_repair_waits_for_first_value():
    """REV-fix1 MINOR-3: ремонт не самоотменяется при expected == 0 —
    дожидается первого PARAM_VALUE и дозапрашивает дыры."""
    backend, fake = make_backend()
    connect(backend, fake)
    fake.written.clear()
    backend.params_read()
    # 0.6 с без единого PARAM_VALUE (медленный туннель) — ремонт жив
    time.sleep(0.6)
    fake.feed(mavcodec.encode("PARAM_VALUE", dict(
        param_id="A", param_value=1.0, param_type=9, param_count=3,
        param_index=0)))
    wait_for(lambda: any(
        f.name == "PARAM_REQUEST_READ" and f.fields["param_index"] in (1, 2)
        for f in fake.sent()), timeout=3.0,
        message="ремонт не дозапросил дыры после первого PARAM_VALUE")
    backend.disconnect()


def test_motor_gate_throttle_validation():
    backend, fake = make_backend()
    connect(backend, fake)
    backend.motor_test({"enable": True, "confirm": True})
    with pytest.raises(BackendError):
        backend.motor_test({"throttle": 2.0})
    with pytest.raises(BackendError):
        backend.motor_test({"throttle": "много"})
    backend.disconnect()
