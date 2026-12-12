"""Тесты бэкенда fcweb: модель телеметрии, параметры (PARAM_*), CLI,
safety-gate моторов."""

import threading
import time

import backend as backend_mod
import mavcodec
import pytest
from backend import BackendError, FcBackend
from transports import FcTransport


class FakeTransport(FcTransport):
    """Скриптуемый транспорт: запись — в список кадров, чтение — из очереди."""

    kind = "fake"

    def __init__(self):
        self.written = bytearray()
        self._feed = bytearray()
        self._lock = threading.Lock()
        self.opened = False

    def open(self):
        self.opened = True

    def close(self):
        self.opened = False

    def read(self):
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
    assert frames[-1].fields["chan1_raw"] == 0     # ch1..4 не трогаем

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


def test_motor_gate_throttle_validation():
    backend, fake = make_backend()
    connect(backend, fake)
    backend.motor_test({"enable": True, "confirm": True})
    with pytest.raises(BackendError):
        backend.motor_test({"throttle": 2.0})
    with pytest.raises(BackendError):
        backend.motor_test({"throttle": "много"})
    backend.disconnect()
