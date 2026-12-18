"""Тесты HTTP-сервера fcweb: JSON API (статус/телеметрия/параметры/CLI/
моторы/соединение) и отдача статики."""

import http.client
import json
import threading
import time

import mavcodec
import pytest
from backend import FcBackend
from server import make_server

from test_backend import FakeTransport, wait_for


class ServerFixture:
    def __init__(self):
        self.fake = FakeTransport()
        self.backend = FcBackend(
            transport_factory=lambda kind, port: self.fake)
        self.server = make_server("127.0.0.1", 0, self.backend)
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(target=self.server.serve_forever,
                                       daemon=True)
        self.thread.start()

    def request(self, method: str, path: str, body: dict | None = None):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        try:
            headers = {}
            payload = None
            if body is not None:
                payload = json.dumps(body).encode()
                headers["Content-Type"] = "application/json"
            conn.request(method, path, body=payload, headers=headers)
            res = conn.getresponse()
            raw = res.read()
            ctype = res.getheader("Content-Type", "")
            data = json.loads(raw) if "json" in ctype else raw
            return res.status, data
        finally:
            conn.close()

    def close(self):
        self.backend.disconnect()
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture()
def srv():
    fixture = ServerFixture()
    yield fixture
    fixture.close()


def test_static_index(srv):
    status, body = srv.request("GET", "/")
    assert status == 200
    assert b"<html" in body.lower()
    assert b"fc configurator" in body.lower()
    # Никаких CDN/внешних ресурсов.
    assert b"cdn." not in body and b"http://" not in body.replace(
        b"http://www.w3.org", b"")


def test_status_before_connect(srv):
    status, data = srv.request("GET", "/api/status")
    assert status == 200
    assert data["ok"] is True
    assert data["connected"] is False


def test_connect_telemetry_disconnect_flow(srv):
    status, data = srv.request("POST", "/api/connect",
                               {"transport": "usb", "port": "fake"})
    assert status == 200
    assert data["connected"] is True
    assert data["transport"] == "usb"

    srv.fake.feed(mavcodec.encode("ATTITUDE", dict(
        time_boot_ms=3000, roll=0.5, pitch=0.0, yaw=0.0,
        rollspeed=0.0, pitchspeed=0.0, yawspeed=0.0)))
    wait_for(lambda: srv.request("GET", "/api/telemetry")[1]["telemetry"]
             ["uptime_s"] > 0)
    _, data = srv.request("GET", "/api/telemetry")
    tel = data["telemetry"]
    assert tel["attitude"]["roll_rad"] == pytest.approx(0.5)

    status, data = srv.request("POST", "/api/disconnect")
    assert status == 200
    assert data["connected"] is False


def test_connect_validation_errors(srv):
    status, data = srv.request("POST", "/api/connect",
                               {"transport": "wifi", "port": "x"})
    assert status == 400
    assert data["ok"] is False
    status, data = srv.request("POST", "/api/connect",
                               {"transport": "usb", "port": ""})
    assert status == 400


def test_params_api(srv):
    srv.request("POST", "/api/connect", {"transport": "usb", "port": "fake"})
    status, data = srv.request("POST", "/api/params/read")
    assert status == 200 and data["sent"] is True

    srv.fake.feed(mavcodec.encode("PARAM_VALUE", dict(
        param_id="PID_ROLL_KP", param_value=2.5, param_type=9, param_count=1,
        param_index=0)))
    wait_for(lambda: srv.request("GET", "/api/params")[1]["params"])
    _, data = srv.request("GET", "/api/params")
    assert data["params"][0]["name"] == "PID_ROLL_KP"
    assert data["params"][0]["value"] == pytest.approx(2.5)

    srv.fake.written.clear()
    status, data = srv.request("POST", "/api/params/set",
                               {"name": "PID_ROLL_KP", "value": 3.0})
    assert status == 200
    frames = srv.fake.sent()
    assert [f.name for f in frames] == ["PARAM_SET"]

    status, data = srv.request("POST", "/api/params/set", {"name": ""})
    assert status == 400


def test_params_set_nan_rejected_over_http(srv):
    """REV MAJOR-1: JSON NaN доходит до бэкенда — должен быть 400."""
    srv.request("POST", "/api/connect", {"transport": "usb", "port": "fake"})
    srv.fake.written.clear()
    for bad in (float("nan"), float("inf")):
        status, data = srv.request("POST", "/api/params/set",
                                   {"name": "PID_ROLL_KP", "value": bad})
        assert status == 400
        assert data["ok"] is False
    assert not any(f.name == "PARAM_SET" for f in srv.fake.sent())


def test_cli_api(srv):
    srv.request("POST", "/api/connect", {"transport": "usb", "port": "fake"})
    status, data = srv.request("POST", "/api/cli", {"command": "help"})
    assert status == 200
    assert any("reboot" in line for line in data["output"])

    srv.fake.written.clear()
    status, data = srv.request("POST", "/api/cli", {"command": "reboot"})
    assert status == 200
    assert srv.fake.sent()[0].name == "COMMAND_LONG"

    status, data = srv.request("POST", "/api/cli", {"command": "мусор"})
    assert status == 400


def test_motors_gate_api(srv):
    srv.request("POST", "/api/connect", {"transport": "usb", "port": "fake"})

    # Без подтверждения — 400.
    status, data = srv.request("POST", "/api/motors/test", {"enable": True})
    assert status == 400

    status, data = srv.request("POST", "/api/motors/test",
                               {"enable": True, "confirm": True})
    assert status == 200
    assert data["motor_test"]["enabled"] is True

    status, data = srv.request("POST", "/api/motors/test", {"throttle": 0.4})
    assert status == 200
    assert data["motor_test"]["throttle"] == pytest.approx(0.4)

    status, data = srv.request("POST", "/api/motors/test", {"enable": False})
    assert status == 200
    assert data["motor_test"]["enabled"] is False


def test_log_incremental(srv):
    srv.request("POST", "/api/connect", {"transport": "usb", "port": "fake"})
    srv.fake.feed(mavcodec.encode("STATUSTEXT", dict(
        severity=6, text="net: mav tx 1 rx 1", id=0, chunk_seq=0)))
    wait_for(lambda: srv.request("GET", "/api/log?after=0")[1]["entries"])
    _, data = srv.request("GET", "/api/log?after=0")
    seq = data["next"]
    assert data["entries"]
    # Инкрементально: старые записи не повторяются.
    _, data = srv.request("GET", f"/api/log?after={seq}")
    assert data["entries"] == []


def test_unknown_route(srv):
    status, data = srv.request("GET", "/api/nope")
    assert status == 404
    assert data["ok"] is False
    status, data = srv.request("POST", "/api/nope", {})
    assert status == 404
