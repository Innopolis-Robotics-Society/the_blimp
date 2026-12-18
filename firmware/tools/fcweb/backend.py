"""Модель FC-конфигуратора: живая телеметрия, параметры, CLI, safety-gate
моторов. Транспорт (USB или blimpnet) скрыт за FcTransport: фоновый читатель
пишет разобранные MAVLink-сообщения в модель, HTTP-потоки читают снапшоты и
кладут команды (thread-safe через блокировку).

Параметры (ADR-0005): полная поверхность PARAM_* FC — чтение списка
(PARAM_REQUEST_LIST) и запись (PARAM_SET); значения RAM-only (см. handoff).

Safety-gate моторов (по духу Betaflight Motors tab): тест-слайдер живёт
ТОЛЬКО в явном режиме «тестирование моторов» (подтверждение + авто-выключение
по таймауту 30 с, по умолчанию выключен). В режиме бэкенд повторяет
RC_CHANNELS_OVERRIDE: ch3 — тяга, ch5 — переключатель арминга
(BLIMP_RC_ARM_CH=5); при выключении — «отпуск» (ch3/ch5 = 1000).
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque

from mavcodec import (MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, MAV_MODE_FLAG_SAFETY_ARMED,
                       MAV_RESULT, MAV_SEVERITY, MavlinkParser, encode)
from transports import (BlimpnetTransport, FcTransport, TransportError,
                        UsbTransport)

# Авто-выключение режима тестирования моторов, с.
MOTOR_TEST_TIMEOUT_S = 30.0

# Период повтора RC_CHANNELS_OVERRIDE в режиме теста, с (радио может
# перезаписывать каналы — повторяем 8 Гц). ВАЖНО: это НЕ таймаут безопасности —
# потеря RC убивает контур у FC только по BLIMP_RC_TIMEOUT_MS = 15000 мс (15 с!),
# поэтому «отпуск» (ch3/ch5 = 1000) обязателен при disconnect()/смерти читателя.
RC_OVERRIDE_PERIOD_S = 0.125

# Диапазон микросекунд RC (приём FC: [988..2012], 0/65534/65535 — ignore).
RC_US_MIN = 988
RC_US_MAX = 2012

# Каналы впрыска теста: ch3 — тяга (kRcForward), ch5 — арминг (BLIMP_RC_ARM_CH).
TEST_THROTTLE_CH = 3
TEST_ARM_CH = 5

# RC_CHANNELS_OVERRIDE: 65535 — «ignore» по спеке MAVLink (не трогать канал);
# 0 по спеке — release (наш FC держит прежнее и для 0, и для 65535, но
# 65535 однозначнее для чужих GCS).
RC_IGNORE = 65535

# Глубина журнала событий.
LOG_LIMIT = 200

# Кадры/сообщения в окне 1 с для частоты пакетов.
_PPS_WINDOW_S = 1.0


class BackendError(Exception):
    """Ошибка запроса к бэкенду (неверные данные/состояние)."""


class FcBackend:
    """Модель + транспорт FC (см. докстринг модуля)."""

    def __init__(self, transport_factory=None, clock=time.monotonic) -> None:
        self._clock = clock
        self._transport_factory = transport_factory or _default_transport_factory
        self._lock = threading.RLock()
        self._transport: FcTransport | None = None
        self._reader: threading.Thread | None = None
        self._stop = threading.Event()
        self._parser = MavlinkParser()

        self._log: deque[dict] = deque(maxlen=LOG_LIMIT)
        self._log_seq = 0
        self._msg_times: deque[float] = deque(maxlen=512)

        self._model = {
            "uptime_s": 0.0,
            "armed": False,
            "base_mode": 0,
            "system_status": 0,
            "battery_mv": 0,
            "sensors_present": 0,
            "sensors_enabled": 0,
            "sensors_health": 0,
            "attitude": {"roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": 0.0,
                         "roll_rps": 0.0, "pitch_rps": 0.0, "yaws_rps": 0.0},
            "position_m": [0.0, 0.0, 0.0],
            "velocity_mps": [0.0, 0.0, 0.0],
            "rc_us": [0] * 16,
            "rc_rssi": 0,
            "motors": [0, 0, 0, 0],
            "uwb": {"x_m": 0.0, "y_m": 0.0, "z_m": 0.0, "age_ms": 0,
                    "quality": 0, "valid": False},
            "fw_banner": "",   # первый STATUSTEXT старта (версия/сборка)
        }
        self._params: dict[int, dict] = {}
        self._params_expected = 0
        # Дочинка списка параметров: теряемые в потоке PARAM_VALUE запрашиваются
        # по одному (PARAM_REQUEST_READ по индексу — один кадр, надёжно).
        self._params_refresh = {"active": False, "attempts": 0, "last": 0.0}
        self._motor_test = {
            "enabled": False,
            "deadline": 0.0,
            "throttle": 0.0,
            "auto_off": False,
        }
        # Гейт RC-инъекций (REV-fix1 MAJOR-1): после release ни один RC-кадр
        # не может уйти в транспорт (инвариант проверяется ПОД локом в точке
        # записи — иначе гонка со снапшотом read-потока клала АРМИНГ+ТЯГУ
        # ПОСЛЕ «отпуска» и FC держал тягу до BLIMP_RC_TIMEOUT_MS = 15 с).
        self._rc_released = True    # гейт закрыт до motor_test(enable)
        self._rc_session_used = False  # тест моторов включался в этой сессии
        # Жизненный цикл соединения (REV-fix2 MAJOR-1): open -> closing ->
        # closed. enable/инъекции в closing/closed невозможны В ПРИНЦИПЕ —
        # проверка в той же критической секции, где открывается гейт;
        # disconnect атомарно переводит в closing и пишет «отпуск» последним.
        self._conn_state = "closed"
        self._frames_total = 0
        self._last_frame_t = 0.0
        self._transport_kind = None
        self._transport_port = ""

    # ------------------------------------------------------------- статус/данные

    def status(self) -> dict:
        """Состояние соединения и транспорта."""
        self._motor_test_expire_check()
        with self._lock:
            transport = self._transport
            kind = self._transport_kind
            stats = transport.stats() if transport is not None else {}
            pps = self._pps_locked()
            return {
                "connected": transport is not None,
                "conn_state": self._conn_state,
                "transport": kind if transport else None,
                "port": stats.get("port"),
                "packets_per_s": round(pps, 1),
                "frames_total": self._frames_total,
                "params_count": len(self._params),
                "params_expected": self._params_expected,
                "motor_test": self._motor_test_state_locked(),
                "transport_stats": stats,
            }

    def telemetry(self) -> dict:
        """Снапшот живых данных (все вкладки одним ответом)."""
        self._motor_test_expire_check()
        with self._lock:
            snapshot = dict(self._model)
            snapshot["attitude"] = dict(self._model["attitude"])
            snapshot["position_m"] = list(self._model["position_m"])
            snapshot["velocity_mps"] = list(self._model["velocity_mps"])
            snapshot["rc_us"] = list(self._model["rc_us"])
            snapshot["motors"] = list(self._model["motors"])
            snapshot["uwb"] = dict(self._model["uwb"])
            snapshot["motor_test"] = self._motor_test_state_locked()
            snapshot["packets_per_s"] = round(self._pps_locked(), 1)
            return snapshot

    def log(self, after: int = 0) -> dict:
        """Журнал событий (инкрементально: только записи с seq > after)."""
        with self._lock:
            entries = [dict(e) for e in self._log if e["seq"] > after]
            return {"entries": entries, "next": self._log_seq,
                    "reset": after > self._log_seq}

    # ------------------------------------------------------------- параметры

    def params(self) -> list[dict]:
        """Кэш параметров FC (после PARAM_REQUEST_LIST/read)."""
        with self._lock:
            items = [dict(self._params[i]) for i in sorted(self._params)]
            expected = self._params_expected
        for item in items:
            item["complete"] = len(items) >= expected > 0
            item["ram_only"] = True
        return items

    def params_read(self) -> dict:
        """Опросить полную поверхность параметров (PARAM_REQUEST_LIST)."""
        frame = encode("PARAM_REQUEST_LIST",
                       {"target_system": self._sysid(), "target_component": 0})
        self._send(frame)
        with self._lock:
            # Кэш чистится: устаревшие записи не должны выглядеть свежими
            # (ремонт дозапрашивает только ПРОПУЩЕННЫЕ индексы).
            self._params.clear()
            self._params_refresh = {"active": True, "attempts": 0,
                                    "last": self._clock()}
        self._log_app("params: запрошен список PARAM_REQUEST_LIST")
        return {"sent": True}

    def params_set(self, name: str, value: float) -> dict:
        """Записать параметр (PARAM_SET; FC зажимает в свой диапазон)."""
        if not name or len(name) > 16:
            raise BackendError("имя параметра: 1..16 символов")
        try:
            value = float(value)
        except (TypeError, ValueError) as e:
            raise BackendError(f"значение не число: {value!r}") from e
        if not math.isfinite(value):
            # NaN/Inf проходят любой зажим min/max — отклоняются и здесь,
            # и в FC (ParamTable::set).
            raise BackendError(
                f"значение не конечно ({value!r}): NaN/Inf отклоняются")
        frame = encode("PARAM_SET", {
            "target_system": self._sysid(), "target_component": 0,
            "param_id": name, "param_value": value, "param_type": 9,
        })
        self._send(frame)
        self._log_app(f"params: PARAM_SET {name} = {value:g} (эхо PARAM_VALUE)")
        return {"sent": True, "name": name, "value": value}

    # ------------------------------------------------------------- CLI

    def cli(self, command: str) -> dict:
        """Команда консоли FC: текст -> MAVLink; ответы — в журнале."""
        parts = (command or "").strip().split()
        if not parts:
            raise BackendError("пустая команда")
        cmd = parts[0].lower()

        if cmd == "help":
            return {"output": [
                "Команды: help, status, params, reboot, dfu, "
                "cmd <id> [p1..p7]",
                "reboot — MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN (param1=1);",
                "dfu — то же, param1=3 (остаться в bootloader).",
            ]}
        if cmd == "status":
            with self._lock:
                model = self._model
                return {"output": [
                    f"uptime: {model['uptime_s']:.0f} с",
                    f"armed: {model['armed']}  "
                    f"battery: {model['battery_mv']} мВ",
                    f"sensors: present=0x{model['sensors_present']:x} "
                    f"health=0x{model['sensors_health']:x}",
                    f"packets/s: {self._pps_locked():.1f}",
                ]}
        if cmd == "params":
            self.params_read()
            return {"output": ["params: PARAM_REQUEST_LIST отправлен "
                               "(список придёт в PARAM_VALUE)"]}
        if cmd in ("reboot", "dfu"):
            param1 = 1.0 if cmd == "reboot" else 3.0
            self._command_long(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, [param1])
            self._log_app(f"cli: {cmd} -> COMMAND_LONG 246 param1={param1:g}")
            return {"output": [f"отправлено: {cmd} (ответ COMMAND_ACK — "
                               f"в журнале)"]}
        if cmd == "cmd":
            try:
                command_id = int(parts[1], 0)
                params = [float(x) for x in parts[2:9]]
            except (IndexError, ValueError) as e:
                raise BackendError(
                    "синтаксис: cmd <id> [p1..p7]") from e
            self._command_long(command_id, params)
            self._log_app(f"cli: cmd {command_id} -> COMMAND_LONG")
            return {"output": [f"отправлено: COMMAND_LONG {command_id}"]}
        raise BackendError(f"неизвестная команда {cmd!r} (help — список)")

    # ------------------------------------------------------------- моторы

    def motor_test(self, body: dict) -> dict:
        """Управление safety-gate: {enable: bool, confirm: bool, throttle: 0..1}."""
        self._motor_test_expire_check()
        with self._lock:
            state = self._motor_test_state_locked()
        if "enable" in body:
            if body["enable"]:
                if not body.get("confirm"):
                    raise BackendError("нужно явное подтверждение "
                                       "(confirm: true)")
                # Полный цикл переключателя: СНАЧАЛА «вниз» (ch5=1000) —
                # снятие латча Kill/switch_high_ в FC (update_arming требует
                # фронт подъёма после «вниз»), ПОТОМ поток с ch5=2000.
                # СТРУКТУРНО (REV-fix2 MAJOR-1): гейт открывается ТОЛЬКО на
                # полностью открытом соединении — в той же критической
                # секции, что и «вниз»; в closing/closed — отказ, иначе
                # enable в окне teardown уводил АРМИНГ ПОСЛЕ release.
                with self._lock:
                    if self._conn_state != "open" or self._transport is None:
                        raise BackendError(
                            "нет соединения (идёт отключение?)")
                    self._rc_released = False
                    self._rc_session_used = True
                    self._motor_test["enabled"] = True
                    self._motor_test["auto_off"] = False
                    self._motor_test["deadline"] = (
                        self._clock() + MOTOR_TEST_TIMEOUT_S)
                    self._send_rc_override(
                        {TEST_THROTTLE_CH: 1000, TEST_ARM_CH: 1000})
                self._log_app("motor-test: ВКЛЮЧЁН (авто-выключение "
                              f"{MOTOR_TEST_TIMEOUT_S:.0f} с)")
            else:
                self._motor_test_off(auto=False)
            with self._lock:
                return self._motor_test_state_locked()
        if "throttle" in body:
            try:
                throttle = float(body["throttle"])
            except (TypeError, ValueError) as e:
                raise BackendError(f"throttle не число: {body['throttle']!r}") from e
            if not 0.0 <= throttle <= 1.0:
                raise BackendError("throttle: 0..1")
            with self._lock:
                if self._conn_state != "open":
                    raise BackendError("нет соединения (идёт отключение?)")
                if not self._motor_test["enabled"]:
                    raise BackendError("тест моторов выключен (enable: true)")
                self._motor_test["throttle"] = throttle
                return self._motor_test_state_locked()
        return state

    def _motor_test_off(self, auto: bool) -> None:
        with self._lock:
            self._motor_test_off_locked(auto)

    def _motor_test_off_locked(self, auto: bool) -> None:
        """Выключить тест (вызывается под self._lock).

        Release шлётся ТОЛЬКО при реальном переходе enabled -> off
        (REV-fix2 MINOR-2: off без использования / двойной off не шлют
        кадров — иначе кратковременный срез тяги пилоту от радио).
        """
        was_enabled = self._motor_test["enabled"]
        self._motor_test["enabled"] = False
        self._motor_test["throttle"] = 0.0
        self._motor_test["auto_off"] = auto
        if not was_enabled:
            return
        # «Отпуск» — ПОСЛЕДНИЙ RC-кадр подключённой сессии: гейт
        # закрывается в той же критической секции (REV-fix1 MAJOR-1).
        try:
            self._send_rc_override(
                {TEST_THROTTLE_CH: 1000, TEST_ARM_CH: 1000}, release=True)
        except BackendError:
            self._log_app("motor-test: release не ушёл (порт закрыт?) — "
                          "стоп по RC-таймауту FC", "WARNING")
        self._log_app("motor-test: выключен"
                      + (" (авто по таймауту)" if auto else ""))

    def _motor_test_expire_check(self) -> None:
        """Авто-выключение по таймауту НЕЗАВИСИМО от read-потока.

        Без этого обрыв читателя оставлял бы гейт включённым навсегда
        (авто-off жил только в _read_loop), а последняя инъекция арминг+тяга
        держится в FC до BLIMP_RC_TIMEOUT_MS=15000 мс.
        """
        with self._lock:
            expired = (self._motor_test["enabled"] and
                       self._clock() >= self._motor_test["deadline"])
        if expired:
            self._motor_test_off(auto=True)

    def _motor_test_state_locked(self) -> dict:
        state = dict(self._motor_test)
        state["remaining_s"] = (max(0.0, self._motor_test["deadline"] -
                                   self._clock()) if state["enabled"] else 0.0)
        return state

    # ------------------------------------------------------------- соединение

    def connect(self, kind: str, port_path: str) -> dict:
        """Подключиться (переключение транспортов — без перезапуска)."""
        if kind not in ("usb", "blimpnet"):
            raise BackendError(f"неизвестный транспорт {kind!r} "
                               "(usb | blimpnet)")
        if not port_path:
            raise BackendError("не указан порт")
        self.disconnect()
        transport = self._transport_factory(kind, port_path)
        try:
            transport.open()
        except TransportError as e:
            raise BackendError(str(e)) from e
        with self._lock:
            self._transport = transport
            self._transport_kind = kind
            self._transport_port = port_path
            self._parser = MavlinkParser()
            # Новая сессия — чистое состояние (REV-fix2: «зависший» тест и
            # гейт не переезжают между сессиями).
            self._conn_state = "open"
            self._rc_session_used = False
            self._rc_released = True
            self._motor_test = {
                "enabled": False, "deadline": 0.0,
                "throttle": 0.0, "auto_off": False,
            }
        self._stop.clear()
        self._reader = threading.Thread(target=self._read_loop,
                                        daemon=True, name="fcweb-reader")
        self._reader.start()
        self._log_app(f"connect: {kind} ({port_path})")
        # Приветствие: опрос параметров (полная поверхность, ADR-0005).
        self.params_read()
        return self.status()

    def disconnect(self) -> dict:
        """Отключиться (идемпотентно)."""
        # Структурная гарантия (REV-fix2 MAJOR-1): переход в "closing" и
        # «отпуск» — в ОДНОЙ критической секции. enable/инъекции в
        # closing/closed невозможны В ПРИНЦИПЕ (проверка в той же секции,
        # где открывается гейт) — «отпуск» гарантированно ПОСЛЕДНИЙ RC-кадр
        # сессии, даже при конкурентном enable в окне teardown. Состояние
        # теста чистится здесь (не переезжает в следующую сессию).
        with self._lock:
            if self._conn_state == "open":
                self._conn_state = "closing"
                # release — только при реальном enabled (MINOR-2); повторный
                # release невозможен (гейт/переход под тем же локом).
                self._motor_test_off_locked(auto=False)
                self._motor_test = {
                    "enabled": False, "deadline": 0.0,
                    "throttle": 0.0, "auto_off": False,
                }
                self._rc_session_used = False
        self._stop.set()
        reader = self._reader
        self._reader = None
        if reader is not None:
            reader.join(timeout=2.0)
        with self._lock:
            transport = self._transport
            self._transport = None
            self._conn_state = "closed"
        if transport is not None:
            try:
                transport.close()
            except Exception:  # noqa: BLE001 - закрытие best-effort
                pass
            self._log_app("disconnect")
        return self.status()

    # ------------------------------------------------------------- внутреннее

    def _sysid(self) -> int:
        return 1

    def _send(self, frame: bytes) -> None:
        with self._lock:
            transport = self._transport
        if transport is None:
            raise BackendError("нет соединения")
        try:
            transport.write(frame)
        except TransportError as e:
            raise BackendError(str(e)) from e

    def _command_long(self, command_id: int, params: list[float]) -> None:
        padded = list(params) + [0.0] * (7 - len(params))
        frame = encode("COMMAND_LONG", {
            "target_system": self._sysid(), "target_component": 1,
            "command": command_id, "confirmation": 0,
            **{f"param{i + 1}": padded[i] for i in range(7)},
        })
        self._send(frame)

    def _send_rc_override(self, channels: dict[int, int], *, release: bool = False) -> bool:
        """RC-кадр АТОМАРНО (сборка+запись под self._lock).

        Гейт _rc_released проверяется в точке записи: ПОСЛЕ «отпуска» ни один
        RC-кадр (read-поток / API / таймер) не уйдёт в транспорт — иначе
        протухшая инъекция АРМИНГ+ТЯГА после release перевзводила бы арминг
        (FC держит тягу до BLIMP_RC_TIMEOUT_MS = 15 с).
        release=True — сам «отпуск»: сначала закрыть гейт, потом писать.
        False — кадр пропущен гейтом.
        """
        with self._lock:
            if self._rc_released and not release:
                return False
            if release:
                self._rc_released = True
            fields = {"target_system": self._sysid(), "target_component": 1}
            for i in range(1, 19):
                value = int(channels.get(i, RC_IGNORE))
                if value != RC_IGNORE:
                    value = max(RC_US_MIN, min(RC_US_MAX, value))
                fields[f"chan{i}_raw"] = value
            self._send(encode("RC_CHANNELS_OVERRIDE", fields))
            return True

    def _log_app(self, text: str, severity: str = "INFO") -> None:
        with self._lock:
            self._log_seq += 1
            self._log.append({"seq": self._log_seq, "t": round(self._clock(), 3),
                              "severity": severity, "source": "app",
                              "text": text})

    def _log_fc(self, severity: int, text: str) -> None:
        with self._lock:
            self._log_seq += 1
            self._log.append({
                "seq": self._log_seq, "t": round(self._clock(), 3),
                "severity": MAV_SEVERITY.get(severity, str(severity)),
                "source": "fc", "text": text,
            })

    def _pps_locked(self) -> float:
        now = self._clock()
        window = [t for t in self._msg_times if now - t <= _PPS_WINDOW_S]
        if not window:
            return 0.0
        return len(window) / _PPS_WINDOW_S

    def _read_loop(self) -> None:
        """Фоновый читатель: транспорт -> парсер -> модель; повтор RC в тесте."""
        parser = self._parser
        last_override = 0.0
        while not self._stop.is_set():
            with self._lock:
                transport = self._transport
            if transport is None:
                return
            try:
                data = transport.read()
            except TransportError as e:
                self._log_app(f"транспорт: {e}", "ERROR")
                return
            for frame in parser.feed(data):
                self._handle_frame(frame)

            # Повтор RC-инъекций в режиме теста + авто-выключение.
            now = self._clock()
            self._motor_test_expire_check()
            with self._lock:
                test_on = self._motor_test["enabled"]
                throttle = self._motor_test["throttle"]
            if test_on and now - last_override >= RC_OVERRIDE_PERIOD_S:
                last_override = now
                us = int(1000 + 1000 * throttle)
                try:
                    self._send_rc_override(
                        {TEST_THROTTLE_CH: us, TEST_ARM_CH: 2000})
                except BackendError:
                    pass
            self._params_repair(now)
            if not data:
                self._stop.wait(0.01)

    def _params_repair(self, now: float) -> None:
        """Дозапросить потерянные PARAM_VALUE (по одному, по индексу)."""
        with self._lock:
            refresh = self._params_refresh
            if not refresh["active"] or now - refresh["last"] < 0.4:
                return
            refresh["last"] = now
            expected = self._params_expected
            missing = [i for i in range(expected) if i not in self._params]
            if expected > 0 and not missing:
                refresh["active"] = False
                return
            if refresh["attempts"] > 10:
                refresh["active"] = False  # 10 раундов без прогресса — хватит
                return
            refresh["attempts"] += 1
        for index in missing[:2]:
            try:
                self._send(encode("PARAM_REQUEST_READ", {
                    "target_system": self._sysid(), "target_component": 0,
                    "param_index": index, "param_id": "",
                }))
            except BackendError:
                return

    def _handle_frame(self, frame) -> None:
        fields = frame.fields
        now = self._clock()
        with self._lock:
            self._frames_total += 1
            self._msg_times.append(now)
            model = self._model
        if frame.name == "HEARTBEAT":
            with self._lock:
                model["armed"] = bool(
                    fields["base_mode"] & MAV_MODE_FLAG_SAFETY_ARMED)
                model["base_mode"] = fields["base_mode"]
                model["system_status"] = fields["system_status"]
        elif frame.name == "SYS_STATUS":
            with self._lock:
                model["battery_mv"] = fields["voltage_battery"]
                model["sensors_present"] = fields[
                    "onboard_control_sensors_present"]
                model["sensors_enabled"] = fields[
                    "onboard_control_sensors_enabled"]
                model["sensors_health"] = fields[
                    "onboard_control_sensors_health"]
        elif frame.name == "ATTITUDE":
            with self._lock:
                model["uptime_s"] = fields["time_boot_ms"] / 1000.0
                att = model["attitude"]
                att["roll_rad"] = fields["roll"]
                att["pitch_rad"] = fields["pitch"]
                att["yaw_rad"] = fields["yaw"]
                att["roll_rps"] = fields["rollspeed"]
                att["pitch_rps"] = fields["pitchspeed"]
                att["yaws_rps"] = fields["yawspeed"]
        elif frame.name == "LOCAL_POSITION_NED":
            with self._lock:
                model["position_m"] = [fields["x"], fields["y"], fields["z"]]
                model["velocity_mps"] = [fields["vx"], fields["vy"],
                                         fields["vz"]]
        elif frame.name == "RC_CHANNELS":
            with self._lock:
                model["rc_us"] = [fields[f"chan{i}_raw"] for i in range(1, 17)]
                model["rc_rssi"] = fields["rssi"]
                model["uptime_s"] = fields["time_boot_ms"] / 1000.0
        elif frame.name == "SERVO_OUTPUT_RAW":
            with self._lock:
                model["motors"] = [fields[f"servo{i}_raw"] for i in range(1, 5)]
        elif frame.name == "BLIMP_UWB_STATUS":
            with self._lock:
                model["uwb"] = {"x_m": fields["x_m"], "y_m": fields["y_m"],
                                "z_m": fields["z_m"], "age_ms": fields["age_ms"],
                                "quality": fields["quality"],
                                "valid": bool(fields["valid"])}
        elif frame.name == "PARAM_VALUE":
            with self._lock:
                self._params[fields["param_index"]] = {
                    "index": fields["param_index"],
                    "name": fields["param_id"],
                    "value": fields["param_value"],
                    "type": fields["param_type"],
                }
                self._params_expected = fields["param_count"]
                # Прогресс — сброс счётчика бездействия ремонта.
                self._params_refresh["attempts"] = 0
        elif frame.name == "COMMAND_ACK":
            result = MAV_RESULT.get(fields["result"], str(fields["result"]))
            severity = 6 if fields["result"] == 0 else 3  # INFO / ERROR
            self._log_fc(severity,
                         f"COMMAND_ACK {fields['command']}: {result}")
        elif frame.name == "STATUSTEXT":
            text = fields["text"]
            with self._lock:
                if not model["fw_banner"] and "blimp_fc" in text:
                    model["fw_banner"] = text
            self._log_fc(fields["severity"], text)


def _default_transport_factory(kind: str, port_path: str) -> FcTransport:
    if kind == "usb":
        return UsbTransport(port_path)
    return BlimpnetTransport(port_path)
