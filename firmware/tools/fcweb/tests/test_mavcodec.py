"""Тесты MAVLink-кодека fcweb (mavcodec): сборка/разбор/парсер.

Золотой стандарт — pymavlink (skip без него): каждый кадр нашего кодека
должен совпадать БАЙТ-В-БАЙТ с pack() диалекта (ловушка №7 handoff-uart-fc-esp:
неверный crc_extra/раскладка -> FC молча отбрасывает кадр).
"""


import mavcodec
import pytest

try:
    import io
    from pymavlink.dialects.v20 import common as common_dialect
except Exception:  # noqa: BLE001 - pymavlink опционален для прогона
    common_dialect = None

needs_pymavlink = pytest.mark.skipif(
    common_dialect is None, reason="pymavlink не установлен")


def _make_mav():
    mav = common_dialect.MAVLink(io.BytesIO(), srcSystem=255, srcComponent=1)
    mav.seq = 7
    return mav


# (имя, класс pymavlink, kwargs) — покрывает ВСЕ сообщения SPECS кроме
# BLIMP_UWB_STATUS (свой диалект — см. отдельный тест).
GOLDEN_CASES = [
    ("HEARTBEAT", "MAVLink_heartbeat_message", dict(
        type=6, autopilot=0, base_mode=129, custom_mode=0, system_status=4,
        mavlink_version=3)),
    ("SYS_STATUS", "MAVLink_sys_status_message", dict(
        onboard_control_sensors_present=7, onboard_control_sensors_enabled=7,
        onboard_control_sensors_health=5, load=123, voltage_battery=11100,
        current_battery=-1, battery_remaining=-1, drop_rate_comm=0,
        errors_comm=0, errors_count1=0, errors_count2=0, errors_count3=0,
        errors_count4=0)),
    ("PARAM_REQUEST_READ", "MAVLink_param_request_read_message", dict(
        target_system=1, target_component=0, param_index=-1,
        param_id=b"PID_ROLL_KP")),
    ("PARAM_REQUEST_LIST", "MAVLink_param_request_list_message", dict(
        target_system=1, target_component=0)),
    ("PARAM_VALUE", "MAVLink_param_value_message", dict(
        param_id=b"PID_ROLL_KP", param_value=1.5, param_type=9,
        param_count=23, param_index=0)),
    ("PARAM_SET", "MAVLink_param_set_message", dict(
        target_system=1, target_component=0, param_id=b"PID_ROLL_KD",
        param_value=0.75, param_type=9)),
    ("ATTITUDE", "MAVLink_attitude_message", dict(
        time_boot_ms=123, roll=0.1, pitch=-0.2, yaw=1.5, rollspeed=0.01,
        pitchspeed=0.02, yawspeed=0.03)),
    ("LOCAL_POSITION_NED", "MAVLink_local_position_ned_message", dict(
        time_boot_ms=123, x=1.0, y=2.0, z=3.0, vx=0.1, vy=0.2, vz=0.3)),
    ("SERVO_OUTPUT_RAW", "MAVLink_servo_output_raw_message", dict(
        time_usec=999, **{f"servo{i}_raw": 100 * i for i in range(1, 17)},
        port=0)),
    ("RC_CHANNELS", "MAVLink_rc_channels_message", dict(
        time_boot_ms=50, **{f"chan{i}_raw": 1000 + i for i in range(1, 19)},
        chancount=16, rssi=200)),
    ("RC_CHANNELS_OVERRIDE", "MAVLink_rc_channels_override_message", {
        "target_system": 1, "target_component": 1,
        **{f"chan{i}_raw": 0 for i in range(1, 19)},
        "chan6_raw": 1111, "chan7_raw": 1222, "chan8_raw": 1333,
        "chan9_raw": 1444,
    }),
    ("COMMAND_LONG", "MAVLink_command_long_message", dict(
        target_system=1, target_component=1, command=246, confirmation=0,
        param1=3.0, param2=0.0, param3=0.0, param4=0.0, param5=0.0,
        param6=0.0, param7=0.0)),
    ("COMMAND_ACK", "MAVLink_command_ack_message", dict(
        command=246, result=0, progress=0, result_param2=0, target_system=0,
        target_component=0)),
    ("STATUSTEXT", "MAVLink_statustext_message", dict(
        severity=6, text=b"blimp_fc: start", id=0, chunk_seq=0)),
]


@needs_pymavlink
@pytest.mark.parametrize("name,cls_name,kwargs", GOLDEN_CASES,
                         ids=[c[0] for c in GOLDEN_CASES])
def test_encode_matches_pymavlink(name, cls_name, kwargs):
    """Наш кадр == pack() pymavlink (crc_extra + раскладка + усечение нулей)."""
    mav = _make_mav()
    cls = getattr(common_dialect, cls_name)
    expected = cls(**kwargs).pack(mav)
    got = mavcodec.encode(name, kwargs, seq=7, sysid=255, compid=1)
    assert got == expected, (name, got.hex(), expected.hex())


@needs_pymavlink
def test_encode_all_specs_covered():
    """Все сообщения SPECS (кроме своего диалекта) сверены с pymavlink."""
    covered = {c[0] for c in GOLDEN_CASES} | {"BLIMP_UWB_STATUS"}
    assert covered == set(mavcodec.SPECS)


def test_x25_known():
    # CRC-16/MCRF4XX (init 0xFFFF) — проверочное значение "123456789" = 0x6F91
    assert mavcodec.x25_crc(b"123456789") == 0x6F91


def test_parse_roundtrip_types():
    fields = dict(time_boot_ms=50, chancount=16, rssi=200,
                  **{f"chan{i}_raw": 1000 + i for i in range(1, 19)})
    frame_bytes = mavcodec.encode("RC_CHANNELS", fields)
    frames = mavcodec.MavlinkParser().feed(frame_bytes)
    assert len(frames) == 1
    f = frames[0]
    assert f.name == "RC_CHANNELS"
    assert f.sysid == 255 and f.compid == 1
    assert f.fields["chan1_raw"] == 1001
    assert f.fields["chan16_raw"] == 1016
    assert f.fields["chancount"] == 16


def test_parse_strings_and_trimmed_tail():
    # Хвостовые нули усечены — при разборе поля дополняются нулями.
    frame_bytes = mavcodec.encode("PARAM_VALUE", {
        "param_id": "POS_KP", "param_value": 0.5, "param_type": 9,
        "param_count": 23, "param_index": 0})
    frames = mavcodec.MavlinkParser().feed(frame_bytes)
    assert frames[0].fields["param_id"] == "POS_KP"
    assert frames[0].fields["param_value"] == pytest.approx(0.5)
    # пустой хвост (param_index=0) корректно разобран
    assert frames[0].fields["param_index"] == 0


def test_blimp_uwb_status_roundtrip():
    fields = dict(time_usec=123456789, x_m=1.25, y_m=-2.5, z_m=0.5,
                  age_ms=30, quality=90, valid=1)
    frame_bytes = mavcodec.encode("BLIMP_UWB_STATUS", fields)
    frames = mavcodec.MavlinkParser().feed(frame_bytes)
    assert frames[0].name == "BLIMP_UWB_STATUS"
    assert frames[0].fields["x_m"] == pytest.approx(1.25)
    assert frames[0].fields["valid"] == 1


def test_parser_rejects_bad_crc():
    frame_bytes = bytearray(mavcodec.encode("HEARTBEAT", {
        "type": 6, "autopilot": 0, "base_mode": 0, "custom_mode": 0,
        "system_status": 0, "mavlink_version": 3}))
    frame_bytes[-1] ^= 0xFF  # портим CRC
    parser = mavcodec.MavlinkParser()
    assert parser.feed(bytes(frame_bytes)) == []
    assert parser.bad_crc == 1


def test_parser_resyncs_on_garbage():
    good = mavcodec.encode("COMMAND_ACK", {
        "command": 246, "result": 0, "progress": 0, "result_param2": 0,
        "target_system": 0, "target_component": 0})
    parser = mavcodec.MavlinkParser()
    garbage = "консоль шлюза: rx: type=0x10 len=55\r\n> ".encode()
    frames = parser.feed(garbage + good)
    assert len(frames) == 1
    assert frames[0].name == "COMMAND_ACK"
    assert parser.resyncs > 0


def test_parser_stream_split_arbitrary():
    """Поток рвётся в любом месте — кадры собираются."""
    data = (mavcodec.encode("ATTITUDE", dict(
                time_boot_ms=1, roll=0.1, pitch=0.2, yaw=0.3,
                rollspeed=0, pitchspeed=0, yawspeed=0)) +
            mavcodec.encode("STATUSTEXT", dict(
                severity=6, text="net: mav tx 1 rx 1", id=0, chunk_seq=0)))
    parser = mavcodec.MavlinkParser()
    got = []
    for i in range(len(data)):
        got += parser.feed(data[i:i + 1])
    assert [f.name for f in got] == ["ATTITUDE", "STATUSTEXT"]


def test_encode_unknown_message_raises():
    with pytest.raises(mavcodec.MavError):
        mavcodec.encode("NO_SUCH", {})


def test_build_frame_v2_layout():
    frame = mavcodec.build_frame_v2(0x42, b"\x01\x02", seq=5, sysid=1, compid=2)
    assert frame[0] == 0xFD
    assert frame[1] == 2  # длина payload
    assert frame[4] == 5  # seq
    assert frame[5] == 1 and frame[6] == 2
    assert frame[7:10] == bytes([0x42, 0, 0])
    assert frame[10:12] == b"\x01\x02"
    # CRC сходится с контрольным разбором
    frames = mavcodec.MavlinkParser().feed(frame)
    assert len(frames) == 1
