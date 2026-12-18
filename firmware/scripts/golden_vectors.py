#!/usr/bin/env python3
"""Golden-векторы диалекта: вычисляются pymavlink (Python-диалект) и
кросс-сверяются с C-стеком в tests/test_mavlink_dialect.cpp.

Запуск: ./scripts/golden_vectors.py   (нужен pymavlink)
"""

import importlib.util
import os
import shutil
import sys
import tempfile

from pymavlink.generator import mavgen

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DIALECT_XML = os.path.join(ROOT, "dialects", "blimp.xml")

# Поля вектора BLIMP_UWB_STATUS — ДОЛЖНЫ совпадать с tests/test_mavlink_dialect.cpp
VECTOR_UWB_STATUS = {
    "seq": 7,
    "sysid": 1,
    "compid": 197,  # MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY
    "time_usec": 1_000_000,
    "x_m": 1.5,
    "y_m": -2.25,
    "z_m": 0.75,
    "age_ms": 120,
    "quality": 88,
    "valid": 1,
}


def gen_python_dialect(workdir):
    import pymavlink

    defs_dir = os.path.join(os.path.dirname(pymavlink.__file__), "dialects", "v20")
    for name in os.listdir(defs_dir):
        if name.endswith(".xml"):
            shutil.copy(os.path.join(defs_dir, name), workdir)
    local_xml = os.path.join(workdir, "blimp.xml")
    shutil.copy(DIALECT_XML, local_xml)
    out = os.path.join(workdir, "blimp_dialect.py")  # для Python output — файл
    opts = mavgen.Opts(output=out, wire_protocol="2.0", language="Python", validate=False)
    mavgen.mavgen(opts, [local_xml])
    return out


def main():
    with tempfile.TemporaryDirectory() as td:
        mod_path = gen_python_dialect(td)
        spec = importlib.util.spec_from_file_location("blimp_dialect", mod_path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        v = VECTOR_UWB_STATUS
        mav = mod.MAVLink(None, srcSystem=v["sysid"], srcComponent=v["compid"])
        mav.seq = v["seq"]
        msg = mod.MAVLink_blimp_uwb_status_message(
            time_usec=v["time_usec"],
            x_m=v["x_m"],
            y_m=v["y_m"],
            z_m=v["z_m"],
            age_ms=v["age_ms"],
            quality=v["quality"],
            valid=v["valid"],
        )
        buf = msg.pack(mav)
        print("BLIMP_UWB_STATUS golden (hex):")
        print("".join(f"\\x{b:02x}" for b in buf))
        print("bytes:", len(buf))


if __name__ == "__main__":
    main()
