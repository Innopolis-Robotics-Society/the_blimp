#!/usr/bin/env python3
"""Генерация MAVLink-стека из dialects/blimp.xml (диалект v0).

Генерация — dev-time операция (нужен pymavlink); наружу коммитится только
сгенерированный C-стек в src/core/mavlink/generated/ (сборка прошивки без Python).

Запуск: ./scripts/generate_mavlink.py
См. firmware/docs/protocol.md.
"""

import os
import shutil
import sys
import tempfile

from pymavlink.generator import mavgen

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DIALECT_XML = os.path.join(ROOT, "dialects", "blimp.xml")
OUT_C = os.path.join(ROOT, "src", "core", "mavlink", "generated")


def find_definitions_dir():
    import pymavlink

    path = os.path.join(os.path.dirname(pymavlink.__file__), "dialects", "v20")
    if not os.path.isfile(os.path.join(path, "common.xml")):
        sys.exit(f"Определения MAVLink не найдены: {path} (нужен pymavlink)")
    return path


def run_mavgen(language, outdir, workdir):
    # include резолвится относительно файла диалекта — кладём определения рядом.
    for name in os.listdir(find_definitions_dir()):
        if name.endswith(".xml"):
            shutil.copy(os.path.join(find_definitions_dir(), name), workdir)
    local_xml = os.path.join(workdir, "blimp.xml")
    shutil.copy(DIALECT_XML, local_xml)
    opts = mavgen.Opts(output=outdir, wire_protocol="2.0", language=language, validate=False)
    mavgen.mavgen(opts, [local_xml])


def main():
    os.makedirs(OUT_C, exist_ok=True)
    with tempfile.TemporaryDirectory() as td:
        run_mavgen("C", OUT_C, td)
    print(f"OK: C-стек MAVLink сгенерирован в {OUT_C}")


if __name__ == "__main__":
    main()
