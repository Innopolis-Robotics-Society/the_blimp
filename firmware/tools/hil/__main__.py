#!/usr/bin/env python3
"""Точка входа: python3 tools/hil <подкоманда> [...] (или python3 -m tools.hil)."""

import sys
from pathlib import Path

# Корень репозитория (firmware/) — для пакетных импортов tools.hil.*
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from tools.hil.cli import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
