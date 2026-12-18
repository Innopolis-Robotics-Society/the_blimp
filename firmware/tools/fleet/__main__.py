#!/usr/bin/env python3
"""Точка входа: python3 tools/fleet <подкоманда> [...]."""

import sys
from pathlib import Path

# плоские импорты модулей пакета (работает при запуске и файлом, и каталогом)
sys.path.insert(0, str(Path(__file__).resolve().parent))

import cli  # noqa: E402

if __name__ == "__main__":
    sys.exit(cli.main())
