"""Подготовка sys.path для юнит-тестов: импорт модулей tools/fleet.

Импортируется первым в каждом test-файле:  import _ctx  # noqa: F401
"""

import sys
from pathlib import Path

FLEET_DIR = Path(__file__).resolve().parents[1]
FIXTURES = Path(__file__).resolve().parent / "fixtures"

if str(FLEET_DIR) not in sys.path:
    sys.path.insert(0, str(FLEET_DIR))
