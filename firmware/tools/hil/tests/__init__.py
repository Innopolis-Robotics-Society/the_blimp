"""Тесты hil: bootstrap sys.path для импорта tools.hil (как blimpnet/tests).

Пакет tests импортируется pytest'ом первым; корень репозитория (firmware/)
нужен для пакетных импортов tools.hil.*.
"""

import sys
from pathlib import Path

# Корень репозитория (firmware/): tests -> hil -> tools -> root.
_ROOT = Path(__file__).resolve().parents[3]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

HIL_DIR = Path(__file__).resolve().parents[1]
FIXTURES = Path(__file__).resolve().parent / "fixtures"
EXAMPLES = HIL_DIR / "examples"
