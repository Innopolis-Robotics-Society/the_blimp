"""Тесты blimpnet: bootstrap sys.path для импорта tools.blimpnet.

Пакет tests импортируется unittest-discover'ом первым (см. README).
"""

import sys
from pathlib import Path

# Корень репозитория (firmware/): tests -> blimpnet -> tools -> root.
_ROOT = Path(__file__).resolve().parents[3]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))
