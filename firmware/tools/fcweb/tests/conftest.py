"""conftest: sys.path для модулей fcweb при любом порядке каталогов в прогоне.

Почему не `import _ctx` (как в tools/fleet/tests): при ОБЩЕМ прогоне нескольких
каталогов тестов плоское имя `_ctx` кэшируется в sys.modules первым же
каталогом и чужой `import _ctx` подхватывает не свой модуль (проверено:
blimpnet+fleet+fcweb падали сборкой). conftest.py уникален по пути — каждый
каталог получает свой.
"""

import sys
from pathlib import Path

FCWEB_DIR = Path(__file__).resolve().parents[1]

if str(FCWEB_DIR) not in sys.path:
    sys.path.insert(0, str(FCWEB_DIR))
