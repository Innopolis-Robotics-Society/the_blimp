# tools/blimpnet — Python-зеркало P2P-протокола blimpnet

Байт-в-байт совместимо с C++ ядром `src/core/net/` (FC и ESP используют тот же
кадр — v0 и v1). Спецификация: `docs/p2p-network.md` (v0 и v1).

## Структура

| Модуль | Что делает |
|---|---|
| `codec.py` | кадр (v0/v1), CRC-16/CCITT-FALSE, encode/decode, потоковый парсер (resync) |
| `frag.py` | фрагментация/сборка сообщений > 240 байт |
| `router.py` | flood+дедуп, ACK/повторы (3×500 мс), HELLO-соседи; v1 — next-hop по таблице маршрутов |
| `route.py` | таблица маршрутов v1 (next-hop, кандидаты, потеря соседа) |
| `qos.py` | классы трафика v1 и TX-очередь с приоритетами (дропы Bulk первым) |
| `timesync.py` | time sync v1: мастер/слейв, offset, outlier'ы, stale/step |
| `auth.py` | аутентификация RPC v1: HMAC-SHA256-тег, anti-replay счётчики |
| `memnet.py` | in-memory «эфир» для тестов/симуляции (Medium/Port/Fanout) |
| `transports.py` | транспортные адаптеры: UDP (датаграмма = кадр), Serial (поток) |
| `golden_vectors.py` | генератор golden-байтов для кросс-сверки с C++ |
| `__main__.py` | CLI: `listen` / `send` поверх UDP |

## Использование

```python
from tools.blimpnet import NetConfig, Router, encode_frame, Frame

router = Router(NetConfig(node_id=1), my_transport)  # my_transport.send_frame(bytes)->bool
seq = router.send(dst=2, msg_type=0x11, payload=b"\x01", need_ack=True)

for msg in router.on_bytes(uart_chunk):   # UART-поток
    print(msg.src, msg.data)
for msg in router.on_frame(espnow_packet):  # ESP-NOW/UDP: пакет = кадр
    print(msg.src, msg.data)

router.tick()   # повторы/таймауты (или tick(now_ms) со своим временем)
```

CLI (из корня репозитория):

```bash
python3 -m tools.blimpnet listen --bind 0.0.0.0:14550
python3 -m tools.blimpnet send --to 127.0.0.1:14550 --node 1 --dst 2 --type 0x11 --hex deadbeef --need-ack
```

## Тесты

```bash
python3 -m unittest discover -s tools/blimpnet
```

Golden-векторы (`tests/test_golden.py`) обязаны совпадать с
`tests/test_net_golden.cpp`: если зеркало и ядро разойдутся — упадёт один из
двух стеков. Регенерация векторов: `python3 tools/blimpnet/golden_vectors.py`.
