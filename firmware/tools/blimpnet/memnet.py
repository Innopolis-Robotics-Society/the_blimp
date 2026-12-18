"""blimpnet: in-memory сеть для тестов/симуляции — зеркало net_mem.hpp.

Medium — общий «эфир» с очередью кадров (2 порта = point-to-point UART,
больше = broadcast-среда как ESP-NOW). pump() раздаёт накопленное всем
портам, кроме отправителя; кадры, порождённые при доставке (форвардинг/ACK),
обрабатываются следующим pump(). drop_next(n) моделирует потери.
"""

from __future__ import annotations

from .codec import MAX_FRAME_LEN


class Port:
    """Порт узла: один физический интерфейс (UART / ESP-NOW / UDP)."""

    def __init__(self, medium: "Medium") -> None:
        self.medium = medium
        self.router = None
        medium.attach(self)

    def bind(self, router) -> None:
        """Входящие кадры эфира -> router.on_frame()."""
        self.router = router

    def send_frame(self, frame: bytes) -> bool:
        """Интерфейс транспорта для Router: кадр из ядра -> эфир."""
        return self.medium.enqueue(self, frame)


class Fanout:
    """Несколько интерфейсов у одного узла: кадр уходит во все эфиры
    (flood «всем соседям»). Подставляется в Router как транспорт."""

    def __init__(self, *ports: Port) -> None:
        self.ports = list(ports)

    def add(self, port: Port) -> None:
        self.ports.append(port)

    def send_frame(self, frame: bytes) -> bool:
        ok = False
        for port in self.ports:
            ok = port.send_frame(frame) or ok
        return ok


class Medium:
    """Общий эфир с очередью и пошаговой доставкой."""

    def __init__(self) -> None:
        self.ports: list[Port] = []
        self._queue: list[tuple[Port, bytes]] = []
        self._drop_next = 0

    def attach(self, port: Port) -> None:
        self.ports.append(port)

    def enqueue(self, src: Port, frame: bytes) -> bool:
        """Кладёт кадр в очередь. True — «отправлен» (drop_next всё равно
        считается успехом — модель потерь на приёме)."""
        if not frame or len(frame) > MAX_FRAME_LEN:
            return False
        if self._drop_next > 0:
            self._drop_next -= 1
            return True
        self._queue.append((src, bytes(frame)))
        return True

    def pump(self) -> int:
        """Раздаёт накопленное; возвращает число доставленных копий."""
        batch, self._queue = self._queue, []
        delivered = 0
        for src, frame in batch:
            for port in self.ports:
                if port is not src and port.router is not None:
                    port.router.on_frame(frame)
                    delivered += 1
        return delivered

    def queued(self) -> int:
        return len(self._queue)

    def drop_next(self, n: int) -> None:
        """Модель потерь: бросить ближайшие n принятых кадров."""
        self._drop_next = n
