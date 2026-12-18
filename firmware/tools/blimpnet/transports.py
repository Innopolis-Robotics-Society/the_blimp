"""blimpnet: транспортные адаптеры для базы/флота (заготовки).

Один и тот же кадр blimpnet едет по любому транспорту:
    - UDP: датаграмма = кадр (земля <-> ESP-мост);
    - Serial: поток байт (UART-мост), кадры собираются StreamParser'ом.

Адаптеры не содержат логики протокола — только перенос байтов. Реальные
сокеты/порты внедряются через параметры (serial_impl/udp_impl) или
наследование, чтобы оставаться тестируемыми без железа.
"""

from __future__ import annotations

import socket as _socket

from .codec import Frame, StreamParser


class Transport:
    """Интерфейс транспорта (зеркало blimp::net::Transport).

    send_frame(frame) -> bool: отправить готовый кадр; False — занят/ошибка.
    """

    def send_frame(self, frame: bytes) -> bool:  # pragma: no cover - интерфейс
        raise NotImplementedError


class UdpTransport(Transport):
    """UDP-транспорт: датаграмма = один кадр blimpnet.

    >>> t = UdpTransport(("192.168.4.2", 14550))
    >>> t.send_frame(encoded)
    >>> for frame in t.poll(): ...
    """

    def __init__(self, peer: tuple[str, int], sock=None) -> None:
        self.peer = peer
        self._sock = sock if sock is not None else _socket.socket(
            _socket.AF_INET, _socket.SOCK_DGRAM)
        self._owns_socket = sock is None

    def send_frame(self, frame: bytes) -> bool:
        try:
            self._sock.sendto(frame, self.peer)
            return True
        except OSError:
            return False

    def bind(self, local: tuple[str, int]) -> None:
        """Привязка приёмного адреса (для poll())."""
        self._sock.bind(local)

    def poll(self, max_frames: int = 32) -> list[bytes]:
        """Неблокирующий приём датаграмм (кадров)."""
        frames: list[bytes] = []
        self._sock.setblocking(False)
        for _ in range(max_frames):
            try:
                data, _addr = self._sock.recvfrom(2048)
            except (BlockingIOError, OSError):
                break
            frames.append(data)
        return frames

    def close(self) -> None:
        if self._owns_socket:
            self._sock.close()


class SerialTransport(Transport):
    """UART-транспорт: поток байт, кадры собираются StreamParser'ом.

    serial_impl — объект с read()/write() (pyserial-совместимый); без него
    адаптер работает только на приём из feed() (тесты/заготовка).
    """

    def __init__(self, serial_impl=None) -> None:
        self._serial = serial_impl
        self._parser = StreamParser()

    def send_frame(self, frame: bytes) -> bool:
        if self._serial is None:
            return False
        try:
            self._serial.write(frame)
            return True
        except OSError:
            return False

    def feed(self, data: bytes) -> list[Frame]:
        """Кусок входящего потока -> готовые кадры (resync сам собой)."""
        return self._parser.feed(data)

    def poll(self, max_bytes: int = 4096) -> list[Frame]:
        """Читает порт и возвращает готовые кадры (неблокирующе, если
        serial_impl поддерживает timeout=0)."""
        if self._serial is None:
            return []
        try:
            data = self._serial.read(max_bytes)
        except OSError:
            return []
        return self.feed(data or b"")

    def close(self) -> None:
        if self._serial is not None:
            self._serial.close()
