"""fleet cmd raw — сырой вывод в узел для отладки (hex или текст)."""

from __future__ import annotations


class CmdError(Exception):
    """Ошибка формата данных."""


def parse_data(raw: str, as_hex: bool = False) -> bytes:
    """Строка -> байты: hex (только hex-символы/пробелы) либо текст UTF-8.

    По умолчанию строка с одними hex-символами трактуется как hex;
    --hex форсирует hex, иначе при сомнении — текст.
    """
    cleaned = raw.strip()
    if as_hex:
        try:
            return bytes.fromhex(cleaned)
        except ValueError as e:
            raise CmdError(f"не разобрать hex: {e}") from e
    return cleaned.encode()


def hexdump(data: bytes, width: int = 16) -> str:
    """Классический hexdump + ascii-колонка."""
    lines = []
    for off in range(0, len(data), width):
        chunk = data[off:off + width]
        hex_part = " ".join(f"{b:02x}" for b in chunk)
        ascii_part = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
        lines.append(f"  {off:04x}  {hex_part:<{width * 3}}  |{ascii_part}|")
    return "\n".join(lines)


def run_raw(ser, data: bytes, wait_s: float = 2.0) -> bytes:
    """Записать данные и собрать ответ до истечения тишины/таймаута."""
    import time
    ser.write(data)
    received = b""
    end = time.monotonic() + wait_s
    while time.monotonic() < end:
        chunk = ser.read(256)
        if chunk:
            received += chunk
            end = time.monotonic() + 0.3  # продлеваем, пока данные идут
    return received
