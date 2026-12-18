"""blimpnet: аутентификация RPC-команд (v1) — зеркало net_auth.hpp.

Модель: общий предустановленный ключ (PSK, 32 Б) + монотонный счётчик на
отправителя (защита от переигрывания). Payload RPC_REQUEST (0x06) в кадре v1:
    [0]     req_id u8
    [1..5]  counter u32 LE
    [5..13] tag 8 Б (HMAC-SHA256(key, req_id || counter || cmd)[:8])
    [13..]  cmd
Тег — stdlib hashlib/hmac (эталонная реализация для кросс-сверки с C++
net_crypto.hpp). Спецификация: docs/p2p-network.md («аутентификация RPC»).
"""

from __future__ import annotations

import hashlib
import hmac
from dataclasses import dataclass
from enum import IntEnum

# 1:1 с src/core/net/net_auth.hpp.
RPC_AUTH_KEY_LEN = 32
RPC_AUTH_TAG_LEN = 8
RPC_REQ_V1_HEADER_LEN = 1 + 4 + RPC_AUTH_TAG_LEN  # 13


class RpcAuthStatus(IntEnum):
    """Статус проверки аутентификации RPC-запроса."""

    OK = 0
    BAD_FORMAT = 1
    BAD_TAG = 2
    REPLAY = 3


@dataclass
class RpcRequestV1:
    """Разобранный аутентифицированный запрос."""

    req_id: int = 0
    counter: int = 0
    cmd: bytes = b""


def rpc_auth_tag(key: bytes, req_id: int, counter: int, cmd: bytes) -> bytes:
    """Тег запроса: HMAC-SHA256(key, req_id || counter LE || cmd)[:8]."""
    msg = bytes([req_id & 0xFF]) + (counter & 0xFFFFFFFF).to_bytes(4, "little") \
        + bytes(cmd)
    return hmac.new(bytes(key), msg, hashlib.sha256).digest()[:RPC_AUTH_TAG_LEN]


def make_rpc_request_v1(key: bytes, req_id: int, counter: int,
                        cmd: bytes) -> bytes:
    """Готовит payload v1 RPC_REQUEST (с тегом). ValueError — мусор."""
    cmd = bytes(cmd)
    if len(key) != RPC_AUTH_KEY_LEN:
        raise ValueError(f"key {len(key)} != {RPC_AUTH_KEY_LEN}")
    if not cmd or len(cmd) > 240 - RPC_REQ_V1_HEADER_LEN:
        raise ValueError("empty or too long cmd")
    tag = rpc_auth_tag(key, req_id, counter, cmd)
    return bytes([req_id & 0xFF]) + (counter & 0xFFFFFFFF).to_bytes(4, "little") \
        + tag + cmd


def verify_rpc_request_v1(key: bytes, data: bytes) -> tuple[RpcAuthStatus, RpcRequestV1 | None]:
    """Проверка payload v1: формат + тег (без anti-replay — см. RpcAuthGate).

    Тег сравнивается constant-time (hmac.compare_digest; зеркало
    auth_tag_equal в net_auth.hpp).
    """
    if data is None or len(data) <= RPC_REQ_V1_HEADER_LEN or len(data) > 240:
        return RpcAuthStatus.BAD_FORMAT, None
    req_id = data[0]
    counter = int.from_bytes(data[1:5], "little")
    cmd = data[RPC_REQ_V1_HEADER_LEN:]
    expected = rpc_auth_tag(key, req_id, counter, cmd)
    if not hmac.compare_digest(expected, data[5:5 + RPC_AUTH_TAG_LEN]):
        return RpcAuthStatus.BAD_TAG, None
    return RpcAuthStatus.OK, RpcRequestV1(req_id=req_id, counter=counter, cmd=cmd)


class RpcReplayWindow:
    """Anti-replay: последний принятый counter на каждого отправителя."""

    def __init__(self) -> None:
        self._peers: dict[int, int] = {}

    def accept(self, src: int, counter: int) -> bool:
        """True — counter свежий (принят и записан); False — переигрывание."""
        last = self._peers.get(src)
        if last is None:
            self._peers[src] = counter
            return True
        if counter <= last:
            return False
        self._peers[src] = counter
        return True

    def reset(self) -> None:
        self._peers.clear()


class RpcAuthGate:
    """Полная проверка RPC-запроса v1: формат + тег + anti-replay."""

    def __init__(self, key: bytes) -> None:
        if len(key) != RPC_AUTH_KEY_LEN:
            raise ValueError(f"key {len(key)} != {RPC_AUTH_KEY_LEN}")
        self._key = bytes(key)
        self.window = RpcReplayWindow()

    def check(self, src: int, data: bytes) -> tuple[RpcAuthStatus, RpcRequestV1 | None]:
        """OK — выполнить команду (второй элемент — разбор запроса)."""
        status, req = verify_rpc_request_v1(self._key, data)
        if status != RpcAuthStatus.OK:
            return status, None
        if not self.window.accept(src, req.counter):
            return RpcAuthStatus.REPLAY, None
        return RpcAuthStatus.OK, req
