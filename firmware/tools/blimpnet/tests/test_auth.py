"""Тесты аутентификации RPC blimpnet v1: тег HMAC-SHA256, anti-replay.
Сценарии 1:1 с tests/test_net_auth.cpp; кросс-сверка C++/Python — одни и те же
векторы RFC 4231.
"""

import hashlib
import hmac
import unittest

from tools.blimpnet.auth import (
    RPC_AUTH_KEY_LEN,
    RPC_AUTH_TAG_LEN,
    RPC_REQ_V1_HEADER_LEN,
    RpcAuthGate,
    RpcAuthStatus,
    make_rpc_request_v1,
    rpc_auth_tag,
    verify_rpc_request_v1,
)


def fill_key() -> bytes:
    return bytes(range(RPC_AUTH_KEY_LEN))


class TestHmacVectors(unittest.TestCase):
    def test_rfc4231_case1(self):
        key = bytes([0x0B] * 20)
        tag = hmac.new(key, b"Hi There", hashlib.sha256).digest()
        self.assertEqual(
            tag.hex()[:16], "b0344c61d8db3853")  # эталонный тег HMAC-SHA256

    def test_rfc4231_case2(self):
        tag = hmac.new(b"Jefe", b"what do ya want for nothing?",
                       hashlib.sha256).digest()
        self.assertEqual(
            tag.hex()[:16], "5bdcc146bf60754e")  # эталонный тег HMAC-SHA256

    def test_tag_length(self):
        self.assertEqual(len(rpc_auth_tag(fill_key(), 1, 2, b"arm")),
                         RPC_AUTH_TAG_LEN)


class TestRpcAuth(unittest.TestCase):
    def test_roundtrip(self):
        key = fill_key()
        payload = make_rpc_request_v1(key, 7, 1, b"reboot")
        self.assertEqual(len(payload), RPC_REQ_V1_HEADER_LEN + 6)
        self.assertEqual(payload[0], 7)

        status, req = verify_rpc_request_v1(key, payload)
        self.assertEqual(status, RpcAuthStatus.OK)
        self.assertEqual(req.req_id, 7)
        self.assertEqual(req.counter, 1)
        self.assertEqual(req.cmd, b"reboot")

    def test_make_rejects_bad_args(self):
        key = fill_key()
        with self.assertRaises(ValueError):
            make_rpc_request_v1(key[:8], 1, 1, b"arm")
        with self.assertRaises(ValueError):
            make_rpc_request_v1(key, 1, 1, b"")

    def test_rejects_tampered(self):
        key = fill_key()
        payload = make_rpc_request_v1(key, 3, 10, b"save config")

        # Подмена команды — тег не сходится.
        bad = bytearray(payload)
        bad[RPC_REQ_V1_HEADER_LEN] = ord("r")
        self.assertEqual(verify_rpc_request_v1(key, bytes(bad))[0],
                         RpcAuthStatus.BAD_TAG)

        # Порча тега.
        bad = bytearray(payload)
        bad[5] ^= 0x01
        self.assertEqual(verify_rpc_request_v1(key, bytes(bad))[0],
                         RpcAuthStatus.BAD_TAG)

        # Порча счётчика.
        bad = bytearray(payload)
        bad[1] ^= 0x01
        self.assertEqual(verify_rpc_request_v1(key, bytes(bad))[0],
                         RpcAuthStatus.BAD_TAG)

        # Чужой ключ.
        other = bytes((b ^ 0xFF) for b in key)
        self.assertEqual(verify_rpc_request_v1(other, payload)[0],
                         RpcAuthStatus.BAD_TAG)

        # Обрезанный/пустой payload.
        self.assertEqual(verify_rpc_request_v1(key, payload[:RPC_REQ_V1_HEADER_LEN])[0],
                         RpcAuthStatus.BAD_FORMAT)
        self.assertEqual(verify_rpc_request_v1(key, b"")[0],
                         RpcAuthStatus.BAD_FORMAT)

    def test_rejects_replay(self):
        key = fill_key()
        gate = RpcAuthGate(key)

        payload = make_rpc_request_v1(key, 1, 5, b"arm")
        status, req = gate.check(2, payload)
        self.assertEqual(status, RpcAuthStatus.OK)
        self.assertEqual(req.counter, 5)

        # Переигрывание и старый счётчик — отклонены.
        self.assertEqual(gate.check(2, payload)[0], RpcAuthStatus.REPLAY)
        old = make_rpc_request_v1(key, 2, 4, b"arm")
        self.assertEqual(gate.check(2, old)[0], RpcAuthStatus.REPLAY)

        # Свежий счётчик — принят.
        fresh = make_rpc_request_v1(key, 3, 6, b"arm")
        self.assertEqual(gate.check(2, fresh)[0], RpcAuthStatus.OK)

        # Счётчик на каждого отправителя свой.
        other_src = make_rpc_request_v1(key, 1, 2, b"info")
        self.assertEqual(gate.check(9, other_src)[0], RpcAuthStatus.OK)


if __name__ == "__main__":
    unittest.main()
