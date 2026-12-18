"""CLI blimpnet: отладочная утилита базы/флота.

Примеры (из корня репозитория):
    python3 -m tools.blimpnet listen --bind 0.0.0.0:14550
    python3 -m tools.blimpnet send --to 127.0.0.1:14550 --node 1 \\
        --dst 2 --type 0x11 --hex deadbeef --need-ack
"""

import argparse
import sys
import time

from .codec import NODE_BROADCAST, MsgType, StreamParser, decode_frame, encode_frame
from .router import NetConfig, Router
from .transports import UdpTransport


def _parse_addr(text: str) -> tuple[str, int]:
    host, _, port = text.rpartition(":")
    return (host or "0.0.0.0", int(port))


def _type_by_name(text: str) -> int:
    try:
        return int(text, 0)
    except ValueError:
        return MsgType[text.upper()]


def cmd_listen(args: argparse.Namespace) -> int:
    transport = UdpTransport(peer=("0.0.0.0", 0))
    transport.bind(_parse_addr(args.bind))
    router = Router(NetConfig(node_id=args.node), transport)
    print(f"blimpnet listen on {args.bind} (node {args.node})")
    try:
        while True:
            for raw in transport.poll():
                frame = decode_frame(raw)
                if frame is None:
                    print(f"  rx {len(raw)} Б: мусор/ошибка CRC")
                    continue
                print(f"  {frame.src:#06x} -> {frame.dst:#06x} seq={frame.seq} "
                      f"type={frame.type:#04x} ttl={frame.ttl} len={frame.len}")
                for msg in router.on_frame(raw):
                    print(f"    доставлено: {msg.data.hex()}")
            router.tick()
            time.sleep(0.05)
    except KeyboardInterrupt:
        return 0


def cmd_send(args: argparse.Namespace) -> int:
    transport = UdpTransport(peer=_parse_addr(args.to))
    router = Router(NetConfig(node_id=args.node), transport)
    payload = bytes.fromhex(args.hex) if args.hex else b""
    seq = router.send(args.dst, _type_by_name(args.type), payload,
                      need_ack=args.need_ack)
    if seq == 0xFFFF:
        print("отправка не удалась", file=sys.stderr)
        return 1
    print(f"отправлено: seq={seq} type={args.type} dst={args.dst:#06x} "
          f"len={len(payload)}")
    if args.need_ack:
        for _ in range(args.ack_wait):
            router.tick()
            time.sleep(0.1)
        if router.pending_count() == 0:
            print("ACK получен")
        else:
            print("ACK не получен (повторы исчерпаны)", file=sys.stderr)
            return 1
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="blimpnet")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_listen = sub.add_parser("listen", help="слушать UDP-порт, печатать кадры")
    p_listen.add_argument("--bind", default="0.0.0.0:14550")
    p_listen.add_argument("--node", type=int, default=0x0000,
                          help="node id слушателя (0 — база)")
    p_listen.set_defaults(func=cmd_listen)

    p_send = sub.add_parser("send", help="отправить сообщение по UDP")
    p_send.add_argument("--to", required=True, help="host:port")
    p_send.add_argument("--node", type=int, default=0x0000)
    p_send.add_argument("--dst", type=lambda s: int(s, 0), default=NODE_BROADCAST)
    p_send.add_argument("--type", default="0x11", help="имя или число, напр. LOG/0x20")
    p_send.add_argument("--hex", default="", help="payload в hex")
    p_send.add_argument("--need-ack", action="store_true")
    p_send.add_argument("--ack-wait", type=int, default=20, help="тик-ожидание ACK, x0.1c")
    p_send.set_defaults(func=cmd_send)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
