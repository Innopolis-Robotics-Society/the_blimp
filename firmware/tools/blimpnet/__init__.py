"""blimpnet — лёгкий P2P-протокол бортовой сети (Python-зеркало C++ ядра).

Байт-в-байт совместим с src/core/net/ (FC, ESP): те же кадры (v0 и v1), те же
golden-векторы (tools/blimpnet/tests/test_golden.py ==
tests/test_net_golden.cpp). Спецификация: docs/p2p-network.md (v0 и v1).
"""

from .codec import (
    CLASS_MASK,
    CRC_LEN,
    FLAG_CLASS_SHIFT,
    FLAG_FRAGMENT,
    FLAG_NEED_ACK,
    HEADER_LEN,
    HEADER_LEN_V1,
    MAX_FRAME_LEN,
    MAX_FRAME_LEN_V0,
    MAX_PAYLOAD,
    NODE_BASE,
    NODE_BROADCAST,
    PROTO_VERSION_0,
    PROTO_VERSION_1,
    PROTO_VERSION_AUTO,
    SEQ_INVALID,
    SYNC,
    Frame,
    MsgType,
    ParserStats,
    StreamParser,
    TrafficClass,
    class_of_type,
    crc16_ccitt_false,
    decode_frame,
    encode_frame,
)
from .frag import (
    FRAG_CHUNK_SIZE,
    FRAG_HEADER_LEN,
    MAX_FRAGMENTS,
    MAX_MESSAGE_LEN,
    FragHeader,
    Message,
    Reassembler,
    frag_count,
    make_frag_payload,
    parse_frag_payload,
)
from .router import (
    MAX_ADVERTISED_ROUTES,
    MAX_NEIGHBORS,
    MAX_PENDING,
    Neighbor,
    NetConfig,
    NetStats,
    Router,
)
from .route import MAX_COST, MAX_ROUTES, RouteTable
from .qos import CAPACITY, TxQueue, class_of_frame
from .timesync import (
    MAX_DELAY_MS,
    STALE_MS,
    STEP_THRESHOLD_MS,
    TimeSyncClient,
    make_time_sync_request,
    make_time_sync_response,
    parse_time_sync_request,
    parse_time_sync_response,
)
from .auth import (
    RPC_AUTH_KEY_LEN,
    RPC_AUTH_TAG_LEN,
    RPC_REQ_V1_HEADER_LEN,
    RpcAuthGate,
    RpcAuthStatus,
    RpcReplayWindow,
    RpcRequestV1,
    make_rpc_request_v1,
    rpc_auth_tag,
    verify_rpc_request_v1,
)
from .memnet import Fanout, Medium, Port

__version__ = "0.2.0"

__all__ = [
    "CLASS_MASK", "CRC_LEN", "FLAG_CLASS_SHIFT", "FLAG_FRAGMENT",
    "FLAG_NEED_ACK", "FRAG_CHUNK_SIZE", "FRAG_HEADER_LEN", "HEADER_LEN",
    "HEADER_LEN_V1", "MAX_ADVERTISED_ROUTES", "MAX_COST", "MAX_DELAY_MS",
    "MAX_FRAME_LEN", "MAX_FRAME_LEN_V0", "MAX_FRAGMENTS", "MAX_MESSAGE_LEN",
    "MAX_NEIGHBORS", "MAX_PAYLOAD", "MAX_PENDING", "MAX_ROUTES",
    "NODE_BASE", "NODE_BROADCAST", "PROTO_VERSION_0", "PROTO_VERSION_1",
    "PROTO_VERSION_AUTO", "RPC_AUTH_KEY_LEN", "RPC_AUTH_TAG_LEN",
    "RPC_REQ_V1_HEADER_LEN", "SEQ_INVALID", "STALE_MS", "STEP_THRESHOLD_MS",
    "SYNC", "CAPACITY",
    "FragHeader", "Frame", "Message", "MsgType", "Neighbor", "NetConfig",
    "NetStats", "ParserStats", "Reassembler", "RouteTable", "Router",
    "RpcAuthGate", "RpcAuthStatus", "RpcReplayWindow", "RpcRequestV1",
    "StreamParser", "TimeSyncClient", "TrafficClass", "TxQueue",
    "class_of_frame", "class_of_type", "crc16_ccitt_false", "decode_frame",
    "encode_frame", "frag_count", "make_frag_payload", "make_rpc_request_v1",
    "make_time_sync_request", "make_time_sync_response", "parse_frag_payload",
    "parse_time_sync_request", "parse_time_sync_response", "rpc_auth_tag",
    "verify_rpc_request_v1", "Fanout", "Medium", "Port",
]
