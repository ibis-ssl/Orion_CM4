# このファイルはMain共通フィードバックのUDP受信とデコード補助を担当する。
# 同期値からUDP転送元の機体種別を判別し、ペイロードは単一のデコーダで読む。
from __future__ import annotations

import math
import socket
import struct
import time
from collections.abc import Iterator
from dataclasses import asdict

from host.lib.feedback.packet import (
    PACKET_SIZE,
    SYNC0,
    SYNC1,
    UDP_4WS_SYNC1,
    RobotFeedbackPacket,
    decode_robot_feedback_packet,
)

DEFAULT_INTERFACE_IP = "0.0.0.0"
RECEIVE_BUFFER_SIZE = 4096
CM4_IP_OFFSET = 100
CONNECT_PROBE_PORT = 8000
MACHINE_TYPES = ("auto", "orion", "4ws")
FeedbackPacket = RobotFeedbackPacket


def multicast_endpoint(machine_no: int) -> tuple[str, int]:
    """駆動状態など、feedback 以外の multicast 用。feedback は購読 unicast に移った。"""
    cm4_ip_last_octet = CM4_IP_OFFSET + machine_no
    return f"224.5.20.{cm4_ip_last_octet}", 50000 + cm4_ip_last_octet


# feedback の購読 (specs/common/feedback_subscription.md)
SUBSCRIBE_PORT = 12360
SUBSCRIBE_SYNC = bytes((0xAB, 0x5B))
SUBSCRIBE_VERSION = 1
SUBSCRIBE_TTL_S = 5
SUBSCRIBE_RENEW_S = 1.0


def build_subscribe_packet(ttl_s: int = SUBSCRIBE_TTL_S) -> bytes:
    """購読パケット(6B)。ttl_s=0 は購読解除。"""
    if not 0 <= ttl_s <= 60:
        raise ValueError("ttl_s must be 0..60")
    body = bytes((SUBSCRIBE_VERSION, ttl_s, 0))
    return SUBSCRIBE_SYNC + bytes((calc_feedback_crc8_bytes(body),)) + body


def calc_feedback_crc8_bytes(data: bytes) -> int:
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def subscribe_endpoint(machine_no: int) -> tuple[str, int]:
    return f"192.168.20.{CM4_IP_OFFSET + machine_no}", SUBSCRIBE_PORT


def open_feedback_socket(interface_ip: str) -> socket.socket:
    """購読 unicast の受信ソケット。送信元ポートが返送先になるので同じソケットで購読も送る。"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    try:
        sock.bind((interface_ip, 0))
    except OSError:
        sock.close()
        raise
    return sock


def send_subscribe(sock: socket.socket, machine_no: int, ttl_s: int = SUBSCRIBE_TTL_S) -> None:
    try:
        sock.sendto(build_subscribe_packet(ttl_s), subscribe_endpoint(machine_no))
    except OSError:
        pass  # 経路が無い間は次の更新で再試行する


def resolve_feedback_interface_ip(machine_no: int, explicit_ip: str | None = None) -> str:
    """機体への経路に使うローカル IPv4 アドレスを multicast 参加用に選ぶ。"""
    if explicit_ip and explicit_ip.strip() and explicit_ip.strip().lower() != "auto":
        return explicit_ip.strip()

    target_ip = f"192.168.20.{CM4_IP_OFFSET + machine_no}"
    sock = None
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # UDP connect はパケットを送らず、Windows/Linux の経路表だけを参照する。
        sock.connect((target_ip, CONNECT_PROBE_PORT))
        return sock.getsockname()[0]
    except OSError:
        return DEFAULT_INTERFACE_IP
    finally:
        if sock is not None:
            sock.close()


def open_multicast_socket(group: str, port: int, interface_ip: str) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("", port))
        except OSError:
            sock.bind((interface_ip, port))

        membership = struct.pack("=4s4s", socket.inet_aton(group), socket.inet_aton(interface_ip))
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, membership)
    except OSError:
        sock.close()
        raise
    return sock


def iter_feedback_packets(
    sock: socket.socket, machine_no: int | None = None, timeout_s: float = 0.0
) -> Iterator[bytes]:
    """128B を取り出す。machine_no があれば購読を SUBSCRIBE_RENEW_S ごとに更新する。

    timeout_s > 0 のとき、その時間パケットが来なければ socket.timeout を送出する。
    """
    if machine_no is None:
        while True:
            payload, _sender = sock.recvfrom(RECEIVE_BUFFER_SIZE)
            if len(payload) == PACKET_SIZE:
                yield payload
    sock.settimeout(SUBSCRIBE_RENEW_S)
    next_renew = 0.0
    last_rx = time.monotonic()
    while True:
        now = time.monotonic()
        if now >= next_renew:
            send_subscribe(sock, machine_no)
            next_renew = now + SUBSCRIBE_RENEW_S
        try:
            payload, _sender = sock.recvfrom(RECEIVE_BUFFER_SIZE)
        except socket.timeout:
            if timeout_s > 0 and time.monotonic() - last_rx >= timeout_s:
                raise
            continue
        last_rx = time.monotonic()
        if len(payload) == PACKET_SIZE:
            yield payload


def decode_feedback_packet(data: bytes, machine_type: str = "auto") -> FeedbackPacket:
    if machine_type not in MACHINE_TYPES:
        raise ValueError(f"unknown machine type: {machine_type}")
    if len(data) != PACKET_SIZE:
        raise ValueError(f"packet size must be {PACKET_SIZE}, got {len(data)}")

    expected_sync = {
        "orion": bytes((SYNC0, SYNC1)),
        "4ws": bytes((SYNC0, UDP_4WS_SYNC1)),
    }
    actual_sync = data[:2]
    if machine_type == "auto":
        if actual_sync not in expected_sync.values():
            raise ValueError(f"unknown feedback sync bytes: {actual_sync.hex()}")
    elif actual_sync != expected_sync[machine_type]:
        raise ValueError(f"unexpected feedback sync bytes for {machine_type}: {actual_sync.hex()}")

    return decode_robot_feedback_packet(data, allow_missing_steering=actual_sync == expected_sync["4ws"])


def packet_to_dict(packet: FeedbackPacket) -> dict[str, object]:
    # 未取得の4WS帰還を標準JSONでも扱える値にする。
    def json_value(value):
        if isinstance(value, tuple):
            return tuple(json_value(item) for item in value)
        return None if isinstance(value, float) and not math.isfinite(value) else value

    values = {key: json_value(value) for key, value in asdict(packet).items()}
    values["machine_type"] = packet.machine_type
    values["sync_valid"] = packet.is_sync_valid
    values["kick_state"] = packet.kick_state
    values["motor_current"] = packet.motor_current
    return values


def format_packet_summary(index: int, packet: FeedbackPacket) -> str:
    return (
        f"#{index} type={packet.machine_type} "
        f"counter={packet.check_counter} "
        f"sync={int(packet.is_sync_valid)} "
        f"crc={int(packet.is_crc_valid)} "
        f"yaw={packet.imu_yaw_deg:.3f} "
        f"battery={packet.battery_voltage:.3f} "
        f"kick={packet.kick_state} "
        f"motor_current={','.join(f'{value:.1f}' for value in packet.motor_current)} "
        f"error=({packet.current_error_id},{packet.current_error_info},{packet.current_error_value:.3f})"
    )
