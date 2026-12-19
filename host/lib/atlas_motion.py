"""Atlasの移動設定と通過点情報をA2指令に格納する。"""

import math
import struct

PROFILES = {
    "fast": (1, "高速移動"),
    "fast_corner": (2, "高速切り返し 0.50 m/s"),
    "arc": (3, "円弧追従"),
    "precise": (4, "連続精密移動"),
    "precise_corner": (5, "精密切り返し 0.75 m/s"),
    "auto": (6, "自動（直進・円弧）"),
}
CORNERS = ("fast_corner", "precise_corner")


def encode_motion(body, profile, distance=None, *, manual=False):
    """距離はm単位。既知の残距離か、手動走行での最初の通過点までの距離を渡す。"""
    if body[23] != 5 or body[28:30] != b"A1" or not body[22] & 32 or body[40] != 1:
        raise ValueError("A1極座標の方式1が必要です")
    if manual and (profile not in CORNERS or distance is None or distance < 0.1):
        raise ValueError("手動切り返しの距離が不正です")
    if distance is not None and not 0 <= distance <= 65.534:
        raise ValueError("距離が範囲外です")
    body[28:30] = b"A2"
    struct.pack_into(
        ">BHB",
        body,
        45,
        PROFILES[profile][0],
        65535 if distance is None else round(1000 * distance),
        int(manual),
    )


def route_profile(start, points, following=None):
    """進行方向の変化から、区間に使う移動設定を選ぶ。"""
    legs = [start, *points]
    if following is not None:
        legs.append(following)
    directions = [
        math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(legs, legs[1:]) if a != b
    ]
    turns = [
        math.remainder(b - a, math.tau) for a, b in zip(directions, directions[1:])
    ]
    if len(turns) >= 2:
        if any(
            a * b < 0 and min(abs(a), abs(b)) >= math.pi / 4
            for a, b in zip(turns, turns[1:])
        ):
            return "precise"
        if abs(sum(turns)) >= math.pi / 4 and max(map(abs, turns)) < math.pi / 4:
            return "arc"
    if following is not None and turns and abs(turns[-1]) >= math.pi / 4:
        return "fast_corner"
    return "fast"
