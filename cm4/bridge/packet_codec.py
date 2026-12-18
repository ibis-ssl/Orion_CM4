# -*- coding: utf-8 -*-
"""テストが使うパケットのオフセットと符号化を 1 箇所に集める。

このリポジトリは C++ 側のレイアウトを robot_packet_layout_test.cpp の
static_assert で守っているが、Python テストが独自にオフセット表を持つと
そちらは誰も検査しないまま静かにずれる。表を 1 つにして、ずれたときに
両方のテストが同時に落ちるようにする。

正本は cm4/bridge/robot_packet.h の enum Address / FlagAddress / ControlMode。
"""

import struct

CMD_SIZE = 64
SLOTS = 11
SLOT_SIZE = CMD_SIZE + 1
INPUT_PACKET_SIZE = SLOT_SIZE  # crane -> CM4: 機体ごとに65バイト
PACKET_SIZE = SLOT_SIZE * SLOTS  # cm4_sim -> simulator-cli: 715バイト
FEEDBACK_SIZE = 128
FEEDBACK_SYNC = (0xAB, 0xEA)
FEEDBACK_POS_X_OFFSET = 112
FEEDBACK_POS_Y_OFFSET = 116


def feedback_crc8(data):
    """128バイトfeedbackのbyte 3..127からCRC-8/ATMを計算する。"""
    if len(data) != FEEDBACK_SIZE:
        raise ValueError("feedbackは128バイトが必要")
    return frame_crc8(data)


def frame_crc8(data):
    """同期とCRCの後ろから末尾までを計算する。"""
    crc = 0
    for value in data[3:]:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc

# robot_packet.h の enum Address
CHECK_COUNTER = 1
VISION_GLOBAL_X_HIGH = 2
VISION_GLOBAL_Y_HIGH = 4
VISION_GLOBAL_THETA_HIGH = 6
TARGET_GLOBAL_THETA_HIGH = 8
KICK_POWER = 10
DRIBBLE_POWER = 11
ACCELERATION_LIMIT_HIGH = 12
LINEAR_VELOCITY_LIMIT_HIGH = 14
ANGULAR_VELOCITY_LIMIT_HIGH = 16
LATENCY_TIME_MS_HIGH = 18
ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH = 20
FLAGS = 22
CONTROL_MODE = 23
CONTROL_MODE_ARGS = 24
TARGET_GLOBAL_POS_X_HIGH = 32
TARGET_GLOBAL_POS_Y_HIGH = 34
TERMINAL_VELOCITY_HIGH = 36

# robot_packet.h の enum FlagAddress + robot_command_ops.h の拡張フラグ
IS_VISION_AVAILABLE_BIT = 0
ENABLE_CHIP_BIT = 1
STOP_EMERGENCY_BIT = 3
STEER_INIT_BIT = 4
PAD_POLAR_BIT = 5
PATH_VALID_BIT = 6
SEQUENCE_VALID_BIT = 7

# robot_packet.h の enum ControlMode
MODE_POLAR_VELOCITY = 3
MODE_POSITION_TARGET = 4


def encode_two_byte(value, value_range):
    """robot_packet.h convertFloatToTwoByte と同じ。

    range でクランプしてから量子化し、丸めずに切り捨てる。クランプを
    量子化後の整数に対して行うと範囲外の値で 1 LSB ずれる。
    """
    clamped = max(-value_range, min(value_range, value))
    raw = int(32767.0 * (clamped / value_range) + 32767.0)
    raw = max(0, min(65535, raw))
    return bytes([(raw >> 8) & 0xFF, raw & 0xFF])


def decode_two_byte(data, offset, value_range):
    raw = (data[offset] << 8) | data[offset + 1]
    return (raw - 32767.0) / 32767.0 * value_range


def build_packet(command):
    """craneからCM4へ送るCHECK_COUNTER 1バイトと指令64バイトを作る。"""
    if len(command) != CMD_SIZE:
        raise ValueError("commandは64バイトが必要")
    return bytes([command[CHECK_COUNTER]]) + bytes(command)


# --- 位置制御の設定パケット (config_packet.h) ---
# crane が位置制御ゲイン (PID) を稼働中に変更するための 28 バイト。指令パケットとは
# 別ポートで、2 バイト固定小数ではなく素の float32 little endian を使う。
# 設定も各機体のIP宛てへ送る。robot_idフィールドを指定して受信側で照合する。
CONFIG_PACKET_SIZE = 28
CONFIG_PACKET_VERSION = 2
CONFIG_PACKET_SIZE_V3 = 40
CONFIG_PACKET_VERSION_V3 = 3
CONFIG_BROADCAST_ID = 0xFF
CONFIG_PACKET_FORMAT = "<4sBBHfffff"
CONFIG_PACKET_V3_FORMAT = "<4sBBHffffffff"


def build_config_packet(kp, decel, tolerance, robot_id=CONFIG_BROADCAST_ID, ki=0.0, kd=0.0):
    return struct.pack(CONFIG_PACKET_FORMAT, b"OC4C", CONFIG_PACKET_VERSION, robot_id, 0, kp, decel, tolerance, ki, kd)


def build_config_packet_v3(
    kp,
    decel,
    tolerance,
    robot_id=CONFIG_BROADCAST_ID,
    ki=0.0,
    kd=0.0,
    lateral_acceleration=1.3,
    path_deceleration=1.2,
    lookahead_distance=0.3,
):
    return struct.pack(
        CONFIG_PACKET_V3_FORMAT,
        b"OC4C",
        CONFIG_PACKET_VERSION_V3,
        robot_id,
        0,
        kp,
        decel,
        tolerance,
        ki,
        kd,
        lateral_acceleration,
        path_deceleration,
        lookahead_distance,
    )


# --- CM4 診断パケット (diag_packet.h) ---
DIAG_PACKET_SIZE = 100
DIAG_PACKET_VERSION = 1
DIAG_PORT_BASE = 50300
DIAG_PACKET_FORMAT = "<BBBBI4sBBBBHHHHHHHHHHffffffffffffffff"

DIAG_FLAG_STOP_EMERGENCY_OUT = 0
DIAG_FLAG_PATH_ACTIVE = 1
DIAG_FLAG_PATH_REJECTED = 2
DIAG_FLAG_FEEDFORWARD_REJECTED = 3
DIAG_FLAG_CORNER_LIMITED = 4
DIAG_FLAG_PASSTHROUGH = 5
DIAG_FLAG_BUILD_DIRTY = 6


def decode_diag_packet(data):
    if len(data) != DIAG_PACKET_SIZE:
        raise ValueError("診断パケットは100バイトが必要")
    fields = struct.unpack(DIAG_PACKET_FORMAT, data)
    keys = (
        "version", "reason", "flags", "control_mode", "uptime_ms", "build_id",
        "command_check_counter", "tx_check_counter", "feedback_check_counter", "path_header",
        "command_sequence", "command_age_ms", "command_interval_max_ms", "feedback_age_ms",
        "command_count", "command_lost_count", "command_discard_count", "feedback_discard_count",
        "config_accept_count", "config_reject_count",
        "output_velocity_r", "output_velocity_theta",
        "position_x", "position_y", "target_x", "target_y", "target_speed", "path_remaining",
        "position_gain", "integral_gain", "derivative_gain", "deceleration", "position_tolerance",
        "lateral_acceleration", "path_deceleration", "lookahead_distance",
    )
    return dict(zip(keys, fields))
