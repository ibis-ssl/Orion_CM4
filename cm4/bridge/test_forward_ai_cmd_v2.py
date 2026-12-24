# -*- coding: utf-8 -*-
"""forward_ai_cmd_v2.cpp (ai_cmd_v2.out) のホスト上での結合スモークテスト。

--debug モードは UART へ書かず、送信するはずの 72 バイトを 16 進表示する。
その出力がワイヤ上のバイト列そのものなので、実機 UART も STM32 も無しに
「何を G474 へ送るか」を機械検査できる。/dev/serial0 の open だけは成立させる
必要があるので pty を渡す。

検査する不変条件:
  1. passthrough (mode 3 / --passthrough) は受信 64 バイトを byte0 だけ 0xFE に
     置き換えて素通しする。旧構成との A/B 比較の土台がここ。
  2. mode 4 は CM4 で位置制御ループを閉じ、mode 3 へ変換して送る。
  3. crane 無通信・feedback 無通信のいずれでも速度指令が 0 になり
     STOP_EMERGENCY が立つ (検収条件 4)。
  4. ロボット ID を決定できないときは黙って 0 号機として動かず落ちる。
  5. --debug なしの実運用モードで、位置制御の状態表示が実際に出ること。
     ここだけは pty を実 UART 代わりに使って本物の送信経路を通す。

cm4/firmware/test_*.py と同じ unittest 方式 (pytest は使わない)。
"""

import math
import os
import pty
import re
import socket
import struct
import subprocess
import sys
import threading
import time
import unittest

BIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "bin", "ai_cmd_v2.out")
BIN = os.path.normpath(BIN)

# パケットのオフセットと符号化は packet_codec.py が正本。
from packet_codec import (  # noqa: E402
    CHECK_COUNTER, CMD_SIZE, CONTROL_MODE, CONTROL_MODE_ARGS, DRIBBLE_POWER, FEEDBACK_POS_X_OFFSET,
    FEEDBACK_POS_Y_OFFSET, FEEDBACK_SIZE, FEEDBACK_SYNC, FLAGS, KICK_POWER,
    LINEAR_VELOCITY_LIMIT_HIGH, INPUT_PACKET_SIZE, STOP_EMERGENCY_BIT, TARGET_GLOBAL_POS_X_HIGH,
    TERMINAL_VELOCITY_HIGH, PATH_VALID_BIT, SEQUENCE_VALID_BIT, DIAG_PACKET_SIZE,
    DIAG_FLAG_PATH_REJECTED, build_config_packet, build_config_packet_v3, build_packet,
    decode_diag_packet, frame_crc8, feedback_crc8, encode_two_byte as enc)
from packet_codec import MODE_POLAR_VELOCITY as POLAR_VELOCITY_TARGET_MODE  # noqa: E402
from packet_codec import MODE_POSITION_TARGET as POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE  # noqa: E402

UART_PACKET_SIZE = 72

HEX_TOKEN = re.compile(r"0x([0-9a-f]+)")


def dec(high, low, value_range):
    return ((high << 8 | low) - 32767.0) / 32767.0 * value_range


def build_command(check_counter, mode, target=(2.0, -1.0), velocity_limit=3.0, terminal_velocity=0.0, terminal_xy=(0.0, 0.0), flags=0x01):
    d = bytearray(CMD_SIZE)
    d[0] = 0xFE
    d[CHECK_COUNTER] = check_counter & 0xFF
    d[2:4] = enc(0.5, 32.767)    # vision_global_pos x
    d[4:6] = enc(0.25, 32.767)   # vision_global_pos y
    d[6:8] = enc(0.3, math.pi)   # vision_global_theta
    d[8:10] = enc(-0.7, math.pi)  # target_global_theta
    d[KICK_POWER] = 10
    d[DRIBBLE_POWER] = 5
    d[12:14] = enc(4.0, 32.767)  # acceleration_limit
    d[LINEAR_VELOCITY_LIMIT_HIGH:LINEAR_VELOCITY_LIMIT_HIGH + 2] = enc(velocity_limit, 32.767)
    d[16:18] = enc(5.0, 32.767)  # angular_velocity_limit
    d[18:20] = struct.pack(">H", 100)  # latency_time_ms (生の uint16)
    d[20:22] = struct.pack(">H", 33)   # elapsed_time_ms_since_last_vision
    d[FLAGS] = flags
    d[CONTROL_MODE] = mode
    if mode == POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE:
        d[CONTROL_MODE_ARGS:CONTROL_MODE_ARGS + 2] = enc(terminal_xy[0], 32.767)
        d[CONTROL_MODE_ARGS + 2:CONTROL_MODE_ARGS + 4] = enc(terminal_xy[1], 32.767)
    else:
        d[CONTROL_MODE_ARGS:CONTROL_MODE_ARGS + 2] = enc(1.25, 32.767)
        d[CONTROL_MODE_ARGS + 2:CONTROL_MODE_ARGS + 4] = enc(-0.5, 32.767)
    # crane は byte 28..31 / 38..63 をゼロ初期化しない。素通し経路がその領域まで
    # そのまま運ぶことを確かめるため、固定パターンを入れておく。
    d[28:32] = bytes([0xDE, 0xAD, 0xBE, 0xEF])
    d[TARGET_GLOBAL_POS_X_HIGH:TARGET_GLOBAL_POS_X_HIGH + 2] = enc(target[0], 32.767)
    d[TARGET_GLOBAL_POS_X_HIGH + 2:TARGET_GLOBAL_POS_X_HIGH + 4] = enc(target[1], 32.767)
    d[TERMINAL_VELOCITY_HIGH:TERMINAL_VELOCITY_HIGH + 2] = enc(terminal_velocity, 32.767)
    for i in range(38, CMD_SIZE):
        d[i] = (i * 7) & 0xFF
    return bytes(d)


def build_feedback(x, y, check_counter=0):
    fb = bytearray(FEEDBACK_SIZE)
    fb[0], fb[1] = FEEDBACK_SYNC
    fb[3] = check_counter
    fb[FEEDBACK_POS_X_OFFSET:FEEDBACK_POS_X_OFFSET + 4] = struct.pack("<f", x)
    fb[FEEDBACK_POS_Y_OFFSET:FEEDBACK_POS_Y_OFFSET + 4] = struct.pack("<f", y)
    fb[2] = feedback_crc8(fb)
    return bytes(fb)


def checksum(buf):
    return sum(buf[:UART_PACKET_SIZE - 1]) & 0xFF


class Bridge(object):
    """ai_cmd_v2.out を --debug で起動し、送信されるはずの 72 バイトを読み出す。"""

    def __init__(self, port_base, robot_id=0, extra_args=None, debug=True):
        self.cmd_port = port_base
        self.cam_port = port_base + 1
        self.feedback_port = port_base + 2
        self.config_port = port_base + 3
        self.diag_port = port_base + 4
        self.robot_id = robot_id
        self.master, self.slave = pty.openpty()
        args = [BIN] + (["--debug"] if debug else [])
        args += ["--serial-port", os.ttyname(self.slave),
                "--robot-id", str(robot_id),
                "--ai-cmd-port", str(self.cmd_port),
                "--local-cam-port", str(self.cam_port),
                "--feedback-port", str(self.feedback_port),
                # 既定の 12350 のままだと、テストを並べたときに 2 プロセス目の
                # bind が失敗する (設定ポートには意図的に SO_REUSEADDR を付けていない)。
                "--config-port", str(self.config_port),
                "--diag-port", str(self.diag_port),
                "--multicast-if", "127.0.0.1"]
        if extra_args:
            args += extra_args
        self.log_path = "/tmp/test_ai_cmd_v2_%d.log" % port_base
        self.log = open(self.log_path, "w+")
        self.proc = subprocess.Popen(["stdbuf", "-oL"] + args, stdout=self.log, stderr=subprocess.STDOUT, text=True)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # --debug なしでは pty へ本当に書く。読み手が居ないと pty のバッファが
        # 埋まって write_some がブロックし、制御ループごと止まる。
        self.drain_stop = False
        self.drain = None
        self.pty_counter = 0
        if not debug:
            self.drain = threading.Thread(target=self._drain_pty, daemon=True)
            self.drain.start()
        self._wait_until_running()

    def _wait_until_running(self, deadline_s=5.0):
        """起動バナーの最終行が出るまで待つ。

        固定 sleep だと、遅いときは足りず速いときは待ちすぎる。"control kp" は
        全オプションの解析と検証を通り抜けたあとに出るので、この行が出た時点で
        引数エラーで落ちないことと UART/ソケットの初期化開始が確定する。
        """
        end = time.monotonic() + deadline_s
        while time.monotonic() < end:
            if "control kp" in self._read_log():
                return
            if self.proc.poll() is not None:
                raise RuntimeError("ai_cmd_v2.out が起動直後に終了しました:\n" + self._read_log())
            time.sleep(0.01)
        raise RuntimeError(f"ai_cmd_v2.out が {deadline_s}s 以内に起動を終えませんでした:\n" + self._read_log())

    def _drain_pty(self):
        pending = b""
        while not self.drain_stop:
            try:
                data = os.read(self.master, 4096)
            except OSError:
                return
            if not data:
                return
            pending += data
            while len(pending) >= UART_PACKET_SIZE:
                self.pty_counter = pending[CHECK_COUNTER]
                pending = pending[UART_PACKET_SIZE:]

    def _read_log(self):
        self.log.flush()
        pos = self.log.tell()
        self.log.seek(0)
        text = self.log.read()
        self.log.seek(pos)
        return text

    def send_command(self, command):
        self.tx.sendto(build_packet(command), ("127.0.0.1", self.cmd_port))

    def send_raw(self, payload):
        self.tx.sendto(payload, ("127.0.0.1", self.cmd_port))

    def send_feedback(self, x, y, echo=None):
        """G474 と同じく、最後に受けた指令の check_counter を返す。echo で上書きできる。"""
        if echo is None:
            echo = self.last_uart_counter()
        self.tx.sendto(build_feedback(x, y, echo), ("127.0.0.1", self.feedback_port))

    def last_uart_counter(self):
        if self.drain is not None:
            return self.pty_counter
        latest = self.frames(latest=True)
        return latest[0][CHECK_COUNTER] if latest else 0

    def send_config(self, kp, decel, tolerance, robot_id=0xFF):
        self.tx.sendto(build_config_packet(kp, decel, tolerance, robot_id), ("127.0.0.1", self.config_port))

    def frames(self, latest=False):
        """--debug 出力を 72 バイトのリスト列として返す（送信順）。"""
        out = []
        lines = self._read_log().splitlines()
        for line in reversed(lines) if latest else lines:
            tokens = HEX_TOKEN.findall(line.strip())
            if len(tokens) != UART_PACKET_SIZE:
                continue
            if HEX_TOKEN.sub("", line.strip()).strip() != "":
                continue
            # pritBinData は uint8_t へキャスト済みだが、比較前に念のため下位 1 バイトへ正規化する。
            out.append([int(t, 16) & 0xFF for t in tokens])
            if latest:
                break
        return out

    def close(self):
        self.drain_stop = True
        self.proc.terminate()
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait(timeout=5)
        self.tx.close()
        self.log.close()
        os.close(self.master)
        os.close(self.slave)


class ForwardAiCmdV2Test(unittest.TestCase):
    def setUp(self):
        if not os.path.exists(BIN):
            self.skipTest("%s がありません。cm4/build.sh を先に実行してください" % BIN)
        self.bridges = []

    def tearDown(self):
        for bridge in self.bridges:
            bridge.close()

    def start(self, port_base, **kwargs):
        bridge = Bridge(port_base, **kwargs)
        self.bridges.append(bridge)
        return bridge

    def assert_passthrough(self, frame, command):
        """素通し経路は byte0 を 0xFE にする以外、受信 64 バイトを変えない。"""
        self.assertEqual(frame[0], 0xFE)
        self.assertEqual(bytes(frame[1:CMD_SIZE]), command[1:CMD_SIZE])
        # byte 64..70 は未定義領域。送信側は常にゼロで初期化する。
        self.assertEqual(frame[CMD_SIZE:UART_PACKET_SIZE - 1], [0] * 7)
        self.assertEqual(frame[UART_PACKET_SIZE - 1], checksum(frame))

    def test_atlas_profile_accepts_manual_and_stops_mode4(self):
        bridge = self.start(12730, extra_args=["--machine", "atlas"])
        cmd = build_command(1, POLAR_VELOCITY_TARGET_MODE, flags=0x20)
        bridge.send_command(cmd)
        time.sleep(.1)
        self.assert_passthrough(bridge.frames()[-1], cmd)
        bridge.send_command(build_command(2, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE))
        time.sleep(.1)
        self.assertTrue(bridge.frames()[-1][FLAGS] & 8)

    def test_atlas_strategy_anchor_and_expiry(self):
        bridge = self.start(12760, extra_args=["--machine", "atlas"])
        cmd = bytearray(build_command(1, 5, flags=0x20))
        struct.pack_into(">HH2sBB4HBH", cmd, 24, 33067, 32767, b"A1", 0, 255, *([32767]*4), 1, 150)
        cmd[49] = 0
        fb = bytearray(build_feedback(0, 0))
        fb[1] = 0xeb
        struct.pack_into(">4H", fb, 100, 36044, 32767, 32767, 32767)
        fb[2] = feedback_crc8(fb)
        bridge.tx.sendto(fb, ("127.0.0.1", bridge.feedback_port))
        bounds = bytearray(struct.pack("<8B8h", 171, 238, 0, 1, fb[4], fb[3], 15, 0, *([-8300,8300]*4)))
        bounds[2] = frame_crc8(bounds)
        bridge.tx.sendto(bounds, ("127.0.0.1", bridge.feedback_port))
        bridge.send_command(cmd)
        time.sleep(.1)
        frame = bridge.frames()[-1]
        self.assertEqual(frame[23], 5)
        self.assertAlmostEqual(int.from_bytes(frame[32:34], "big"), 35909, delta=1)
        cmd[1] = 2
        bridge.send_command(cmd)
        time.sleep(.1)
        self.assertEqual(bridge.frames()[-1][FLAGS], 8)

    def test_atlas_motion_conversion(self):
        bridge = self.start(12830, extra_args=["--machine", "atlas"])
        cmd = bytearray(build_command(1, 5, flags=0x20))
        struct.pack_into(">H", cmd, 12, 37767)
        struct.pack_into(">HH2sBB4HBH", cmd, 24, 35767, 32767, b"A2", 0, 153, *([32767]*4), 1, 150)
        cmd[45:50] = bytes([2, 0, 80, 0, 2])
        fb = bytearray(build_feedback(0, 0))
        fb[1] = 0xeb
        struct.pack_into(">4H", fb, 100, *([32767]*4))
        fb[2] = feedback_crc8(fb)
        bounds = bytearray(struct.pack("<8B8h", 171, 238, 0, 1, fb[4], fb[3], 15, 0, *([-8300,8300]*4)))
        bounds[2] = frame_crc8(bounds)
        for data in (fb, bounds):
            bridge.tx.sendto(data, ("127.0.0.1", bridge.feedback_port))
        bridge.send_command(cmd)
        time.sleep(.1)
        frame = bridge.frames()[-1]
        self.assertEqual(bytes(frame[24:32]), struct.pack(">HH2sBB", 33267, 32767, b"A1", 255, 153))
        self.assertEqual(bytes(frame[45:50]), bytes(5))
        self.assertEqual(frame[44], 0)
        cmd[1] = 2
        bridge.send_command(cmd)
        time.sleep(.1)
        self.assertEqual(bridge.frames()[-1][FLAGS], 8)

    def test_atlas_field_heading(self):
        bridge = self.start(12850, extra_args=["--machine", "atlas"])
        cmd = bytearray(build_command(1, 5, flags=0x25))
        struct.pack_into(">HH2sBB4HBH", cmd, 24, 33067, 34338, b"A1", 0, 153,
                         *([32767]*4), 1, 150)
        cmd[43:51] = bytes(8)
        fb = bytearray(build_feedback(0, 0))
        fb[1] = 0xeb
        struct.pack_into("<f", fb, 13, 90.0)
        struct.pack_into(">4H", fb, 100, *([32767]*4))
        fb[2] = feedback_crc8(fb)
        bounds = bytearray(struct.pack("<8B8h", 171, 238, 0, 1, fb[4], fb[3], 15, 0, *([-8300,8300]*4)))
        bounds[2] = frame_crc8(bounds)
        for data in (fb, bounds):
            bridge.tx.sendto(data, ("127.0.0.1", bridge.feedback_port))
        bridge.send_command(cmd)
        time.sleep(.05)
        frame = bridge.frames()[-1]
        self.assertEqual(frame[FLAGS], 0x25)
        self.assertAlmostEqual(int.from_bytes(frame[32:34], "big"), 32767, delta=1)

    def test_atlas_unwind_and_stop(self):
        self.check_unwind(b"A1", 6553, 0, 0)

    def test_atlas_requested_unwind(self):
        self.check_unwind(b"A2", 2458, 2, -785)

    def check_unwind(self, mode, offset, policy, target):
        # 実機と別ポートの疑似UARTで、速度ゼロを保ったときだけ巻き戻す。
        bridge = self.start(12780, extra_args=["--machine", "atlas"])
        cmd = bytearray(build_command(1, 5, flags=0x20))
        cmd[8:12] = bytes([127, 255, 0, 0])
        struct.pack_into(">HH2sBB4HBHBB", cmd, 24, 32767, 32767, mode, 255, 153,
                         *([32767]*4), 1, 150, 20, 0)
        cmd[45:50] = bytes([1 if mode == b"A2" else 0, 0, 0, 0, policy])
        fb = bytearray(build_feedback(0, 0))
        fb[1] = 0xeb
        struct.pack_into(">4H", fb, 100, 32767+offset, 32767-offset, 32767, 32767)
        fb[2] = feedback_crc8(fb)
        bounds = bytearray(struct.pack("<8B8h", 171, 238, 0, 1, fb[4], fb[3], 15, 0,
                                      -8330,8330,-8342,8342,-8351,8351,-8320,8320))
        bounds[2] = frame_crc8(bounds)
        for i in range(1, 26):
            cmd[1] = i
            if i == 23:
                cmd[49] = 1
            if i == 24:
                cmd[49] = 3
            if i == 25:
                cmd[49] = 0
                cmd[22] = 40
            for data in (fb, bounds):
                bridge.tx.sendto(data, ("127.0.0.1", bridge.feedback_port))
            bridge.send_command(cmd)
            time.sleep(.02)
        frames = bridge.frames()
        self.assertEqual(frames[0][44], 0)
        self.assertTrue(all(frame[49] == 0 for frame in frames))
        self.assertEqual(frames[-4][44], 1)
        self.assertAlmostEqual(int.from_bytes(frames[-4][32:34], "big"), 32767+target, delta=2)
        self.assertEqual(frames[-3][44], 0)
        self.assertEqual(frames[-3][FLAGS], 32)
        self.assertEqual(frames[-2][FLAGS], 8)
        self.assertEqual(frames[-1][44], 0)
        self.assertEqual(frames[-1][FLAGS], 40)

    def test_atlas_mismatch_stops_manual(self):
        bridge = self.start(12750, extra_args=["--machine", "atlas"])
        feedback = bytearray(build_feedback(1, 2))
        bridge.tx.sendto(feedback, ("127.0.0.1", bridge.feedback_port))
        time.sleep(.04)
        bridge.send_command(build_command(1, POLAR_VELOCITY_TARGET_MODE, flags=0x20))
        time.sleep(.08)
        self.assertEqual(bridge.frames()[-1][FLAGS] & 0x38, 8)
        feedback[1] = 0xEB
        bridge.tx.sendto(feedback, ("127.0.0.1", bridge.feedback_port))
        time.sleep(.04)
        cmd = build_command(2, POLAR_VELOCITY_TARGET_MODE, flags=0x20)
        bridge.send_command(cmd)
        time.sleep(.08)
        self.assert_passthrough(bridge.frames()[-1], cmd)

    def test_orion_stops_atlas_requests(self):
        bridge = self.start(12740)
        bridge.send_command(build_command(1, POLAR_VELOCITY_TARGET_MODE, flags=0x10))
        time.sleep(.1)
        self.assertEqual(bridge.frames()[-1][FLAGS] & 0x38, 8)

    def test_mode3_is_forwarded_unchanged(self):
        bridge = self.start(12420)
        commands = [build_command(c, POLAR_VELOCITY_TARGET_MODE) for c in range(1, 6)]
        for command in commands:
            bridge.send_command(command)
            time.sleep(0.05)
        time.sleep(0.2)
        frames = bridge.frames()
        self.assertEqual(len(frames), len(commands), "mode 3 は crane の check_counter 変化ごとに 1 回だけ送る")
        for frame, command in zip(frames, commands):
            self.assert_passthrough(frame, command)

    def test_passthrough_flag_forwards_mode4_unchanged(self):
        bridge = self.start(12430, extra_args=["--passthrough"])
        commands = [build_command(c, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE) for c in range(1, 6)]
        for command in commands:
            bridge.send_command(command)
            time.sleep(0.05)
        time.sleep(0.2)
        frames = bridge.frames()
        self.assertEqual(len(frames), len(commands))
        for frame, command in zip(frames, commands):
            self.assert_passthrough(frame, command)
            self.assertEqual(frame[CONTROL_MODE], POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE,
                             "--passthrough は mode 4 を変換せずそのまま流す")

    def test_mode4_closes_position_loop_and_emits_mode3(self):
        bridge = self.start(12440)
        command = build_command(1, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(2.0, -1.0), velocity_limit=3.0)
        deadline = time.time() + 1.0
        while time.time() < deadline:
            bridge.send_command(command)
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.02)
        frames = [f for f in bridge.frames() if f[FLAGS] & (1 << STOP_EMERGENCY_BIT) == 0]
        self.assertTrue(frames, "feedback が届いていれば安全停止せず速度が出るはず")
        frame = frames[-1]
        self.assertEqual(frame[CONTROL_MODE], POLAR_VELOCITY_TARGET_MODE, "mode 4 を G474 へ流してはならない")
        r = dec(frame[CONTROL_MODE_ARGS], frame[CONTROL_MODE_ARGS + 1], 32.767)
        theta = dec(frame[CONTROL_MODE_ARGS + 2], frame[CONTROL_MODE_ARGS + 3], 32.767)
        # 現在位置 (0,0) から目標 (2,-1) へ。|e|=2.236 なので kp=2 で 4.47 m/s、
        # velocity_limit=3.0 と制動エンベロープ sqrt(2*3*2.236)=3.66 の小さい方で 3.0 に丸まる。
        self.assertAlmostEqual(r, 3.0, delta=0.02)
        self.assertAlmostEqual(theta, math.atan2(-1.0, 2.0), delta=0.02)
        # check_counter は CM4 が採番するので、送信ごとに変わらなければならない。
        counters = [f[CHECK_COUNTER] for f in bridge.frames()]
        self.assertTrue(len(set(counters)) > 5, "check_counter が変化しないと G474 の connected_ai が落ちる")
        for a, b in zip(counters, counters[1:]):
            self.assertNotEqual(a, b)

    def test_config_packet_updates_gain_while_running(self):
        """crane からの設定パケットで位置制御ゲインが稼働中に変わること。

        実機バイナリ側でも同じ経路 (config_packet.h) を通ることを押さえる。
        シミュレータ側だけ検査していると、現地で効かないことに実機で気付く。
        """
        # kp を速度指令から読み取るので、出力を変える遅延補償は切る
        bridge = self.start(12490, extra_args=["--latency-comp-ms", "0"])

        def drive_and_measure(seconds=0.4):
            # 目標まで 0.1 m。制動エンベロープ sqrt(2*3*0.1)=0.77 m/s なので
            # kp を 2 -> 4 にしても (0.2 -> 0.4) クランプに当たらない。
            command = build_command(1, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(0.1, 0.0))
            deadline = time.time() + seconds
            while time.time() < deadline:
                bridge.send_command(command)
                bridge.send_feedback(0.0, 0.0)
                time.sleep(0.02)
            frames = [f for f in bridge.frames() if f[FLAGS] & (1 << STOP_EMERGENCY_BIT) == 0]
            self.assertTrue(frames, "feedback が届いていれば安全停止せず速度が出るはず")
            return dec(frames[-1][CONTROL_MODE_ARGS], frames[-1][CONTROL_MODE_ARGS + 1], 32.767)

        self.assertAlmostEqual(drive_and_measure(), 0.2, delta=0.01, msg="既定ゲイン kp=2.0")
        bridge.send_config(kp=4.0, decel=3.0, tolerance=0.01)
        time.sleep(0.05)
        self.assertAlmostEqual(drive_and_measure(), 0.4, delta=0.01, msg="kp=4.0 適用後")
        self.assertIn("位置制御の設定を更新", bridge._read_log())

    def test_stops_when_crane_goes_silent(self):
        """検収条件 4: crane 無通信で速度指令がゼロになること。"""
        bridge = self.start(12450, extra_args=["--command-timeout-ms", "100"])
        command = build_command(1, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(2.0, -1.0))
        deadline = time.time() + 0.5
        while time.time() < deadline:
            bridge.send_command(command)
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.02)
        moving = [f for f in bridge.frames() if f[FLAGS] & (1 << STOP_EMERGENCY_BIT) == 0]
        self.assertTrue(moving, "止める前に一度は動いている必要がある")

        # crane だけ止める。feedback は流し続ける。
        silent_start = time.time()
        while time.time() - silent_start < 0.4:
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.02)

        frame = bridge.frames()[-1]
        r = dec(frame[CONTROL_MODE_ARGS], frame[CONTROL_MODE_ARGS + 1], 32.767)
        self.assertEqual(frame[CONTROL_MODE], POLAR_VELOCITY_TARGET_MODE)
        self.assertAlmostEqual(r, 0.0, delta=1e-3, msg="crane 断で速度指令がゼロにならない")
        self.assertTrue(frame[FLAGS] & (1 << STOP_EMERGENCY_BIT), "crane 断で STOP_EMERGENCY を立てる")
        self.assertEqual(frame[KICK_POWER], 0, "crane 断で古いキック指令を撃ち続けない")
        self.assertEqual(frame[DRIBBLE_POWER], 0)

    def _measure_stop_latency_ms(self, port_base, tx_rate_hz):
        """crane の最後の送信から STOP_EMERGENCY が出るまでの実測値 [ms]。"""
        bridge = self.start(port_base, extra_args=[
            "--command-timeout-ms", "100", "--tx-rate-hz", str(tx_rate_hz)])
        command = build_command(1, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(2.0, -1.0))
        deadline = time.time() + 0.4
        while time.time() < deadline:
            bridge.send_command(command)
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.02)

        # 最後の 1 通の時刻を原点にする。「送信ループを抜けた時刻」を原点にすると
        # 最後の sendto から 1 周期ぶん (ここでは 20 ms) 短く出る。
        bridge.send_command(command)
        bridge.send_feedback(0.0, 0.0)
        last_command_at = time.time()

        # ここから crane だけ黙る。feedback は流し続ける。
        stopped_at = None
        while time.time() - last_command_at < 0.5:
            bridge.send_feedback(0.0, 0.0)
            # 全履歴の再解析で停止検出時刻が遅れないよう、末尾の完全なフレームだけを読む。
            frames = bridge.frames(latest=True)
            if frames and frames[-1][FLAGS] & (1 << STOP_EMERGENCY_BIT):
                stopped_at = time.time()
                break
            time.sleep(0.002)
        self.assertIsNotNone(stopped_at, f"--tx-rate-hz {tx_rate_hz} で停止指令が出なかった")
        return (stopped_at - last_command_at) * 1000.0

    def test_stop_latency_does_not_depend_on_tx_rate(self):
        """停止指令は --tx-rate-hz のゲートを待たない。

        停止理由が変わった周期はレートに関わらず即送信する
        (forward_ai_cmd_v2.cpp の safety_changed)。これが壊れると、低い
        --tx-rate-hz ではゲート 1 周期ぶん停止が遅れる。20 Hz なら最大 50 ms で、
        「crane 断から約 104 ms」の予算を大きく超える。

        「動かないこと」を検査にしておかないと、レートを上げ下げしたときに
        停止レイテンシが一緒に動いても誰も気づかない。
        """
        fast = self._measure_stop_latency_ms(12470, tx_rate_hz=200)
        slow = self._measure_stop_latency_ms(12475, tx_rate_hz=20)

        # 予算は --command-timeout-ms(100) + ポーリング 1 ms + ログ検出の粒度。
        for name, value in (("200 Hz", fast), ("20 Hz", slow)):
            self.assertGreater(value, 90.0, f"{name}: {value:.1f} ms は timeout より早すぎる")
            self.assertLess(value, 145.0, f"{name}: {value:.1f} ms は停止予算を超えている")

        # 20 Hz のゲート 1 周期は 50 ms。待っていればここに出る。
        self.assertLess(abs(fast - slow), 30.0,
                        f"--tx-rate-hz で停止レイテンシが変わっている (200Hz {fast:.1f} ms / 20Hz {slow:.1f} ms)")

    def test_stops_when_feedback_goes_silent(self):
        """feedback は位置制御ループ内で唯一の位置信号。途絶したら止めるしかない。"""
        bridge = self.start(12460, extra_args=["--feedback-timeout-ms", "100"])
        command = build_command(1, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(2.0, -1.0))
        deadline = time.time() + 0.5
        while time.time() < deadline:
            bridge.send_command(command)
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.02)
        self.assertTrue([f for f in bridge.frames() if f[FLAGS] & (1 << STOP_EMERGENCY_BIT) == 0])

        # feedback だけ止める。crane は流し続ける。
        counter = 100
        silent_start = time.time()
        while time.time() - silent_start < 0.4:
            counter = counter + 1 if counter < 200 else 0
            bridge.send_command(build_command(counter, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(2.0, -1.0)))
            time.sleep(0.02)

        frame = bridge.frames()[-1]
        r = dec(frame[CONTROL_MODE_ARGS], frame[CONTROL_MODE_ARGS + 1], 32.767)
        self.assertAlmostEqual(r, 0.0, delta=1e-3, msg="feedback 断で速度指令がゼロにならない")
        self.assertTrue(frame[FLAGS] & (1 << STOP_EMERGENCY_BIT))

    def test_startup_without_feedback_does_not_move(self):
        """起動直後は feedback 未受信。位置が分からないまま動かしてはならない。"""
        bridge = self.start(12470)
        for c in range(1, 6):
            bridge.send_command(build_command(c, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(2.0, -1.0)))
            time.sleep(0.05)
        time.sleep(0.2)
        frames = bridge.frames()
        self.assertTrue(frames)
        for frame in frames:
            self.assertEqual(frame[CONTROL_MODE], POLAR_VELOCITY_TARGET_MODE)
            r = dec(frame[CONTROL_MODE_ARGS], frame[CONTROL_MODE_ARGS + 1], 32.767)
            self.assertAlmostEqual(r, 0.0, delta=1e-3)
            self.assertTrue(frame[FLAGS] & (1 << STOP_EMERGENCY_BIT))

    def test_stops_when_vision_is_unavailable(self):
        """crane が見失っている間の target_global_pos は推測値。そこへ走ってはならない。

        G474 は state_func.c:314 の同じ条件でホイールを止めるので実機の挙動は
        変わらないが、CM4 で止めることで simulator-cli 側（このビットを見ない）と
        挙動が揃う。
        """
        bridge = self.start(12475)
        for c in range(1, 8):
            bridge.send_command(build_command(c, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(2.0, -1.0), flags=0x00))
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.03)
        time.sleep(0.1)
        frames = bridge.frames()
        self.assertTrue(frames)
        for frame in frames:
            self.assertEqual(frame[CONTROL_MODE], POLAR_VELOCITY_TARGET_MODE)
            r = dec(frame[CONTROL_MODE_ARGS], frame[CONTROL_MODE_ARGS + 1], 32.767)
            self.assertAlmostEqual(r, 0.0, delta=1e-3, msg="vision 不可でも動いている")
            self.assertTrue(frame[FLAGS] & (1 << STOP_EMERGENCY_BIT))

    def test_latency_comp_is_on_by_default_and_logged(self):
        """遅延補償は指定しなくても 100 ms で入り、0 を明示したときだけ切れること。"""
        for port, args, expected in ((12620, [], "latency comp 100 ms"),
                                     (12630, ["--latency-comp-ms", "0"], "latency comp 0 ms")):
            bridge = self.start(port, extra_args=args)
            deadline = time.time() + 2.0
            while expected not in bridge._read_log() and time.time() < deadline:
                time.sleep(0.02)
            self.assertIn(expected, bridge._read_log())

    def _elapsed_while_silent(self, port, elapsed_ms, silent_s, latency_ms=0):
        """指令を 0.2 秒送ってから途切れさせ、途切れた後のフレームの (経過時間, 停止か) を返す。"""
        bridge = self.start(port, extra_args=["--command-timeout-ms", "300", "--feedback-timeout-ms", "300"])
        command = bytearray(build_command(1, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE))
        command[18:20] = struct.pack(">H", latency_ms)
        command[20:22] = struct.pack(">H", elapsed_ms)
        for _ in range(10):  # 受信の準備ができる前の 1 発だけに頼らない
            bridge.send_command(command)
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.02)
        sent = len(bridge.frames())
        deadline = time.time() + silent_s
        while time.time() < deadline:
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.02)
        return [((f[20] << 8) | f[21], bool(f[FLAGS] & (1 << STOP_EMERGENCY_BIT))) for f in bridge.frames()[sent:]]

    def test_command_age_is_added_to_vision_elapsed(self):
        """指令が途切れている間に送り直す Vision 座標には、指令が届いてからの時間を足すこと。

        G474 は check_counter の変化で時間を数え直すので、CM4 が採番して送り直すと滞留時間が抜ける。
        """
        frames = self._elapsed_while_silent(12640, 33, 0.2)
        elapsed = [e for e, stop in frames if not stop]
        self.assertGreater(len(elapsed), 5)
        self.assertGreater(elapsed[-1], 33 + 130, "途切れている時間だけ増える")
        self.assertEqual(elapsed, sorted(elapsed))

    def test_vision_stale_stop_matches_the_elapsed_sent_to_g474(self):
        """G474 は 500 ms 超で走行を止める。CM4 も同じ値で判定し、キックも一緒に止めること。"""
        frames = self._elapsed_while_silent(12650, 420, 0.2)
        self.assertTrue(any(stop for _, stop in frames), "500 ms を超えたら止まる")
        for elapsed, stop in frames:
            self.assertEqual(stop, elapsed > 500, f"elapsed={elapsed}")

    def test_command_loss_does_not_look_like_vision_loss_to_g474(self):
        """crane が止まっただけのとき、G474 の Vision 途絶の警告（500 ms 以上でブザー）を鳴らさないこと。

        CM4 は指令の途絶で既に停止を送っているので、足した滞留時間は途中で止める。
        G474 は LATENCY と check_counter の変化からの時間も足して 500 ms を超えると、向きの Vision 補正もやめる。
        """
        frames = self._elapsed_while_silent(12660, 14, 1.0, latency_ms=100)
        self.assertTrue(frames[-1][1], "停止を送り続ける")
        self.assertEqual(frames[-1][0], 380, "減速中の位置の補償のため、手前までは足す")
        self.assertLess(max(e for e, _ in frames) + 100, 500, "LATENCY を足しても向きの補正の範囲に収まる")

    def test_command_loss_keeps_real_vision_loss(self):
        """crane が Vision の途絶を伝えた後に止まったら、その値を小さく見せないこと。"""
        frames = self._elapsed_while_silent(12670, 700, 0.6)
        self.assertGreaterEqual(min(e for e, _ in frames), 700)
        self.assertTrue(all(stop for _, stop in frames))

    def test_resume_waits_for_position_that_reflects_the_new_command(self):
        """指令の再開直後は、新しい指令を反映した位置が G474 から返るまで止まっていること。

        途絶中の G474 の位置は、最後に受けた Vision 座標に戻っている。機体が惰走していると実際と離れるので、
        その位置で制御すると、止まっていてよい機体が一瞬走り出す（8番機で 3.2 m/s の指令が 10 ms 出た）。
        """
        bridge = self.start(12680)
        far = build_command(1, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(0.0, 0.0))
        for _ in range(10):
            bridge.send_command(far)
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.02)
        for _ in range(15):  # crane 断。G474 は古い位置 (0, 0) を返し続ける
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.02)
        old_echo = bridge.last_uart_counter()
        sent = len(bridge.frames())
        here = build_command(2, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(0.5, 0.0))
        for _ in range(15):  # 再開。位置はまだ古い指令のもの
            bridge.send_command(here)
            bridge.send_feedback(0.0, 0.0, echo=old_echo)
            time.sleep(0.02)
        for frame in bridge.frames()[sent:]:
            self.assertTrue(frame[FLAGS] & (1 << STOP_EMERGENCY_BIT), "古い位置のまま走り出してはならない")
        for _ in range(10):  # 新しい指令を反映した位置が返れば走る
            bridge.send_command(here)
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.02)
        self.assertFalse(bridge.frames()[-1][FLAGS] & (1 << STOP_EMERGENCY_BIT), "位置が揃ったら動ける")

    def test_position_state_is_logged_in_normal_mode(self):
        """--debug なしの実運用モードで位置制御の状態表示が出ること。

        他のテストは --debug 経路しか通らないので、実運用の表示だけが無言に
        なっていても気付けない。表示は「crane から新しい指令が来た周期」と
        「停止理由が変わった周期」に限る設計なので、crane レート (20Hz) 相当で
        出て UART 送信レート (100Hz) 相当では出ないことまで検査する。
        """
        bridge = self.start(12495, debug=False)
        counter = 0
        deadline = time.time() + 1.0
        while time.time() < deadline:
            counter = counter + 1 if counter < 200 else 0
            bridge.send_command(build_command(counter, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(2.0, -1.0)))
            bridge.send_feedback(0.0, 0.0)
            time.sleep(0.05)  # 20Hz
        time.sleep(0.2)

        lines = [ln for ln in bridge._read_log().splitlines() if "POS[" in ln]
        self.assertTrue(lines, "位置制御の状態が一度も表示されていない:\n" + bridge._read_log()[-2000:])
        self.assertIn("POS[Ok]", "\n".join(lines))
        self.assertGreaterEqual(len(lines), 10, "crane の指令ごとに出ていない (%d 行)" % len(lines))
        self.assertLessEqual(len(lines), 45, "UART 送信のたびに出ている (%d 行)" % len(lines))

    def test_malformed_datagrams_are_discarded(self):
        """長さ違いと先頭CHECK_COUNTER不一致の指令は採用しない。"""
        bridge = self.start(12480)
        command = build_command(7, POLAR_VELOCITY_TARGET_MODE)
        bridge.send_command(command)
        time.sleep(0.1)
        before = len(bridge.frames())
        bad_counter = bytearray(build_packet(build_command(8, POLAR_VELOCITY_TARGET_MODE)))
        bad_counter[0] ^= 1
        for payload in (b"", b"\x00" * 64, b"\x00" * (INPUT_PACKET_SIZE + 1),
                        b"\x00" * 715, bad_counter):
            bridge.send_raw(payload)
            time.sleep(0.05)
        time.sleep(0.2)
        frames = bridge.frames()
        self.assertEqual(len(frames), before, "不正長のデータグラムで送信してはならない")
        self.assert_passthrough(frames[-1], command)

    def test_exits_when_robot_id_is_out_of_range(self):
        """ID が決まらないまま 0 号機として動き出さないこと。"""
        master, slave = pty.openpty()
        try:
            proc = subprocess.run([BIN, "--debug", "--serial-port", os.ttyname(slave), "--robot-id", "99"],
                                  capture_output=True, text=True, timeout=10)
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn("ロボット ID を決定できません", proc.stdout + proc.stderr)
        finally:
            os.close(master)
            os.close(slave)

    def test_rejects_invalid_body_compensation_options(self):
        """機体座標の補正の引数が不正なら、理由を出して起動しないこと。"""
        master, slave = pty.openpty()
        try:
            for option, value in (("--body-map", "1,0,0"), ("--body-map", "2,0,0,2"),
                                  ("--latency-comp-body-ms", "100"), ("--latency-comp-body-ms", "100,900")):
                with self.subTest(option=option, value=value):
                    proc = subprocess.run([BIN, "--debug", "--serial-port", os.ttyname(slave), "--robot-id", "8", option, value],
                                          capture_output=True, text=True, timeout=10)
                    self.assertNotEqual(proc.returncode, 0)
                    self.assertIn(option, proc.stdout + proc.stderr)
        finally:
            os.close(master)
            os.close(slave)

    def test_flags_bit6_bit7_sanitized_before_uart(self):
        """Main へ送る UART フレームで FLAGS bit 6・7 と対応領域がクリアされること。"""
        bridge = self.start(12500)
        cmd = bytearray(build_command(5, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(1.0, 0.0)))
        cmd[FLAGS] |= (1 << PATH_VALID_BIT) | (1 << SEQUENCE_VALID_BIT)
        cmd[38] = 0x22
        cmd[60] = 0x88
        struct.pack_into(">H", cmd, 61, 123)
        bridge.send_command(bytes(cmd))
        bridge.send_feedback(0.0, 0.0)
        time.sleep(0.05)

        frames = bridge.frames()
        self.assertTrue(frames)
        frame = frames[-1]
        self.assertEqual(frame[FLAGS] & ((1 << PATH_VALID_BIT) | (1 << SEQUENCE_VALID_BIT)), 0)
        self.assertEqual(bytes(frame[38:63]), bytes(25))

    def test_diag_packet_and_config_v3(self):
        """実機ブリッジが v3 設定と送信連番を反映した診断パケットを送出すること。"""
        bridge = self.start(12510, robot_id=2)
        group = "224.5.20.102"
        mc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        mc.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        mc.bind((group, bridge.diag_port))
        mc.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                      socket.inet_aton(group) + socket.inet_aton("127.0.0.1"))
        try:
            bridge.tx.sendto(
                build_config_packet_v3(3.0, 3.5, 0.02, robot_id=2,
                                       lateral_acceleration=2.1, path_deceleration=2.8, lookahead_distance=0.4),
                ("127.0.0.1", bridge.config_port))

            for seq in (20, 24):
                cmd = bytearray(build_command(seq, POSITION_TARGET_WITH_TERMINAL_VELOCITY_MODE, target=(2.0, 0.0)))
                cmd[FLAGS] |= (1 << PATH_VALID_BIT) | (1 << SEQUENCE_VALID_BIT)
                cmd[38] = 0x15
                struct.pack_into(">H", cmd, 61, seq)
                bridge.send_command(bytes(cmd))
                bridge.send_feedback(0.0, 0.0)
                time.sleep(0.03)

            time.sleep(0.08)
            latest = None
            while True:
                mc.settimeout(0.05)
                try:
                    data = mc.recv(256)
                    if len(data) == DIAG_PACKET_SIZE:
                        latest = decode_diag_packet(data)
                except socket.timeout:
                    break

            self.assertIsNotNone(latest, "ai_cmd_v2 の診断パケットを受信できない")
            self.assertEqual(latest["version"], 1)
            self.assertEqual(latest["command_lost_count"], 3)
            self.assertEqual(latest["config_accept_count"], 1)
            self.assertEqual(latest["path_header"], 0x15)
            self.assertEqual(latest["command_sequence"], 24)
            self.assertTrue(latest["flags"] & (1 << DIAG_FLAG_PATH_REJECTED))
            self.assertAlmostEqual(latest["lateral_acceleration"], 2.1, delta=1e-5)
            self.assertAlmostEqual(latest["path_deceleration"], 2.8, delta=1e-5)
            self.assertAlmostEqual(latest["lookahead_distance"], 0.4, delta=1e-5)
        finally:
            mc.close()


if __name__ == "__main__":
    unittest.main()
