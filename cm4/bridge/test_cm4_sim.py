"""cm4_sim の結合スモークテストを担当する。

cm4_sim.out 単体を相手にする（simulator-cli は起動しない）ので、CI で
framework リポジトリに依存しない。

検査するもの:
  1. mode 4 の65Bを投げると mode 3 の715Bが出る（CHECK_COUNTER が毎回変化）
  2. 担当しないスロットが robot_id=0xFF + コマンド 64B ゼロ
  3. feedback の位置が出力の VISION_GLOBAL_X/Y へ反映される
  4. crane 無通信で速度指令がゼロになり STOP_EMERGENCY が立つ
  5. --seed 固定で劣化注入（遅延・ジッタ・ロス）が再現する

既定から離れたポートを使うので、動作中の試合やシミュレータには影響しない。

実行: python3 -m unittest discover -s cm4/bridge -p 'test_cm4_sim.py'
"""

import itertools
import math
import os
import socket
import struct
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
BINARY = REPO / "cm4" / "bin" / "cm4_sim.out"

# パケットのオフセットと符号化は packet_codec.py が正本。
from packet_codec import (  # noqa: E402
    ACCELERATION_LIMIT_HIGH, ANGULAR_VELOCITY_LIMIT_HIGH, CHECK_COUNTER, CMD_SIZE, CONTROL_MODE,
    CONTROL_MODE_ARGS, DRIBBLE_POWER, ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH, ENABLE_CHIP_BIT,
    FEEDBACK_POS_X_OFFSET, FEEDBACK_POS_Y_OFFSET, FEEDBACK_SIZE, FEEDBACK_SYNC, FLAGS,
    IS_VISION_AVAILABLE_BIT, KICK_POWER, LINEAR_VELOCITY_LIMIT_HIGH, MODE_POLAR_VELOCITY,
    MODE_POSITION_TARGET, PACKET_SIZE, SLOT_SIZE, SLOTS, STOP_EMERGENCY_BIT,
    TARGET_GLOBAL_POS_X_HIGH, TARGET_GLOBAL_POS_Y_HIGH, TARGET_GLOBAL_THETA_HIGH,
    TERMINAL_VELOCITY_HIGH, VISION_GLOBAL_THETA_HIGH, VISION_GLOBAL_X_HIGH, VISION_GLOBAL_Y_HIGH,
    PATH_VALID_BIT, SEQUENCE_VALID_BIT, DIAG_PACKET_SIZE, DIAG_FLAG_PATH_REJECTED, DIAG_FLAG_PATH_ACTIVE,
    DIAG_FLAG_PASSTHROUGH, build_config_packet, build_config_packet_v3, decode_diag_packet,
    decode_two_byte, encode_two_byte)


def build_packet(robot_id, command):
    """テスト用: 送り先の機体と指令 64 B を [robot_id][指令] にまとめる。

    実際のワイヤ形式（先頭 CHECK_COUNTER、機体は受信ポートで識別）への変換は
    Cm4Sim.send_command が行う。
    """
    return bytes([robot_id]) + bytes(command)

# 既定 (12345 / 12346 / 50100) から離す
# ポートはテストごとにずらし、さらにプロセスごとにもずらす。
# 全テストで同じポートを使うと、前のテストの cm4_sim がまだ終了しきっていない
# ときに bind が EADDRINUSE で失敗し（crane 入力ソケットには意図的に
# SO_REUSEADDR を付けていない）、「起動したつもりで何も返ってこない」形で
# 散発的に落ちる。落ちたテストが残したプロセスが次の実行まで生き残る例もあった。
PORT_BASE = 20000 + (os.getpid() % 60) * 256
FEEDBACK_BASE = 40000 + (os.getpid() % 90) * 256
_port_slot = itertools.count()

# 速度指令や目標点を実位置から計算した値と比べるテスト用。機体の位置を固定して指令だけ送ると、
# 遅延補償（既定 100 ms）が指令の移動量だけ位置を先へ進めて、比べる値が変わる
NO_LATENCY_COMP = ("--latency-comp-ms", "0")



def build_command(counter, target=(1.0, 0.0), vision=(0.0, 0.0), mode=MODE_POSITION_TARGET,
                  terminal_velocity_xy=(0.0, 0.0), terminal_velocity=0.0,
                  linear_velocity_limit=3.0, stop_emergency=False, vision_available=True,
                  elapsed_ms_since_last_vision=0, kick_power=0, dribble_power=0, enable_chip=False):
    d = bytearray(CMD_SIZE)
    d[CHECK_COUNTER] = counter & 0xFF
    d[VISION_GLOBAL_X_HIGH:VISION_GLOBAL_X_HIGH + 2] = encode_two_byte(vision[0], 32.767)
    d[VISION_GLOBAL_Y_HIGH:VISION_GLOBAL_Y_HIGH + 2] = encode_two_byte(vision[1], 32.767)
    d[VISION_GLOBAL_THETA_HIGH:VISION_GLOBAL_THETA_HIGH + 2] = encode_two_byte(0.0, math.pi)
    d[TARGET_GLOBAL_THETA_HIGH:TARGET_GLOBAL_THETA_HIGH + 2] = encode_two_byte(0.0, math.pi)
    d[ACCELERATION_LIMIT_HIGH:ACCELERATION_LIMIT_HIGH + 2] = encode_two_byte(4.0, 32.767)
    d[LINEAR_VELOCITY_LIMIT_HIGH:LINEAR_VELOCITY_LIMIT_HIGH + 2] = encode_two_byte(linear_velocity_limit, 32.767)
    d[ANGULAR_VELOCITY_LIMIT_HIGH:ANGULAR_VELOCITY_LIMIT_HIGH + 2] = encode_two_byte(5.0, 32.767)
    # byte 20..21 は素の uint16 (big-endian)。2 バイト固定小数ではないので
    # ゼロ埋めが正しく 0 (= 最新) になる。
    d[ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH] = (elapsed_ms_since_last_vision >> 8) & 0xFF
    d[ELAPSED_TIME_MS_SINCE_LAST_VISION_HIGH + 1] = elapsed_ms_since_last_vision & 0xFF
    d[KICK_POWER] = kick_power
    d[DRIBBLE_POWER] = dribble_power
    d[FLAGS] = (((1 << IS_VISION_AVAILABLE_BIT) if vision_available else 0x00)
                | ((1 << STOP_EMERGENCY_BIT) if stop_emergency else 0)
                | ((1 << ENABLE_CHIP_BIT) if enable_chip else 0))
    d[CONTROL_MODE] = mode
    d[CONTROL_MODE_ARGS:CONTROL_MODE_ARGS + 2] = encode_two_byte(terminal_velocity_xy[0], 32.767)
    d[CONTROL_MODE_ARGS + 2:CONTROL_MODE_ARGS + 4] = encode_two_byte(terminal_velocity_xy[1], 32.767)
    d[TARGET_GLOBAL_POS_X_HIGH:TARGET_GLOBAL_POS_X_HIGH + 2] = encode_two_byte(target[0], 32.767)
    d[TARGET_GLOBAL_POS_Y_HIGH:TARGET_GLOBAL_POS_Y_HIGH + 2] = encode_two_byte(target[1], 32.767)
    d[TERMINAL_VELOCITY_HIGH:TERMINAL_VELOCITY_HIGH + 2] = encode_two_byte(terminal_velocity, 32.767)
    return bytes(d)


def build_feedback(robot_id, counter, x, y):
    """simulator-cli の ibisBuildFeedbackPacket と同じバイト配置。

    framework PR #4 (2026-09-13 マージ) で実機フォーマットに揃ったので、
    byte 2 は定数 10、byte 14 は tx_cycle_count、byte 60..63 は 0 である。
    robot_id は宛先ポートの選択にだけ使い、パケットには載らない。
    明示的に legacy 入力を選んだ cm4_sim は byte 44..51 を位置として読む。
    """
    d = bytearray(FEEDBACK_SIZE)
    d[0], d[1] = FEEDBACK_SYNC
    d[2] = 10                            # 定数。チェックサムではない
    d[3] = counter & 0xFF                # 実機は指令の check_counter の反射、sim は自走
    struct.pack_into("<f", d, 4, 0.0)    # imu_yaw_deg [deg] (制御では使わない)
    d[14] = counter & 0xFF               # tx_cycle_count
    struct.pack_into("<f", d, FEEDBACK_POS_X_OFFSET, x)
    struct.pack_into("<f", d, FEEDBACK_POS_Y_OFFSET, y)
    struct.pack_into("<f", d, 52, 0.0)   # 速度
    struct.pack_into("<f", d, 56, 0.0)
    return bytes(d)


def slot_of(packet, robot_id):
    off = robot_id * SLOT_SIZE
    return packet[off], packet[off + 1:off + 1 + CMD_SIZE]


# 起動した cm4_sim を必ず後始末するための登録簿。テストが finally へ到達せずに
# 落ちたとき、残ったプロセスが次のテスト・次の実行のポートを塞いでしまう。
_live_sims = []


class Cm4Sim:
    """cm4_sim.out を起動し、crane 側と simulator-cli 側の両方を演じるヘルパ。"""

    def __init__(self, robot_ids="0", extra_args=(), out_port=None, in_port_base=None,
                 feedback_base=None, relay=False, config_port=None):
        slot = next(_port_slot) % 16
        in_port_base = PORT_BASE + slot * 16 if in_port_base is None else in_port_base
        out_port = PORT_BASE + slot * 16 + 11 if out_port is None else out_port
        config_port = PORT_BASE + slot * 16 + 12 if config_port is None else config_port
        feedback_base = FEEDBACK_BASE + slot * 16 if feedback_base is None else feedback_base
        # feedback 購読パケットを受けるポート (機体別に +id)。既定の 12360 を塞がないよう slot でずらす。
        self.subscribe_port_base = 51500 + slot * 16
        self.diag_port_base = 51300 + slot * 16
        _live_sims.append(self)
        self.in_port_base = in_port_base
        self.config_port = config_port
        self.feedback_base = feedback_base
        # simulator-cli 役: cm4_sim の出力を受ける
        self.out_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.out_rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.out_rx.bind(("127.0.0.1", out_port))
        # crane 役 / feedback 送出役
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # テストでは送出レートを落とす。既定の 1kHz は 715KB/s になり、
        # 受信側のドレインが生成に追いつかず終わらなくなる。
        args = [str(BINARY),
                "--rate-hz", "100",
                "--robot-ids", robot_ids,
                "--in-port-base", str(in_port_base),
                "--out-addr", "127.0.0.1", "--out-port", str(out_port),
                "--feedback-port-base", str(feedback_base),
                "--simulator-feedback-format", "legacy",
                "--config-port", str(config_port),
                "--diag-port-base", str(self.diag_port_base),
                "--subscribe-port-base", str(self.subscribe_port_base),
                *(() if relay else ("--no-feedback-relay",)),  # 既定ではテストで再配信しない
                *extra_args]
        self.log_path = Path(tempfile.mkdtemp(prefix="cm4-sim-")) / "cm4_sim.log"
        self.log = open(self.log_path, "w+")
        self.proc = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT)
        self._wait_until_running()

    def _wait_until_running(self, deadline_s=5.0):
        """最初の出力データグラムが届くまで待つ。

        固定 sleep だと、遅いときは足りず速いときは待ちすぎる。cm4_sim は起動
        直後から毎周期 715B を出すので、それを 1 つ受けられた時点で bind と
        制御ループの稼働が同時に証明される（起動バナーを見るより強い）。
        """
        self.out_rx.settimeout(0.05)
        end = time.monotonic() + deadline_s
        while time.monotonic() < end:
            # 起動失敗を「出力が来ない」ではなく終了コードで検出する。
            if self.proc.poll() is not None:
                self.log.flush()
                self.log.seek(0)
                raise RuntimeError("cm4_sim.out が起動直後に終了しました:\n" + self.log.read())
            try:
                if len(self.out_rx.recv(2048)) == PACKET_SIZE:
                    return
            except socket.timeout:
                continue
        raise RuntimeError(f"cm4_sim.out が {deadline_s}s 以内に出力を始めませんでした")

    def send_command(self, packet):
        robot_id = packet[0] if len(packet) > 0 else 0
        payload = packet
        if len(packet) == SLOT_SIZE:
            # 新形式は受信ポート番号で機体を識別し、先頭バイトに CHECK_COUNTER を置く。
            payload = bytes([packet[1 + CHECK_COUNTER]]) + packet[1:]
        self.tx.sendto(payload, ("127.0.0.1", self.in_port_base + robot_id))

    def send_config(self, kp, decel, tolerance, robot_id=0xFF, ki=0.0, kd=0.0):
        self.tx.sendto(build_config_packet(kp, decel, tolerance, robot_id, ki, kd), ("127.0.0.1", self.config_port))


    def send_feedback(self, robot_id, counter, x, y):
        self.tx.sendto(build_feedback(robot_id, counter, x, y),
                       ("127.0.0.1", self.feedback_base + robot_id))

    def recv_output(self, timeout=2.0):
        self.out_rx.settimeout(timeout)
        try:
            data = self.out_rx.recv(2048)
        except socket.timeout:
            return None
        return data if len(data) == PACKET_SIZE else None

    def recv_latest_output(self, timeout=2.0, max_drain=500):
        """バッファに溜まっている中で最も新しい出力を返す。

        cm4_sim は制御周期ごとに送るので、recv() が返すのは「最も古い」パケット。
        タイムアウト経過後の状態を見たいときはこちらを使う。
        ドレインは必ず回数で打ち切る（時間だけで切ると生成に追いつけず終わらない）。
        """
        latest = self.recv_output(timeout)
        if latest is None:
            return None
        self.out_rx.settimeout(0.005)
        for _ in range(max_drain):
            try:
                data = self.out_rx.recv(2048)
            except socket.timeout:
                break
            if len(data) == PACKET_SIZE:
                latest = data
        return latest

    def drain_output(self, max_drain=2000):
        self.out_rx.settimeout(0.005)
        for _ in range(max_drain):
            try:
                self.out_rx.recv(2048)
            except socket.timeout:
                return

    def close(self):
        if self in _live_sims:
            _live_sims.remove(self)
        if self.proc.poll() is None:
            self.proc.terminate()
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
        self.out_rx.close()
        self.tx.close()
        if not self.log.closed:
            self.log.flush()
            self.log.seek(0)
            self.output = self.log.read()
            self.log.close()


@unittest.skipUnless(BINARY.exists(), f"{BINARY} が無い。先に ./cm4/build.sh を実行すること")
class Cm4SimSmokeTest(unittest.TestCase):
    def tearDown(self):
        # finally へ到達せずに落ちたテストの cm4_sim を確実に始末する。
        while _live_sims:
            sim = _live_sims[-1]
            try:
                sim.close()
            except Exception:
                pass
            if sim in _live_sims:
                _live_sims.remove(sim)


    def test_rejects_invalid_body_compensation_options(self):
        """機体座標の補正の引数が不正なら、理由を出して起動しないこと。"""
        for option, value in (("--body-map", "1,0,0"), ("--body-map", "2,0,0,2"),
                              ("--latency-comp-body-ms", "100"), ("--latency-comp-body-ms", "100,900")):
            with self.subTest(option=option, value=value):
                proc = subprocess.run([str(BINARY), option, value], capture_output=True, text=True, timeout=10)
                self.assertNotEqual(proc.returncode, 0)
                self.assertIn(option, proc.stdout + proc.stderr)

    def test_mode4_in_mode3_out(self):
        """mode 4 を受けて mode 3 を出し、CHECK_COUNTER が毎回変化すること。"""
        sim = Cm4Sim(robot_ids="0")
        try:
            # cm4_sim は起動直後から制御周期ごとに送り続けるので、最初の数個は
            # crane コマンド未受信の空スロット。まず 1 つ流し込んで排水する。
            sim.send_command(build_packet(0, build_command(1, target=(1.0, 0.0))))
            sim.send_feedback(0, 1, 0.0, 0.0)
            time.sleep(0.1)
            sim.drain_output()

            counters = []
            for i in range(2, 32):
                sim.send_command(build_packet(0, build_command(i, target=(1.0, 0.0))))
                sim.send_feedback(0, i, 0.0, 0.0)
                time.sleep(0.03)
                out = sim.recv_latest_output()
                self.assertIsNotNone(out, "715 バイトの出力が来ない")
                robot_id, cmd = slot_of(out, 0)
                self.assertEqual(robot_id, 0)
                self.assertEqual(cmd[CONTROL_MODE], MODE_POLAR_VELOCITY,
                                 "出力の control_mode は 3 でなければならない")
                counters.append(cmd[CHECK_COUNTER])

            # simulator-cli は前回と同じ check_counter のスロットを丸ごと無視する
            for a, b in zip(counters, counters[1:]):
                self.assertNotEqual(a, b, "CHECK_COUNTER が連続で同じ値になっている")
        finally:
            sim.close()

    def test_unhandled_slots_are_empty(self):
        """担当しないスロットは robot_id=0xFF + コマンド 64B ゼロ。"""
        sim = Cm4Sim(robot_ids="0,3")
        try:
            for i in range(1, 6):
                sim.send_command(build_packet(0, build_command(i)))
                sim.send_command(build_packet(3, build_command(i)))
                sim.send_feedback(0, i, 0.0, 0.0)
                sim.send_feedback(3, i, 0.0, 0.0)
                time.sleep(0.02)
            sim.drain_output()
            sim.send_command(build_packet(0, build_command(50)))
            time.sleep(0.05)
            out = sim.recv_latest_output()
            self.assertIsNotNone(out)

            for slot in range(SLOTS):
                robot_id, cmd = slot_of(out, slot)
                if slot in (0, 3):
                    self.assertEqual(robot_id, slot, f"担当スロット {slot} の robot_id")
                    self.assertNotEqual(cmd, bytes(CMD_SIZE), f"担当スロット {slot} が空")
                else:
                    self.assertEqual(robot_id, 0xFF, f"担当外スロット {slot} の robot_id は 0xFF")
                    self.assertEqual(cmd, bytes(CMD_SIZE), f"担当外スロット {slot} はゼロ埋め")
        finally:
            sim.close()

    def test_input_requires_one_robot_command(self):
        """入力は65バイト固定で、715バイトやCHECK_COUNTER不一致を採用しない。"""
        sim = Cm4Sim(robot_ids="0")
        try:
            sim.send_command(bytes(PACKET_SIZE))
            sim.send_command(bytes(66))
            sim.send_command(build_packet(1, build_command(1)))
            # 先頭バイトが CHECK_COUNTER と一致しないデータグラムは捨てる。
            bad_header = bytearray(build_packet(0, build_command(5)))
            bad_header[0] = 6
            sim.tx.sendto(bytes(bad_header), ("127.0.0.1", sim.in_port_base + 0))
            time.sleep(0.05)
            out = sim.recv_latest_output()
            self.assertIsNotNone(out)
            robot_id, cmd = slot_of(out, 0)
            self.assertEqual(robot_id, 0xFF)
            self.assertEqual(cmd, bytes(CMD_SIZE))
        finally:
            sim.close()

    def test_vision_echoes_feedback_position(self):
        """出力の VISION_GLOBAL_X/Y が feedback 由来の実位置になること。

        simulator-cli はこの値を実位置と 0.5m 以内で照合してチーム判定するので、
        crane 由来の古い値を流すと劣化注入時にコマンドが全部捨てられる。
        """
        sim = Cm4Sim(robot_ids="0")
        try:
            fb_x, fb_y = 1.25, -0.75
            crane_vision = (-2.0, 2.0)  # わざと feedback と離す
            for i in range(1, 20):
                sim.send_command(build_packet(0, build_command(i, target=(2.0, 0.0), vision=crane_vision)))
                sim.send_feedback(0, i, fb_x, fb_y)
                time.sleep(0.01)
            sim.drain_output()
            out = sim.recv_latest_output()
            self.assertIsNotNone(out)
            _, cmd = slot_of(out, 0)
            self.assertAlmostEqual(decode_two_byte(cmd, VISION_GLOBAL_X_HIGH, 32.767), fb_x, delta=2e-3)
            self.assertAlmostEqual(decode_two_byte(cmd, VISION_GLOBAL_Y_HIGH, 32.767), fb_y, delta=2e-3)
        finally:
            sim.close()

    def _steady_state_speed(self, sim, target_x=0.1, first_counter=1):
        """目標まで target_x の定常状態で出力される速度指令 r を返す。

        e = 0.1 のとき制動エンベロープは sqrt(2*decel*e) = 0.77 m/s なので、
        kp を 2 -> 4 に変えても (0.2 -> 0.4) クランプに当たらない。
        ゲインの変化がそのまま r に出る領域を選んである。
        """
        for i in range(first_counter, first_counter + 12):
            sim.send_command(build_packet(0, build_command(i, target=(target_x, 0.0))))
            sim.send_feedback(0, i, 0.0, 0.0)
            time.sleep(0.01)
        sim.drain_output()
        sim.send_command(build_packet(0, build_command(first_counter + 20, target=(target_x, 0.0))))
        sim.send_feedback(0, first_counter + 20, 0.0, 0.0)
        time.sleep(0.05)
        out = sim.recv_latest_output()
        self.assertIsNotNone(out, "715 バイトの出力が来ない")
        _, cmd = slot_of(out, 0)
        self.assertEqual(cmd[CONTROL_MODE], MODE_POLAR_VELOCITY)
        return decode_two_byte(cmd, CONTROL_MODE_ARGS, 32.767)

    def test_config_packet_updates_gain_while_running(self):
        """crane からの設定パケットで位置制御ゲインが稼働中に変わること。

        再起動を挟まずに変わることがこの機能の要件なので、同じプロセスで
        変更前後の速度指令を比べる。
        """
        sim = Cm4Sim(robot_ids="0", extra_args=NO_LATENCY_COMP)
        try:
            self.assertAlmostEqual(self._steady_state_speed(sim), 0.2, delta=5e-3,
                                   msg="既定ゲイン kp=2.0 での速度指令")
            sim.send_config(kp=4.0, decel=3.0, tolerance=0.01)
            time.sleep(0.05)
            self.assertAlmostEqual(self._steady_state_speed(sim, first_counter=40), 0.4, delta=5e-3,
                                   msg="kp=4.0 を適用したあとの速度指令")
            # 他機宛は取り込まない。担当 ID の判定だけが実機 (1 台) と
            # cm4_sim (N 台) で分岐するので、ここで押さえておく。
            sim.send_config(kp=8.0, decel=3.0, tolerance=0.01, robot_id=1)
            time.sleep(0.05)
            self.assertAlmostEqual(self._steady_state_speed(sim, first_counter=80), 0.4, delta=5e-3,
                                   msg="担当外 ID 宛の設定は無視すること")
        finally:
            sim.close()

    def test_legacy_config_packet_is_rejected(self):
        """旧フォーマット (20 バイト・version 1) は受理しないこと。

        中途半端に受理すると「kp だけ効いて ki/kd が効いていない機体」が黙って
        混ざる。拒否してログに出すほうが現地で追える。
        """
        sim = Cm4Sim(robot_ids="0", extra_args=NO_LATENCY_COMP)
        try:
            legacy = struct.pack("<4sBBHfff", b"OC4C", 1, 0xFF, 0, 4.0, 3.0, 0.01)
            sim.tx.sendto(legacy, ("127.0.0.1", sim.config_port))
            time.sleep(0.05)
            self.assertAlmostEqual(self._steady_state_speed(sim), 0.2, delta=5e-3,
                                   msg="旧フォーマットは適用されず既定ゲインのままであること")
        finally:
            sim.close()
            self.assertIn("WrongSize", sim.output)

    def test_out_of_range_pid_gain_is_rejected(self):
        """範囲外の ki/kd もクランプせずデータグラムごと捨てること。"""
        sim = Cm4Sim(robot_ids="0", extra_args=NO_LATENCY_COMP)
        try:
            sim.send_config(kp=4.0, decel=3.0, tolerance=0.01, ki=1000.0)
            time.sleep(0.05)
            self.assertAlmostEqual(self._steady_state_speed(sim), 0.2, delta=5e-3,
                                   msg="ki が範囲外なら kp も含めて適用しないこと")
        finally:
            sim.close()
            self.assertIn("OutOfRange", sim.output)

    def test_out_of_range_config_is_rejected(self):
        """範囲外のゲインはクランプせずデータグラムごと捨てること。

        黙ってクランプすると crane 側の表示と実機の実効値が食い違ったまま
        気付けない。捨てたうえで拒否ログを出す方を選んでいる。
        """
        sim = Cm4Sim(robot_ids="0", extra_args=NO_LATENCY_COMP)
        try:
            sim.send_config(kp=1000.0, decel=3.0, tolerance=0.01)
            time.sleep(0.05)
            self.assertAlmostEqual(self._steady_state_speed(sim), 0.2, delta=5e-3,
                                   msg="範囲外の設定は無視され既定ゲインのままであること")
        finally:
            sim.close()
            self.assertIn("OutOfRange", sim.output)

    def test_crane_silence_stops_the_robot(self):
        """crane 無通信で速度指令がゼロになり STOP_EMERGENCY が立つこと（検収条件 4）。"""
        sim = Cm4Sim(robot_ids="0", extra_args=["--command-timeout-ms", "100"])
        try:
            # まず動いている状態を作る。
            # recv_output は「最も古い」パケットを返すので、起動直後の空スロットを
            # 見てしまう。最新を見る recv_latest_output を使う。
            moving = False
            for i in range(1, 40):
                sim.send_command(build_packet(0, build_command(i, target=(2.0, 0.0))))
                sim.send_feedback(0, i, 0.0, 0.0)
                time.sleep(0.02)
                out = sim.recv_latest_output(timeout=0.5)
                if out:
                    _, cmd = slot_of(out, 0)
                    if decode_two_byte(cmd, CONTROL_MODE_ARGS, 32.767) > 0.1:
                        moving = True
            self.assertTrue(moving, "crane 通信中に速度指令が出ていない（制御が動いていない）")

            # crane を止める。feedback は流し続ける（crane 断だけを切り分けるため）
            deadline = time.time() + 1.0
            counter = 100
            while time.time() < deadline:
                sim.send_feedback(0, counter, 0.0, 0.0)
                counter += 1
                time.sleep(0.01)
            sim.drain_output()
            sim.send_feedback(0, counter, 0.0, 0.0)
            time.sleep(0.05)

            out = sim.recv_latest_output()
            self.assertIsNotNone(out)
            _, cmd = slot_of(out, 0)
            r = decode_two_byte(cmd, CONTROL_MODE_ARGS, 32.767)
            self.assertAlmostEqual(r, 0.0, delta=2e-3, msg="crane 無通信後も速度指令が出ている")
            self.assertTrue(cmd[FLAGS] & (1 << STOP_EMERGENCY_BIT), "STOP_EMERGENCY が立っていない")
        finally:
            sim.close()

    def test_feedback_silence_stops_the_robot(self):
        """feedback 途絶でも速度指令がゼロになること（位置信号が無ければ閉じられない）。"""
        sim = Cm4Sim(robot_ids="0", extra_args=["--feedback-timeout-ms", "100"])
        try:
            deadline = time.time() + 0.8
            counter = 1
            while time.time() < deadline:
                sim.send_command(build_packet(0, build_command(counter, target=(2.0, 0.0))))
                counter += 1
                time.sleep(0.01)
            sim.drain_output()
            out = sim.recv_latest_output()
            self.assertIsNotNone(out)
            _, cmd = slot_of(out, 0)
            self.assertAlmostEqual(decode_two_byte(cmd, CONTROL_MODE_ARGS, 32.767), 0.0, delta=2e-3)
        finally:
            sim.close()

    @staticmethod
    def _subscribe_packet(ttl_s):
        body = bytes([1, ttl_s, 0])
        crc = 0
        for b in body:
            crc ^= b
            for _ in range(8):
                crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
        return bytes([0xAB, 0x5B, crc]) + body

    def _recv_relayed(self, sim, rx, start=1, tries=40):
        for i in range(start, start + tries):
            sim.send_feedback(0, i, 0.5, -0.25)
            rx.settimeout(0.1)
            try:
                return rx.recv(256)
            except socket.timeout:
                continue
        return None

    def test_feedback_is_relayed_to_subscriber_by_unicast(self):
        """購読パケットを送った相手の ip:port へ feedback が unicast で届くこと。

        実機の robot_feedback.out と同じ契約 (specs/common/feedback_subscription.md)。
        購読パケットの送信元ソケットがそのまま返送先になる。購読前は届かない。
        """
        sim = Cm4Sim(robot_ids="0", relay=True)
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(("127.0.0.1", 0))
        try:
            # 購読前は何も来ない
            self.assertIsNone(self._recv_relayed(sim, rx, tries=5), "購読前に feedback が届いた")
            rx.sendto(self._subscribe_packet(5), ("127.0.0.1", sim.subscribe_port_base + 0))
            got = self._recv_relayed(sim, rx, start=10)
            self.assertIsNotNone(got, "unicast 再配信を受信できない")
            self.assertEqual(len(got), FEEDBACK_SIZE)
            self.assertEqual((got[0], got[1]), (0xAB, 0xEA))
            self.assertAlmostEqual(struct.unpack_from("<f", got, 112)[0], 0.5, delta=1e-6)
            self.assertAlmostEqual(struct.unpack_from("<f", got, 116)[0], -0.25, delta=1e-6)
            # 不正 CRC の購読は無視され、ttl 0 で解除できる
            rx.sendto(self._subscribe_packet(0), ("127.0.0.1", sim.subscribe_port_base + 0))
            time.sleep(0.2)
            while True:  # 解除前に積まれた分を捨てる
                rx.settimeout(0.05)
                try:
                    rx.recv(256)
                except socket.timeout:
                    break
            self.assertIsNone(self._recv_relayed(sim, rx, start=100, tries=5), "解除後も feedback が届く")
        finally:
            sim.close()
            rx.close()

    def test_subscription_expires_after_ttl(self):
        """更新が無ければ ttl 後に配信が止まること。"""
        sim = Cm4Sim(robot_ids="0", relay=True)
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(("127.0.0.1", 0))
        try:
            rx.sendto(self._subscribe_packet(1), ("127.0.0.1", sim.subscribe_port_base + 0))
            self.assertIsNotNone(self._recv_relayed(sim, rx), "購読直後に届かない")
            time.sleep(1.3)
            while True:
                rx.settimeout(0.05)
                try:
                    rx.recv(256)
                except socket.timeout:
                    break
            self.assertIsNone(self._recv_relayed(sim, rx, start=200, tries=5), "期限切れ後も feedback が届く")
        finally:
            sim.close()
            rx.close()

    def test_unset_terminal_velocity_does_not_send_the_robot_off_field(self):
        """mode 4 の終端速度が未設定でも、目標と無関係な方向へ走り出さないこと。

        2 バイト固定小数 (range 32.767) の未設定フィールドは 0.0 ではなく -32.767 として
        復号される。encode が 0.0 を 0x7FFF へ写すためで、memset でゼロ埋めしたつもりの
        フィールドが最大級の負値になる。実チェーンで crane 役が ARGS 24..27 を書き忘れた
        結果、feedforward が (-32.767, -32.767) になってロボットが場外まで走った。
        """
        sim = Cm4Sim(robot_ids="0")
        try:
            # ARGS 24..27 と TERMINAL_VELOCITY 36..37 をゼロバイトのままにする。
            command = bytearray(build_command(1, target=(2.8, -1.8), linear_velocity_limit=2.0))
            command[CONTROL_MODE_ARGS:CONTROL_MODE_ARGS + 4] = bytes(4)
            command[TERMINAL_VELOCITY_HIGH:TERMINAL_VELOCITY_HIGH + 2] = bytes(2)
            command = bytes(command)
            self.assertAlmostEqual(decode_two_byte(command, CONTROL_MODE_ARGS, 32.767), -32.767, delta=1e-3,
                                   msg="前提: ゼロバイトは -32.767 として復号される")

            got = None
            for _ in range(40):
                sim.send_command(build_packet(0, command))
                sim.send_feedback(0, 1, 4.3, -2.8)
                time.sleep(0.02)
                out = sim.recv_latest_output(timeout=0.5)
                if out is None:
                    continue
                _, cmd = slot_of(out, 0)
                if cmd != bytes(CMD_SIZE) and cmd[FLAGS] & (1 << STOP_EMERGENCY_BIT) == 0:
                    got = cmd
                    break
            self.assertIsNotNone(got, "終端速度が未設定でも制御は続けるはず（止めるのは行き過ぎ）")

            theta = decode_two_byte(got, CONTROL_MODE_ARGS + 2, 32.767)
            expected = math.atan2(-1.8 - (-2.8), 2.8 - 4.3)  # 目標方向 2.5536 rad
            self.assertAlmostEqual(theta, expected, delta=0.02,
                                   msg="終端速度を無視せず、目標と無関係な方向を向いている")
            r = decode_two_byte(got, CONTROL_MODE_ARGS, 32.767)
            self.assertLessEqual(r, 2.0 + 2e-3, "linear_velocity_limit を超えている")
        finally:
            sim.close()

    def test_unset_target_position_stops_the_robot(self):
        """mode 4 の目標位置が未設定なら止まること。位置には安全な代替値が無い。"""
        sim = Cm4Sim(robot_ids="0")
        try:
            command = bytearray(build_command(1, target=(0.0, 0.0), linear_velocity_limit=2.0))
            command[TARGET_GLOBAL_POS_X_HIGH:TARGET_GLOBAL_POS_X_HIGH + 4] = bytes(4)
            command = bytes(command)
            got = None
            for _ in range(40):
                sim.send_command(build_packet(0, command))
                sim.send_feedback(0, 1, 0.0, 0.0)
                time.sleep(0.02)
                out = sim.recv_latest_output(timeout=0.5)
                if out is None:
                    continue
                _, cmd = slot_of(out, 0)
                if cmd != bytes(CMD_SIZE):
                    got = cmd
                    break
            self.assertIsNotNone(got)
            self.assertAlmostEqual(decode_two_byte(got, CONTROL_MODE_ARGS, 32.767), 0.0, delta=2e-3)
            self.assertTrue(got[FLAGS] & (1 << STOP_EMERGENCY_BIT))
        finally:
            sim.close()

    def test_vision_unavailable_stops_the_robot(self):
        """crane が見失っている間は止めること。

        simulator-cli はこのビットを復号するだけで何もしない
        (src/simulator/ibis_protocol.h:145) 一方、実機 G474 は同じ条件で
        ホイールを止める (state_func.c:314)。CM4 で止めることで両者が揃う。
        """
        sim = Cm4Sim(robot_ids="0")
        try:
            command = build_command(1, target=(3.0, 0.0), linear_velocity_limit=2.0, vision_available=False)
            got = None
            for _ in range(40):
                sim.send_command(build_packet(0, command))
                sim.send_feedback(0, 1, 0.0, 0.0)
                time.sleep(0.02)
                out = sim.recv_latest_output(timeout=0.5)
                if out is None:
                    continue
                _, cmd = slot_of(out, 0)
                if cmd != bytes(CMD_SIZE):
                    got = cmd
                    break
            self.assertIsNotNone(got)
            self.assertEqual(got[CONTROL_MODE], MODE_POLAR_VELOCITY)
            self.assertAlmostEqual(decode_two_byte(got, CONTROL_MODE_ARGS, 32.767), 0.0, delta=2e-3)
            self.assertTrue(got[FLAGS] & (1 << STOP_EMERGENCY_BIT))
        finally:
            sim.close()

    def test_stale_vision_stops_the_robot(self):
        """vision が古すぎるときは is_vision_available が立っていても止めること。

        crane は world model からロボットを引けないとき例外経路に入り、
        elapsed に fail-safe 値を詰める (65535 を検討中)。その値が
        is_vision_available = true と同時に来ても止まることを固定する。
        実機 G474 の state_func.c:314 は OR なので同じ挙動になる。
        """
        sim = Cm4Sim(robot_ids="0")
        try:
            command = build_command(1, target=(3.0, 0.0), linear_velocity_limit=2.0,
                                    vision_available=True, elapsed_ms_since_last_vision=65535)
            got = None
            for _ in range(40):
                sim.send_command(build_packet(0, command))
                sim.send_feedback(0, 1, 0.0, 0.0)
                time.sleep(0.02)
                out = sim.recv_latest_output(timeout=0.5)
                if out is None:
                    continue
                _, cmd = slot_of(out, 0)
                if cmd != bytes(CMD_SIZE):
                    got = cmd
                    break
            self.assertIsNotNone(got)
            self.assertEqual(got[CONTROL_MODE], MODE_POLAR_VELOCITY)
            self.assertAlmostEqual(decode_two_byte(got, CONTROL_MODE_ARGS, 32.767), 0.0, delta=2e-3)
            self.assertTrue(got[FLAGS] & (1 << STOP_EMERGENCY_BIT))
        finally:
            sim.close()

    def test_mode3_is_forwarded_without_position_control(self):
        """mode 3 は位置制御せずそのまま転送すること（旧構成。A/B 比較の基準側）。

        crane 由来の check_counter も触らない。simulator-cli は同じ check_counter を
        無視するので、結果として「crane のレートでコマンドが適用される」という
        旧構成そのものの挙動になる。
        """
        sim = Cm4Sim(robot_ids="0")
        try:
            command = build_command(7, mode=MODE_POLAR_VELOCITY,
                                    terminal_velocity_xy=(1.25, -0.5), target=(9.0, 9.0))
            got = None
            for _ in range(40):
                sim.send_command(build_packet(0, command))
                sim.send_feedback(0, 1, 0.0, 0.0)
                time.sleep(0.02)
                out = sim.recv_latest_output(timeout=0.5)
                if out is None:
                    continue
                _, cmd = slot_of(out, 0)
                if cmd != bytes(CMD_SIZE):
                    got = cmd
                    break
            self.assertIsNotNone(got, "mode 3 の出力が出ていない")
            self.assertEqual(got[CONTROL_MODE], MODE_POLAR_VELOCITY)
            self.assertEqual(got[CHECK_COUNTER], 7, "素通しでは crane の check_counter を変えない")
            # mode 3 args は位置制御の出力で上書きされず、受信値のまま。
            self.assertAlmostEqual(decode_two_byte(got, CONTROL_MODE_ARGS, 32.767), 1.25, delta=2e-3)
            self.assertAlmostEqual(decode_two_byte(got, CONTROL_MODE_ARGS + 2, 32.767), -0.5, delta=2e-3)
            # 目標位置 (9,9) に対して位置制御が走っていたら r は 0 のままではない。
            self.assertEqual(bytes(got[28:32]), command[28:32], "予約領域まで素通しする")
        finally:
            sim.close()

    def test_mode3_passthrough_stops_when_crane_goes_silent(self):
        """素通し経路でも crane 断で止まること。

        旧構成では G474 の connected_ai タイムアウトが拾って止めるが、
        simulator-cli はそれを模擬しない。代行しないと A/B 比較の基準側だけが
        crane 断で走り続けてしまう。
        """
        sim = Cm4Sim(robot_ids="0", extra_args=["--command-timeout-ms", "100"])
        try:
            # キック/ドリブル/チップを立てておく。安全停止でこれらが落ちることを
            # 検査するため（素通し経路だけ ENABLE_CHIP のクリアが漏れていた）。
            command = build_command(7, mode=MODE_POLAR_VELOCITY, terminal_velocity_xy=(1.25, 0.0),
                                    kick_power=200, dribble_power=100, enable_chip=True)
            for _ in range(20):
                sim.send_command(build_packet(0, command))
                sim.send_feedback(0, 1, 0.0, 0.0)
                time.sleep(0.02)
            time.sleep(0.4)  # crane を止める
            sim.drain_output()
            time.sleep(0.05)
            out = sim.recv_latest_output()
            self.assertIsNotNone(out)
            _, cmd = slot_of(out, 0)
            self.assertEqual(cmd[CONTROL_MODE], MODE_POLAR_VELOCITY)
            self.assertAlmostEqual(decode_two_byte(cmd, CONTROL_MODE_ARGS, 32.767), 0.0, delta=2e-3)
            self.assertTrue(cmd[FLAGS] & (1 << STOP_EMERGENCY_BIT))
            # 古いキック指令を撃ち続けない。位置制御経路と同じ扱いにすること。
            self.assertEqual(cmd[KICK_POWER], 0, "crane 断で古いキック指令が残っている")
            self.assertEqual(cmd[DRIBBLE_POWER], 0)
            self.assertFalse(cmd[FLAGS] & (1 << ENABLE_CHIP_BIT), "crane 断で ENABLE_CHIP が落ちていない")
        finally:
            sim.close()

    def _run_degraded(self, seed, packets=60):
        """劣化注入を有効にして crane パケットを N 個投げ、終了時の要約と
        出力に現れた目標位置の集合を返す。

        要約行 (rx-degrader: ...) は seed と受信パケット数だけで決まるので、
        実時間のサンプリングに依存せず決定論的に比較できる。ロスのコイン投げと
        遅延・ジッタの抽選の両方がハッシュに入る。
        """
        sim = Cm4Sim(robot_ids="0",
                     extra_args=["--rx-delay-ms", "20", "--rx-jitter-ms", "10",
                                 "--rx-loss-rate", "0.3", "--seed", str(seed)])
        targets = set()
        try:
            for i in range(1, packets + 1):
                target_x = 0.05 * i  # コマンドごとに一意な目印
                sim.send_command(build_packet(0, build_command(i, target=(target_x, 0.0))))
                sim.send_feedback(0, i, 0.0, 0.0)
                time.sleep(0.02)
                sim.out_rx.settimeout(0.005)
                for _ in range(200):  # 必ず回数で打ち切る
                    try:
                        out = sim.out_rx.recv(2048)
                    except socket.timeout:
                        break
                    if len(out) != PACKET_SIZE:
                        continue
                    _, cmd = slot_of(out, 0)
                    if cmd == bytes(CMD_SIZE):
                        continue
                    targets.add(round(decode_two_byte(cmd, TARGET_GLOBAL_POS_X_HIGH, 32.767), 3))
        finally:
            sim.close()

        summary = None
        for line in sim.output.splitlines():
            if line.startswith("rx-degrader:"):
                summary = line
        self.assertIsNotNone(summary, f"cm4_sim が劣化注入の要約を出していない:\n{sim.output}")
        # 決定列は「受信した順番」で駆動されるので、受信数が送信数と食い違えば
        # seed が同じでもハッシュはずれる。再現性の検証はここが前提になる。
        pushed = int(summary.split("pushed=")[1].split()[0])
        self.assertEqual(pushed, packets,
                         f"受信パケット数が送信数と一致しない（他プロセスの混入か取りこぼし）: {summary}")
        return summary, targets

    def test_degradation_is_reproducible_with_seed(self):
        """--seed 固定で遅延・ジッタ・ロスが再現すること（検収条件 5）。"""
        summary_a, targets_a = self._run_degraded(42)
        summary_b, _ = self._run_degraded(42)
        self.assertEqual(summary_a, summary_b,
                         "同一 seed で劣化注入の決定列が一致しない（再現性が無い）")

        summary_c, _ = self._run_degraded(1234)
        self.assertNotEqual(summary_a, summary_c,
                            "異なる seed で決定列が同じ（seed が効いていない）")

        # 要約が「何もしていない」値でないこと（ロス率 0.3 なら数個は落ちる）
        dropped = int(summary_a.split("dropped=")[1].split()[0])
        pushed = int(summary_a.split("pushed=")[1].split()[0])
        self.assertGreater(pushed, 40, f"crane パケットがほとんど届いていない: {summary_a}")
        self.assertGreater(dropped, 0, f"ロス率 0.3 なのに 1 つも落ちていない: {summary_a}")
        self.assertLess(dropped, pushed, f"全部落ちている: {summary_a}")

        # 出力ストリーム側の健全性: 落ちたぶん、出力に現れる目標の種類は送った数より少ない
        self.assertGreater(len(targets_a), 5, "出力に目標が現れていない（制御経路が動いていない）")
        self.assertLess(len(targets_a), 60, "ロスしているのに全コマンドが出力に現れている")

    def test_config_v3_sequence_and_diag_packet(self):
        """設定 v3、連番欠落、診断パケット (100B, 20Hz + 変化時) が specs どおりに動くこと。"""
        sim = Cm4Sim(robot_ids="0,1")
        group0 = "224.5.20.100"
        group1 = "224.5.20.101"
        mc0 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        mc0.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        mc0.bind((group0, sim.diag_port_base))
        mc0.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                       socket.inet_aton(group0) + socket.inet_aton("127.0.0.1"))
        mc0.settimeout(0.5)

        mc1 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        mc1.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        mc1.bind((group1, sim.diag_port_base + 1))
        mc1.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                       socket.inet_aton(group1) + socket.inet_aton("127.0.0.1"))
        mc1.settimeout(0.5)
        try:
            # robot 0 宛てに v3 設定、全機宛てに範囲外 v3 設定を送る
            sim.tx.sendto(build_config_packet_v3(3.5, 4.0, 0.02, robot_id=0,
                                                 lateral_acceleration=2.4, path_deceleration=3.1, lookahead_distance=0.42),
                          ("127.0.0.1", sim.config_port))
            sim.tx.sendto(build_config_packet_v3(3.5, 4.0, 0.02, robot_id=0xFF,
                                                 lateral_acceleration=0.01),
                          ("127.0.0.1", sim.config_port))

            # robot 0 に PATH_VALID + SEQUENCE_VALID を立てて連番 10 -> 13 (2 欠落) を送る
            for seq in (10, 13):
                cmd = bytearray(build_command(seq, target=(1.5, 0.0)))
                cmd[FLAGS] |= (1 << PATH_VALID_BIT) | (1 << SEQUENCE_VALID_BIT)
                cmd[38] = 0x2A  # path_header
                struct.pack_into(">H", cmd, 61, seq)
                sim.send_command(build_packet(0, bytes(cmd)))
                sim.send_feedback(0, seq, 0.0, 0.0)
                time.sleep(0.02)

            time.sleep(0.08)
            latest0 = None
            while True:
                mc0.settimeout(0.05)
                try:
                    data = mc0.recv(256)
                    if len(data) == DIAG_PACKET_SIZE:
                        latest0 = decode_diag_packet(data)
                except socket.timeout:
                    break

            latest1 = None
            while True:
                mc1.settimeout(0.05)
                try:
                    data = mc1.recv(256)
                    if len(data) == DIAG_PACKET_SIZE:
                        latest1 = decode_diag_packet(data)
                except socket.timeout:
                    break

            self.assertIsNotNone(latest0, "robot 0 の診断パケットを受信できない")
            self.assertIsNotNone(latest1, "robot 1 の診断パケットを受信できない")
            self.assertEqual(latest0["version"], 1)
            self.assertEqual(latest0["control_mode"], MODE_POSITION_TARGET)
            self.assertEqual(latest0["path_header"], 0x2A)
            self.assertEqual(latest0["command_sequence"], 13)
            self.assertEqual(latest0["command_lost_count"], 2)
            self.assertEqual(latest0["config_accept_count"], 1)
            self.assertEqual(latest0["config_reject_count"], 1)
            self.assertEqual(latest1["config_accept_count"], 0)
            self.assertEqual(latest1["config_reject_count"], 1)
            self.assertTrue(latest0["flags"] & (1 << DIAG_FLAG_PATH_REJECTED))
            self.assertAlmostEqual(latest0["lateral_acceleration"], 2.4, delta=1e-5)
            self.assertAlmostEqual(latest0["path_deceleration"], 3.1, delta=1e-5)
            self.assertAlmostEqual(latest0["lookahead_distance"], 0.42, delta=1e-5)
        finally:
            sim.close()
            mc0.close()
            mc1.close()

    def _path_command(self, counter, vertices, end_speed, generation=1, target=(5.0, 0.0)):
        """mode 4 + PATH_VALID の指令。vertices は (x, y, 許容誤差[m]) のリスト。"""
        cmd = bytearray(build_command(counter, target=target))
        cmd[FLAGS] |= (1 << PATH_VALID_BIT)
        cmd[38] = (len(vertices) & 0x07) | ((generation & 0x1F) << 3)
        cmd[39:41] = bytes(encode_two_byte(end_speed, 32.767))
        for i, (x, y, tol) in enumerate(vertices):
            base = 41 + 5 * i
            cmd[base:base + 2] = bytes(encode_two_byte(x, 32.767))
            cmd[base + 2:base + 4] = bytes(encode_two_byte(y, 32.767))
            cmd[base + 4] = int(round(tol / 0.005))
        return bytes(cmd)

    def _latest_diag(self, sock, wait_s=0.1):
        latest = None
        end = time.time() + wait_s
        while time.time() < end:
            sock.settimeout(0.05)
            try:
                data = sock.recv(256)
                if len(data) == DIAG_PACKET_SIZE:
                    latest = decode_diag_packet(data)
            except socket.timeout:
                pass
        return latest

    def test_path_follow_uses_lookahead_point_when_enabled(self):
        """--path-follow のとき、経路の射影点から lookahead 先を目標にし、診断が path_active になること。
        無効（既定）のときは受けた指令のサブゴールをそのまま使い、path_rejected になること。"""
        for enabled in (True, False):
            sim = Cm4Sim(robot_ids="0", extra_args=NO_LATENCY_COMP + (("--path-follow",) if enabled else ()))
            group = "224.5.20.100"
            mc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            mc.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            mc.bind((group, sim.diag_port_base))
            mc.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                          socket.inet_aton(group) + socket.inet_aton("127.0.0.1"))
            try:
                for seq in range(1, 30):
                    # 機体は (0.5, 0)。経路は (0.5,0) -> (2,0)。基本指令のサブゴールは (5,0)。
                    cmd = self._path_command(seq, [(0.5, 0.0, 0.0), (2.0, 0.0, 0.0)], 0.0)
                    sim.send_command(build_packet(0, cmd))
                    sim.send_feedback(0, seq, 0.5, 0.0)
                    time.sleep(0.01)
                diag = self._latest_diag(mc)
                self.assertIsNotNone(diag)
                if enabled:
                    self.assertTrue(diag["flags"] & (1 << DIAG_FLAG_PATH_ACTIVE))
                    self.assertFalse(diag["flags"] & (1 << DIAG_FLAG_PATH_REJECTED))
                    # 射影点 0.5 から lookahead 0.3 先
                    self.assertAlmostEqual(diag["target_x"], 0.8, delta=0.02)
                    self.assertAlmostEqual(diag["path_remaining"], 1.5, delta=0.02)
                else:
                    self.assertFalse(diag["flags"] & (1 << DIAG_FLAG_PATH_ACTIVE))
                    self.assertTrue(diag["flags"] & (1 << DIAG_FLAG_PATH_REJECTED))
                    self.assertAlmostEqual(diag["target_x"], 5.0, delta=0.02)
            finally:
                sim.close()
                mc.close()

    def test_flags_bit6_bit7_masked_in_output(self):
        """simulator-cli 向け出力で FLAGS bit 6・7 と対応領域がクリアされること。"""
        sim = Cm4Sim(robot_ids="0,1")
        try:
            cmd0 = bytearray(build_command(1, target=(1.0, 0.0)))
            cmd0[FLAGS] |= (1 << PATH_VALID_BIT) | (1 << SEQUENCE_VALID_BIT)
            cmd0[38] = 0x13
            cmd0[60] = 0x77
            struct.pack_into(">H", cmd0, 61, 99)

            cmd1 = bytearray(64)
            cmd1[1] = 2
            cmd1[CONTROL_MODE] = 5
            cmd1[FLAGS] = (1 << PATH_VALID_BIT) | (1 << SEQUENCE_VALID_BIT)
            cmd1[38] = 0xAB
            cmd1[39] = 0xCD
            struct.pack_into(">H", cmd1, 61, 55)

            for _ in range(15):
                sim.send_command(build_packet(0, bytes(cmd0)))
                sim.send_command(build_packet(1, bytes(cmd1)))
                sim.send_feedback(0, 1, 0.0, 0.0)
                time.sleep(0.02)

            out = sim.recv_latest_output(timeout=0.5)
            self.assertIsNotNone(out)
            _, out0 = slot_of(out, 0)
            _, out1 = slot_of(out, 1)
            self.assertEqual(out0[FLAGS] & ((1 << PATH_VALID_BIT) | (1 << SEQUENCE_VALID_BIT)), 0)
            self.assertEqual(out0[38:63], bytes(25))
            self.assertEqual(out1[FLAGS] & ((1 << PATH_VALID_BIT) | (1 << SEQUENCE_VALID_BIT)), 0)
            self.assertEqual(out1[38:40], bytes([0xAB, 0xCD]), "mode 5 の byte 38..39 は維持される")
            self.assertEqual(out1[61:63], bytes(2))
        finally:
            sim.close()


if __name__ == "__main__":
    unittest.main()
