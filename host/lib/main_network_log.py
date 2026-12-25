"""ネットワークGUIの帰還・送信指令を通信スレッドから分離してCSVへ自動保存する。"""

from collections import deque
import csv
from datetime import datetime
import math
from pathlib import Path
from queue import Empty, Full, Queue
import struct
import threading
import time

from cm4.bridge.packet_codec import CONTROL_MODE, FLAGS, PAD_POLAR_BIT, decode_two_byte
from host.lib.feedback.packet import UDP_4WS_SYNC1

# 共通帰還と別経路で届く診断のCSV照合期限。画面と制御には適用しない。
MATCH_S = .25


PAD = "left_x left_y right_x right_y r1 l1 cross circle square triangle options up down left right".split()
COMMAND = "tx_s counter mode flags target_heading_deg speed_m_s direction_rad agility yaw_priority motion_profile corner_distance_m manual_distance strategy".split()
TX = COMMAND + "gui_mode focused pad_connected".split() + PAD + ["l2", "r2", "packet_hex"]
DIAG = (["ff_gate", "accel_ratio"]
        + [f"{key}_{i}" for key in ("steer_target_deg", "ff_ma", "pid_applied_ma") for i in range(4)]
        + ["cal_age_ms_0", "cal_age_ms_1", "steer_age_ms_0", "steer_age_ms_1"]
        + [f"target_rpm_{i}" for i in range(4)])
RX = ("rx_s machine_type cycle echo drive_code fault battery_v imu_yaw_deg yaw_rate_est_deg_s".split()
      + [f"{key}_{i}" for key in ("rpm", "steer_deg", "steer_temp_c") for i in range(4)]
      + "relative_deg ref_vx ref_vy abs_cmd_a0 abs_cmd_a1 abs_cmd_a2 abs_cmd_a3".split()
      + COMMAND + DIAG + "wheel_rms_m_s odom_vx odom_vy odom_w global_vx global_vy pos_x pos_y vision_diff_deg mouse_x mouse_y mouse_dx mouse_dy".split())
TRACKER = ("rx_s frame_number timestamp team id x y orientation_rad vx vy vel_angular "
           "visibility ax ay").split()


def diagnostic_fields(data):
    angles = struct.unpack_from("<4h", data, 8)
    return ([data[6]/255, data[7]/255]
            + [math.degrees(a/1000) if a != -32768 else None for a in angles]
            + list(struct.unpack_from("<8h4H4h", data, 16)))


def command_fields(now, packet):
    body = packet[1:]
    mode, flags = body[CONTROL_MODE], body[FLAGS]
    agile = mode == 5 and body[28:30] in (b"A1", b"A2") and flags & (1 << PAD_POLAR_BIT)
    motion = agile and body[29] == ord("2")
    distance = int.from_bytes(body[46:48], "big")
    polar = (mode == 3 or agile) and flags & (1 << PAD_POLAR_BIT)
    return [now, packet[0], mode, flags,
            decode_two_byte(body, 8, 180) if polar else None,
            decode_two_byte(body, 24, 32.767) if polar else None,
            decode_two_byte(body, 26, 32.767) if polar else None,
            body[30]/255 if agile and not motion else None, body[31]/255 if agile else None,
            body[45] if motion else None, distance/1000 if motion and distance != 65535 else None,
            body[48] if motion else None, body[40] if agile else None]


def finite(value):
    return value if math.isfinite(value) else None


class SessionLog:
    def __init__(self, machine, directory=None):
        root = Path(directory) if directory is not None else Path("runtime/main_network_gui")
        self.path = root.absolute() / f"{datetime.now():%Y%m%d-%H%M%S-%f}-robot{machine}"
        self.start = time.monotonic()
        self.events = Queue(maxsize=4096)
        self.error = None
        self.dropped = 0
        self.ready = False
        self.closed = threading.Event()
        self.worker = threading.Thread(target=self._run, name="main-network-csv", daemon=True)
        self.worker.start()

    def record(self, kind, now, *args):
        if self.error or self.closed.is_set():
            return
        try:
            self.events.put_nowait((kind, now, args))
        except Full:
            self.dropped += 1

    def close(self):
        self.closed.set()
        self.worker.join()

    def _run(self):
        try:
            self.path.mkdir(parents=True)
            with (self.path / "feedback.csv").open("x", newline="", encoding="utf-8-sig") as rx, \
                 (self.path / "commands.csv").open("x", newline="", encoding="utf-8-sig") as tx:
                self._write(rx, tx)
        except Exception as exc:
            # 保存失敗はGUIに通知し、停止指令を含む通信処理には伝播させない。
            self.error = str(exc)

    def _write(self, rx, tx):
        feedback, commands = csv.writer(rx), csv.writer(tx)
        feedback.writerow(RX)
        commands.writerow(TX)
        rx.flush()
        tx.flush()
        self.ready = True
        last_flush = time.monotonic()
        pending = deque()
        sent = {}
        diagnostics = {}
        odometry = {}
        drives = {}
        previous = None
        tracker = None  # Trackerを受信した場合だけ開く。受信しない環境ではファイルを作らない。

        # 別ポートの駆動状態が先着・遅着するため照合期限まで受信順に保持する。
        def drain(now):
            while pending and now - pending[0][0] >= MATCH_S:
                stamp, row, motion = pending.popleft()
                drive_at, code = drives.pop((row[2], row[3]), (-math.inf, None))
                if row[1] == "4ws" and abs(stamp-drive_at) < MATCH_S:
                    row[4] = code
                sample, values = diagnostics.pop((row[2], row[3]), (-math.inf, None))
                at, rms, relative = odometry.pop((row[2], row[3]), (-math.inf, None, None))
                if abs(stamp-at) < MATCH_S:
                    row[RX.index("relative_deg")] = relative
                else:
                    rms = None
                feedback.writerow(row + (values if abs(stamp-sample) < MATCH_S else [None]*len(DIAG)) + [rms] + motion)
            # 診断が先に届いた場合は共通帰還の待ち時間も含めて保持する。
            for cache in (diagnostics, odometry, drives):
                while cache and now-next(iter(cache.values()))[0] >= 2*MATCH_S:
                    cache.pop(next(iter(cache)))

        while not self.closed.is_set() or not self.events.empty():
            try:
                kind, now, args = self.events.get(timeout=.1)
            except Empty:
                kind, now = None, time.monotonic()
            drain(now)
            elapsed = round(now - self.start, 6)
            if kind == "connect":
                drain(math.inf)
                previous = None
                sent.clear()
                drives.clear()
                diagnostics.clear()
                odometry.clear()
            elif kind == "odom":
                data, = args
                rms, relative = struct.unpack_from("<Hf", data, 6)
                odometry[data[4], data[5]] = now, None if rms == 65535 else rms*.001, finite(relative)
            elif kind == "diag":
                data, = args
                diagnostics[data[4], data[5]] = now, diagnostic_fields(data)
            elif kind == "tx":
                packet, context = args
                fields = command_fields(elapsed, packet)
                sent[packet[0]] = (now, fields)
                mode, focused, pad = context or (None, None, None)
                buttons = [int(getattr(pad, name)) for name in PAD] if pad else [None]*len(PAD)
                commands.writerow(fields + [mode, focused, pad is not None] + buttons
                                  + list(pad.triggers if pad else (None, None)) + [packet.hex()])
            elif kind == "rx":
                p, = args
                atlas = p.sync1 == UDP_4WS_SYNC1
                yaw = finite(p.imu_yaw_deg)
                rate = None
                if atlas and yaw is not None:
                    if previous:
                        stamp, cycle, angle = previous
                        if (p.tx_cycle_count-cycle) % 256 == 1 and 0 <= now-stamp < .1:
                            # 受信間隔はWi-Fiのまとめ受信で揺れるため、公称8 ms周期で差分を取る。
                            rate = math.remainder(yaw-angle, 360) / .008
                    previous = (now, p.tx_cycle_count, yaw)
                else:
                    previous = None
                stamp, matched = sent.get(p.check_counter, (-math.inf, None))
                if not 0 <= now-stamp < .75:
                    matched = [None]*len(COMMAND)
                row = [elapsed, p.machine_type, p.tx_cycle_count, p.check_counter, None,
                       p.current_error_id, finite(p.battery_voltage), yaw, rate]
                row.extend(finite(getattr(p, f"motor_feedback_{i}") * 60) for i in range(4))
                row.extend(finite(math.degrees(x)) for x in p.steering_angle)
                row.extend(None if atlas and t == 0 else t for t in p.temp_steering_motor)
                row.extend([None, p.output_vel_x, p.output_vel_y,
                            *p.motor_current] if atlas and matched[2] == 5 and matched[-1] is not None else [None]*7)
                motion = [finite(x) for x in (
                    p.local_odom_speed_mvf_x, p.local_odom_speed_mvf_y, p.local_odom_speed_mvf_w,
                    p.global_odom_speed_x, p.global_odom_speed_y, p.vision_based_position_x,
                    p.vision_based_position_y, p.diff_angle_deg, p.mouse_odom_x, p.mouse_odom_y,
                    p.mouse_global_vel_x, p.mouse_global_vel_y)]
                pending.append((now, row + matched, motion))
            elif kind == "tracker":
                sample, team, robot_id = args
                try:
                    if tracker is None:
                        handle = (self.path / "tracker.csv").open("x", newline="", encoding="utf-8-sig")
                        tracker = handle, csv.writer(handle)
                        tracker[1].writerow(TRACKER)
                    tracker[1].writerow([elapsed, sample.frame, sample.stamp, team, robot_id,
                                         sample.x, sample.y, sample.orientation, sample.vx,
                                         sample.vy, sample.omega, sample.visibility]
                                        + [finite(v) for v in (sample.ax, sample.ay)])
                except OSError:
                    # Trackerの保存失敗で、帰還・指令の保存を止めない。
                    pass
            elif kind == "drive":
                cycle, echo, code = args
                drives[cycle, echo] = now, code
            if time.monotonic() - last_flush >= 1:
                rx.flush()
                tx.flush()
                if tracker:
                    tracker[0].flush()
                last_flush = time.monotonic()
        drain(math.inf)
        if tracker:
            tracker[0].close()
