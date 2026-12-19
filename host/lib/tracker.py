"""SSL Trackerパケットの受信・復号と、Mainの帰還との比較値の計算を担当する。

Trackerは任意の観測源で、受信できなくても他の機能に影響しない。
ソケットを開けない・パケットが来ない・対象ロボットが映らない場合は、サンプルが増えないだけで例外を出さない。
protobufライブラリには依存せず、TrackerWrapperPacketの必要な項目だけを復号する。
"""

import bisect
import math
import socket
import struct
import threading
import time
from collections import deque, namedtuple

from host.lib.feedback.receiver import open_multicast_socket

DEFAULT_GROUP = "224.5.23.2"
DEFAULT_PORT = 10010
TEAMS = {"yellow": 1, "blue": 2}
ACCEL_SPAN = 0.05  # 加速度は約50 ms前の速度との差で求める [s]
MAX_GAP = 0.1  # 補間に使う2サンプルの最大間隔 [s]
MIN_VISIBILITY = 0.1
PERIOD = 0.008

NAN = math.nan
Robot = namedtuple("Robot", "id team x y orientation vx vy omega visibility")
Sample = namedtuple("Sample", "mono stamp frame x y orientation vx vy omega visibility bvx bvy speed ax ay accel")


def _fields(buf):
    """protobufのメッセージを(番号, 値)に分ける。壊れたデータはValueError。"""
    pos, size = 0, len(buf)
    while pos < size:
        key = shift = 0
        while True:
            if pos >= size or shift > 63:
                raise ValueError("varint")
            byte = buf[pos]
            pos += 1
            key |= (byte & 0x7F) << shift
            shift += 7
            if not byte & 0x80:
                break
        number, wire = key >> 3, key & 7
        if wire == 0:
            value = shift = 0
            while True:
                if pos >= size or shift > 63:
                    raise ValueError("varint")
                byte = buf[pos]
                pos += 1
                value |= (byte & 0x7F) << shift
                shift += 7
                if not byte & 0x80:
                    break
        elif wire in (1, 5):
            length = 8 if wire == 1 else 4
            if pos + length > size:
                raise ValueError("fixed")
            value = bytes(buf[pos:pos + length])
            pos += length
        elif wire == 2:
            length = 0
            shift = 0
            while True:
                if pos >= size or shift > 35:
                    raise ValueError("length")
                byte = buf[pos]
                pos += 1
                length |= (byte & 0x7F) << shift
                shift += 7
                if not byte & 0x80:
                    break
            if pos + length > size:
                raise ValueError("truncated")
            value = bytes(buf[pos:pos + length])
            pos += length
        else:
            raise ValueError("wire type")
        yield number, wire, value


def _vector(buf):
    x = y = NAN
    for number, wire, value in _fields(buf):
        if wire == 5 and number == 1:
            x = struct.unpack("<f", value)[0]
        elif wire == 5 and number == 2:
            y = struct.unpack("<f", value)[0]
    return x, y


def _robot(buf):
    id_ = team = 0
    x = y = vx = vy = theta = omega = NAN
    visibility = 1.0
    for number, wire, value in _fields(buf):
        if number == 1 and wire == 2:
            for n, w, v in _fields(value):
                if w == 0 and n == 1:
                    id_ = v
                elif w == 0 and n == 2:
                    team = v
        elif number == 2 and wire == 2:
            x, y = _vector(value)
        elif number == 3 and wire == 5:
            theta = struct.unpack("<f", value)[0]
        elif number == 4 and wire == 2:
            vx, vy = _vector(value)
        elif number == 5 and wire == 5:
            omega = struct.unpack("<f", value)[0]
        elif number == 6 and wire == 5:
            visibility = struct.unpack("<f", value)[0]
    return Robot(id_, team, x, y, theta, vx, vy, omega, visibility)


def decode_tracker_packet(data):
    """(frame_number, timestamp, [Robot])を返す。復号できなければ(None, None, [])。"""
    frame = None
    stamp = None
    robots = []
    try:
        for number, wire, value in _fields(data):
            if number != 3 or wire != 2:
                continue
            for n, w, v in _fields(value):
                if n == 1 and w == 0:
                    frame = v
                elif n == 2 and w == 1:
                    stamp = struct.unpack("<d", v)[0]
                elif n == 4 and w == 2:
                    robots.append(_robot(v))
    except (ValueError, struct.error):
        return None, None, []
    if stamp is None or not math.isfinite(stamp):
        return None, None, []
    return frame, stamp, robots


class TrackerHistory:
    """対象ロボットのサンプルを保持する。受信スレッドと画面スレッドで共有するためロックを使う。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.samples = deque(maxlen=1500)
        self.times = deque(maxlen=200)

    def add(self, mono, frame, stamp, robot):
        """有効な速度を持つロボットだけ追加し、追加したSampleを返す。"""
        values = (robot.vx, robot.vy, robot.orientation)
        if (not all(math.isfinite(v) for v in values) or robot.visibility < MIN_VISIBILITY
                or not math.isfinite(stamp)):
            return None
        cos, sin = math.cos(robot.orientation), math.sin(robot.orientation)
        bvx = cos * robot.vx + sin * robot.vy
        bvy = -sin * robot.vx + cos * robot.vy
        ax = ay = accel = NAN
        with self.lock:
            if self.samples and stamp == self.samples[-1].stamp:
                # ER-Forceなどは同じフレームを複数回送る。重複は保持・保存しない。
                return None
            if self.samples and (stamp < self.samples[-1].stamp or mono - self.samples[-1].mono > 1):
                self.samples.clear()
            for old in reversed(self.samples):
                span = stamp - old.stamp
                if span >= ACCEL_SPAN:
                    if span < 4 * ACCEL_SPAN:
                        ax, ay = (robot.vx - old.vx) / span, (robot.vy - old.vy) / span
                        accel = math.hypot(ax, ay)
                    break
            sample = Sample(mono, stamp, frame, robot.x, robot.y, robot.orientation, robot.vx,
                            robot.vy, robot.omega, robot.visibility, bvx, bvy,
                            math.hypot(robot.vx, robot.vy), ax, ay, accel)
            self.samples.append(sample)
            self.times.append(mono)
        return sample

    def snapshot(self):
        with self.lock:
            return tuple(self.samples)

    def rate(self, now):
        """直近1秒の受信レート [Hz]。"""
        with self.lock:
            return sum(1 for t in self.times if now - t < 1)


class TrackerReceiver:
    """Trackerをマルチキャストで受信する。失敗しても例外を出さず、状態を`status`に残す。"""

    def __init__(self, group=DEFAULT_GROUP, port=DEFAULT_PORT, interface_ip="0.0.0.0",
                 team="blue", robot_id=0, recorder=None):
        self.group, self.port, self.interface_ip = group, port, interface_ip
        self.team, self.robot_id = team, robot_id
        self.recorder = recorder
        self.history = TrackerHistory()
        self.error = None
        self.packets = deque(maxlen=200)  # 復号できたパケットの受信時刻
        self.robots_seen = ()  # 直近のパケットに含まれた(team, id)
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self._run, name="tracker-rx", daemon=True)

    def start(self):
        self.thread.start()

    def close(self):
        self.closed.set()
        if self.thread.is_alive():
            self.thread.join(1)

    def select(self, team, robot_id):
        if (team, robot_id) != (self.team, self.robot_id):
            self.team, self.robot_id = team, robot_id
            with self.history.lock:
                self.history.samples.clear()

    def status(self, now):
        """画面に出す状態文字列を返す。"""
        if self.error:
            return f"Tracker 受信エラー  {self.error}"
        rate = self.history.rate(now)
        if rate:
            return f"Tracker 受信中  {rate} Hz"
        if self.packets and now - self.packets[-1] < 1:
            seen = ", ".join(f"{name} {i}" for name, i in self.robots_seen) or "なし"
            return (f"Tracker パケット受信中  {sum(1 for t in self.packets if now - t < 1)} Hz、"
                    f"対象ロボット（{self.team} {self.robot_id}）なし　映っているロボット: {seen}")
        return "Tracker 未受信"

    def _open(self):
        try:
            sock = open_multicast_socket(self.group, self.port, self.interface_ip)
            sock.settimeout(0.2)
        except (OSError, ValueError) as exc:
            self.error = str(exc)
            return None
        self.error = None
        return sock

    def _run(self):
        sock = None
        try:
            while not self.closed.is_set():
                if sock is None:
                    sock = self._open()
                    if sock is None:
                        self.closed.wait(2)
                        continue
                try:
                    data, _ = sock.recvfrom(65535)
                except socket.timeout:
                    continue
                except OSError as exc:
                    self.error = str(exc)
                    sock.close()
                    sock = None
                    continue
                self.handle(data, time.monotonic())
        except Exception as exc:  # 受信の不具合を通信側へ波及させない。
            self.error = f"{type(exc).__name__}: {exc}"
        finally:
            if sock is not None:
                sock.close()

    def handle(self, data, now):
        frame, stamp, robots = decode_tracker_packet(data)
        if stamp is None:
            return
        self.packets.append(now)
        names = {v: k for k, v in TEAMS.items()}
        self.robots_seen = tuple((names.get(r.team, "?"), r.id) for r in robots)
        team = TEAMS.get(self.team, 0)
        for robot in robots:
            if robot.id == self.robot_id and robot.team == team:
                sample = self.history.add(now, frame, stamp, robot)
                if sample and self.recorder:
                    self.recorder.record("tracker", now, sample, robot.team, robot.id)
                break


def _blend(a, b, ratio):
    return a + (b - a) * ratio


def _at(samples, monos, t):
    """時刻tのTracker値を前後のサンプルから線形補間する。範囲外や間隔が空いている場合はNone。"""
    i = bisect.bisect_left(monos, t)
    if i == 0 or i >= len(monos):
        return None
    before, after = samples[i - 1], samples[i]
    span = after.mono - before.mono
    if span > MAX_GAP:
        return None
    ratio = (t - before.mono) / span if span > 0 else 0.0
    return tuple(_blend(getattr(before, k), getattr(after, k), ratio)
                 for k in ("speed", "accel", "bvx", "bvy"))


def compare(samples, clock, tracker, delay_s=0.0, accel_limit=NAN):
    """Mainの走行サンプルとTrackerを同じ時間軸に並べる。

    samples: MotionHistory.samplesの行 (tick, (速度, 指令, vx, vy), (加速度, ax, ay), ...)
    clock:   samplesと同じ長さの (tick, 受信monotonic)
    戻り値:  (tick, (Tracker速度, Main推定速度, 指令速度), (Tracker加速度, Main推定加速度, 上限),
              (Tracker X, Main X, Tracker Y, Main Y))
    Trackerが空ならNone。
    """
    if not tracker or len(samples) != len(clock):
        return None
    monos = [s.mono for s in tracker]
    rows = []
    for row, (_, now) in zip(samples, clock):
        found = _at(tracker, monos, now - delay_s)
        t_speed, t_accel, t_x, t_y = found if found else (NAN,) * 4
        speed, target, vx, vy = row[1]
        rows.append((row[0], (t_speed, speed, target), (t_accel, row[2][0], accel_limit),
                     (t_x, vx, t_y, vy)))
    if not any(math.isfinite(r[1][0]) for r in rows):
        return None
    return tuple(rows)


def _rms(pairs):
    pairs = list(pairs)
    if len(pairs) < 20:
        return None
    return math.sqrt(sum(d * d for d in pairs) / len(pairs))


def metrics(rows):
    """比較行から追従の指標を求める。求められない値はNone。"""
    keys = ("tracking_rms", "lag_ms", "peak_accel", "accel_ratio", "odom_rms")
    if not rows:
        return dict.fromkeys(keys)
    result = dict.fromkeys(keys)
    finite = math.isfinite
    track, target = {}, {}
    for tick, speeds, accels, _ in rows:
        if finite(speeds[0]):
            track[tick] = speeds[0]
            if finite(speeds[2]):
                target[tick] = speeds[2]
    result["tracking_rms"] = _rms(target[t] - track[t] for t in target if t in track)
    result["odom_rms"] = _rms(r[1][0] - r[1][1] for r in rows
                              if finite(r[1][0]) and finite(r[1][1]))
    peaks = [r[2][0] for r in rows if finite(r[2][0])]
    if peaks:
        result["peak_accel"] = max(peaks)
        limit = rows[-1][2][2]
        if finite(limit) and limit > 0:
            result["accel_ratio"] = result["peak_accel"] / limit
    if target and max(target.values()) - min(target.values()) > 0.2:
        best = None
        for shift in range(0, 63, 2):
            errors = [(target[t] - track[t + shift]) ** 2 for t in target if t + shift in track]
            if len(errors) < 50:
                continue
            mse = sum(errors) / len(errors)
            if best is None or mse < best[0]:
                best = (mse, shift)
        if best:
            result["lag_ms"] = best[1] * PERIOD * 1000
    return result
