"""4WSデバッグGUIのUDP送信周期、帰還の検証、指令エコーの照合を担当する。"""

import ipaddress
import math
import socket
import struct
import threading
import time
from collections import deque
from contextlib import ExitStack, closing, nullcontext
from queue import Empty, SimpleQueue

from cm4.bridge.packet_codec import (
    CHECK_COUNTER,
    CMD_SIZE,
    CONTROL_MODE,
    FLAGS,
    STEER_INIT_BIT,
    STOP_EMERGENCY_BIT,
    build_packet,
)
from host.lib.feedback.packet import (
    PACKET_SIZE,
    SYNC0,
    SYNC1,
    UDP_4WS_SYNC1,
    crc8_atm,
    decode_robot_feedback_packet,
)
from host.lib.feedback.receiver import (
    SUBSCRIBE_RENEW_S,
    multicast_endpoint,
    open_feedback_socket,
    open_multicast_socket,
    send_subscribe,
    resolve_feedback_interface_ip,
)
from host.lib.main_motion import MotionHistory
from host.lib.main_network_log import MATCH_S


def neutral_command(*, calibrate=False):
    """Mode 3の速度ゼロで、校正要求と非常停止を排他的に送る。"""
    data = bytearray(CMD_SIZE)
    data[FLAGS] = 1 << (STEER_INIT_BIT if calibrate else STOP_EMERGENCY_BIT)
    data[CONTROL_MODE] = 3
    for offset in (2, 4, 6, 8, 12, 14, 16, 24, 26, 32, 34, 36):
        data[offset:offset+2] = b"\x7f\xff"
    return data


def finite(value):
    return value if math.isfinite(value) else None


def telemetry(packet):
    wheels = []
    atlas = packet.sync1 == UDP_4WS_SYNC1
    for index, angle in enumerate(packet.steering_angle):
        wheels.append([
            finite(getattr(packet, f"motor_feedback_{index}")), None if atlas else packet.motor_current[index],
            finite(math.degrees(angle)), None if atlas else packet.temp_motor[index],
            packet.temp_steering_motor[index] or None if atlas else packet.temp_steering_motor[index],
        ])
    return {"wheels": wheels, "battery": finite(packet.battery_voltage),
                "echo": packet.check_counter, "cycle": packet.tx_cycle_count,
                "capacitor": finite(packet.capacitor_boost_voltage),
                "temperatures": tuple((v or None) if atlas else v for v in (packet.temp_fet, *packet.temp_coil)),
                "yaw": finite(packet.imu_yaw_deg), "relative": None, "residual": None,
                "target": (finite(packet.output_vel_x), finite(packet.output_vel_y)),
                "amps": packet.motor_current, "ball": packet.ball_detection[0], "quality": finite(packet.mouse_quality),
                "fault_value": finite(packet.current_error_value),
                "fault": packet.current_error_id, "sync": packet.sync1, "machine_type": packet.machine_type}


DRIVE_STATES = {
    0: "待機", 1: "手動準備完了", 2: "手動操作中", 3: "校正中",
    4: "異常", 5: "起動中", 6: "起動失敗", 7: "他の操作元", 0x80: "AI駆動許可",
}


def _open_sockets(machine, ip):
    group, _port = multicast_endpoint(machine)
    with ExitStack() as stack:
        def dynamic():
            sock = stack.enter_context(closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)))
            sock.bind((ip, 0))
            return sock

        try:
            # feedback は購読 unicast。drive (50400) だけ multicast のまま。
            rx = stack.enter_context(closing(open_feedback_socket(ip)))
            drive = stack.enter_context(closing(open_multicast_socket(group, 50400 + machine, ip)))
            use_relay = False
        except PermissionError as exc:
            if getattr(exc, "winerror", None) != 10013:
                raise
            stack.close()
            rx, drive = dynamic(), None
            use_relay = True
        rx.setblocking(False)
        if drive is not None:
            drive.setblocking(False)
        tx = dynamic()
        stack.pop_all()
        return rx, drive, tx, use_relay


class Link:
    def __init__(self, machine, port, interface, recorder=None):
        if not 0 <= machine <= 10 or not 1 <= port <= 65535:
            raise ValueError("機体IDまたはUDPポートが範囲外です")
        self.target = (f"192.168.20.{100 + machine}", port)
        self.ip = str(ipaddress.IPv4Address(resolve_feedback_interface_ip(machine, interface)))
        self.machine = machine
        self.relay_password = None
        self.rx, self.drive_rx, self.tx, self.use_relay = _open_sockets(machine, self.ip)
        self.drive = None
        self.pairs = {}
        self.motion = MotionHistory()
        self.extras = {}
        self.cycles = deque(maxlen=13)
        self.counter = 0
        self.received = self.errors = self.sent = 0
        self.times = deque()
        self.pending = {}
        self.latest = self.last_packet = self.rtt = None
        self.last_ack = self.next_send = self.updated = 0
        self.command = None
        self.requests = SimpleQueue()
        self.events = SimpleQueue()
        self.closed = threading.Event()
        self.recorder = recorder
        self.context = None
        if recorder:
            recorder.record("connect", time.monotonic())

    def receive(self, data, source, now):
        if source != self.target[0] or len(data) != PACKET_SIZE:
            return
        if data[0] != SYNC0 or data[1] not in (SYNC1, UDP_4WS_SYNC1):
            return
        packet = decode_robot_feedback_packet(data, allow_missing_steering=True)
        if not packet.crc_valid:
            self.errors += 1
            return
        self.times.append(now)
        self.received += 1
        echo = packet.check_counter
        if not self.sent:
            self.counter = echo
        if self.latest is None or self.latest.check_counter != echo:
            stamp = self.pending.pop(echo, None)
            if stamp is not None and now - stamp < .75:
                self.rtt = (now - stamp) * 1000
                self.last_ack = now
        if self.latest and self.latest.sync1 != packet.sync1:
            self.motion = MotionHistory()
            self.extras.clear()
            self.cycles.clear()
        self.motion.append(packet, now)
        if packet.sync1 == UDP_4WS_SYNC1:
            self.cycles.append((packet.tx_cycle_count, echo, now))
            at, odom = self.extras.get(("odom", packet.tx_cycle_count % 16), (0, None))
            if odom and now - at < .1 and odom[4:6] == bytes((packet.tx_cycle_count, echo)):
                self.motion.residual(odom, now)
        self.latest = packet
        if self.recorder:
            self.recorder.record("rx", now, packet)
        if packet.sync1 != UDP_4WS_SYNC1:
            self.drive = None
            self.pairs.clear()
        else:
            self.pair(packet.tx_cycle_count, packet.check_counter, now, None)

    def receive_drive(self, data, source, now):
        if len(data) == 12:
            if (source == self.target[0] and data[:2] == b"\xab\xf0" and data[3] == 1
                    and data[2] == crc8_atm(data[3:])):
                self.extras["odom", data[4] % 16] = now, bytes(data)
                self.motion.residual(data, now)
                if self.recorder:
                    self.recorder.record("odom", now, bytes(data))
            return
        if len(data) in (24, 48):
            diag = len(data) == 48
            if (source == self.target[0] and data[:2] == bytes([171, 237 if diag else 238])
                    and data[3] == 1 and data[2] == crc8_atm(data[3:])):
                self.extras[diag, data[4] % 16] = now, bytes(data)
                if diag and self.recorder:
                    self.recorder.record("diag", now, bytes(data))
            return
        if (source != self.target[0] or len(data) != 8 or data[:2] != b"\xab\xec"
                or data[3:5] != b"\x01\xeb" or data[2] != crc8_atm(data[3:])
                or data[6] not in DRIVE_STATES):
            return
        # CSVは遅着した状態も別途照合する。画面の鮮度判定には使わない。
        if self.recorder:
            self.recorder.record("drive", now, data[5], data[7], data[6])
        self.pair(data[5], data[7], now, bytes(data))

    def pair(self, cycle, echo, now, message):
        # 別ポートで前後する2種類のフレームを周期番号と指令エコーで照合する。
        slot = cycle % 16
        previous = self.pairs.get(slot)
        if (not previous or previous[:2] != (cycle, echo) or now - previous[2] >= .1
                or (previous[3] is None) == (message is None)):
            self.pairs[slot] = (cycle, echo, now, message)
            return
        del self.pairs[slot]
        data, stamp = (message, now) if message else (previous[3], previous[2])
        if self.drive and now - self.drive[1] < .1:
            delta = (data[5] - self.drive[0][5]) & 255
            if not 0 < delta < 128:
                return
        self.drive = (data, stamp)

    def drive_status(self, now):
        if not self.drive or not self.atlas_ready(now) or now - self.times[-1] >= .1:
            return None
        data, stamp = self.drive
        if now - stamp >= .1:
            return None
        return DRIVE_STATES[data[6]]

    def fresh(self, now):
        return bool(self.times and now - self.times[-1] < .5)

    def atlas_ready(self, now):
        return self.fresh(now) and self.latest.sync1 == UDP_4WS_SYNC1

    def update(self, message, now):
        action = message["action"]
        if action == "stop":
            self.stop()
            return
        if action == "update" and self.command is None:
            return
        if action not in ("start", "update"):
            raise ValueError("未知の操作です")
        data = bytearray(message["body"])
        rate = int(message["rate"])
        if len(data) != CMD_SIZE or data[CONTROL_MODE] not in (3, 5) or rate not in (10, 50, 100, 200):
            raise ValueError("指令の長さ、モードまたは送信レートが不正です")
        if not self.atlas_ready(now):
            data = neutral_command()
        if self.command is None:
            self.next_send = now
        self.context = message.get("context")
        self.command = data
        self.period = 1 / rate
        self.updated = now

    def send(self, command, now):
        if self.use_relay and not self.received:
            return
        self.counter = (self.counter + 1) % 201
        command[CHECK_COUNTER] = self.counter
        packet = build_packet(command)
        self.tx.sendto(packet, self.target)
        self.last_packet = packet
        if self.recorder:
            self.recorder.record("tx", now, packet, self.context)
        self.sent += 1
        self.pending[self.counter] = now

    def stop(self):
        if self.command is None:
            return
        self.command = None
        self.context = None
        self.send(neutral_command(), time.monotonic())

    def diagnostics(self, now):
        # 共通帰還と診断は別ソケットで届く。照合済みの最新周期だけを表示する。
        def matched(diag, cycle, echo):
            received, frame = self.extras.get((diag, cycle % 16), (0, None))
            if frame and now - received < .1 and frame[4] == cycle and frame[5] == echo:
                return frame
            return None

        for cycle, echo, stamp in reversed(self.cycles):
            if now - stamp >= .1:
                break
            diag = matched(True, cycle, echo)
            if diag:
                return diag, matched(False, cycle, echo)
        return None, None

    def status(self, now):
        while self.times and now - self.times[0] >= 1:
            self.times.popleft()
        diag, bounds = self.diagnostics(now)
        fb = telemetry(self.latest) if self.fresh(now) else None
        if fb and self.latest.sync1 == UDP_4WS_SYNC1:
            for cycle, echo, stamp in reversed(self.cycles):
                if now-stamp >= .1:
                    break
                at, frame = self.extras.get(("odom", cycle % 16), (0, None))
                if frame and now-at < .1 and frame[4:6] == bytes((cycle, echo)):
                    residual, angle = struct.unpack_from("<Hf", frame, 6)
                    fb["relative"] = finite(angle)
                    fb["residual"] = None if residual == 65535 else residual * .001
                    break
        return {"drive": self.drive_status(now), "ip": self.ip, "rx": self.received, "hz": len(self.times), "errors": self.errors,
                    "samples": tuple(self.motion.samples) if self.fresh(now) else (),
                    "clock": tuple(self.motion.clock) if self.fresh(now) else (),
                    "odometry": tuple(self.motion.odometry) if self.fresh(now) else (),
                    "diag": diag, "bounds": bounds,
                    "feedback": fb,
                    "rtt": self.rtt if now - self.last_ack < 1 else None,
                    "tx": self.sent, "packet": self.last_packet, "streaming": self.command is not None}

    def request(self, action, body=b"", rate=50, context=None):
        self.requests.put((time.monotonic(), {"action": action, "body": body, "rate": rate, "context": context}))

    def run(self):
        # GUIの描画が止まっても更新期限を判定できるよう、通信は専用スレッドで行う。
        with self.rx, self.drive_rx or nullcontext(), self.tx:
            try:
                try:
                    if self.use_relay:
                        from host.lib.feedback.relay import relay
                        args = (self.machine, self.target[0], self.rx,
                                self.relay_password, self.closed, self.events)
                        threading.Thread(target=relay, args=args, daemon=True).start()
                    self._loop()
                finally:
                    self.closed.set()
                    self.stop()
                    if not self.use_relay:
                        send_subscribe(self.rx, self.machine, 0)
                        # 停止と購読解除を先に送信し、保存対象の末尾に対応する診断だけを待つ。
                        if self.recorder and self.latest and self.latest.sync1 == UDP_4WS_SYNC1:
                            deadline = time.monotonic() + MATCH_S
                            while time.monotonic() < deadline:
                                self._drain(self.drive_rx, self.receive_drive, 64)
                                time.sleep(.003)
            except (OSError, ValueError) as exc:
                self.events.put(("error", str(exc)))

    def receive_batch(self, data, source, now):
        # 中継では各フレームに1バイトの長さを付ける。CRCと周期の検証は通常受信と共通。
        while data:
            size = data[0]
            if size not in (8, 12, 24, 48, PACKET_SIZE) or size >= len(data):
                self.errors += 1
                return
            handler = self.receive if size == PACKET_SIZE else self.receive_drive
            handler(data[1:1 + size], source, now)
            data = data[1 + size:]

    @staticmethod
    def _drain(sock, handler, size):
        for _ in range(64):
            try:
                data, source = sock.recvfrom(size)
            except BlockingIOError:
                break
            handler(data, source[0], time.monotonic())

    def _loop(self):
        next_status = 0
        next_subscribe = 0.0
        while not self.closed.is_set():
            if self.use_relay:
                self._drain(self.rx, self.receive_batch, 4096)
            else:
                self._drain(self.rx, self.receive, 4096)
                self._drain(self.drive_rx, self.receive_drive, 64)
            now = time.monotonic()
            if not self.use_relay and now >= next_subscribe:
                send_subscribe(self.rx, self.machine)
                next_subscribe = now + SUBSCRIBE_RENEW_S
            while True:
                try:
                    stamp, message = self.requests.get_nowait()
                except Empty:
                    break
                if message["action"] != "stop" and now - stamp >= .15:
                    self.stop()
                    self.events.put(("notice", "指令更新が途絶えたため停止しました"))
                    continue
                self.update(message, stamp)
            if self.command is not None:
                if now - self.updated >= .15:
                    self.stop()
                    self.events.put(("notice", "画面更新が途絶えたため停止しました"))
                    continue
                if not self.atlas_ready(now):
                    self.command = neutral_command()
                if now >= self.next_send:
                    self.send(self.command, now)
                    self.next_send += self.period
                    if self.next_send <= now:
                        self.next_send = now + self.period
            if now >= next_status:
                self.events.put(("status", self.status(now)))
                next_status = now + .05
            delay = .003
            if self.command is not None:
                delay = min(delay, self.next_send - time.monotonic())
            if delay > 0:
                time.sleep(delay)
