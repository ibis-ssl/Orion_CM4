"""Atlasの4輪帰還からMainと同じ機体座標の速度を求め、連続した周期で加速度を推定する。"""

import math
from collections import deque

from host.lib.feedback.packet import UDP_4WS_SYNC1

PERIOD = 0.008
WINDOW = 8
# Mainのmeasured_wheel_motionと同じ各輪位置（前・左が正）と伝達比。
POSITIONS = ((0.042, -0.052), (-0.050, -0.044), (-0.050, 0.044), (0.042, 0.052))
CENTER = sum(x for x, _ in POSITIONS) / 4
INERTIA = sum((x - CENTER) ** 2 + y * y for x, y in POSITIONS)
M_PER_REV = math.tau * 0.009 / 3.3


def wheel_motion(rps, angles):
    if not all(math.isfinite(v) for v in (*rps, *angles)):
        return None
    vx = vy = turn = 0.0
    for (x, y), rev, angle in zip(POSITIONS, rps, angles):
        u = rev * M_PER_REV * math.cos(angle)
        v = -rev * M_PER_REV * math.sin(angle)
        vx += u
        vy += v
        turn += (x - CENTER) * v - y * u
    omega = turn / INERTIA
    return vx / 4, vy / 4 - omega * CENTER, omega


class MotionHistory:
    def __init__(self):
        self.last = None
        self.tick = 0
        self.window = deque(maxlen=WINDOW + 1)
        self.samples = deque(maxlen=626)
        # samplesと同じ長さで、各サンプルの(tick, 受信monotonic)を保持する。
        self.clock = deque(maxlen=626)
        self.odometry = deque(maxlen=626)
        self.recent = deque(maxlen=16)

    def residual(self, frame, now):
        # 診断が共通帰還より遅く届いた場合も、同じ周期の点だけを差し替える。
        for offset, (cycle, echo, stamp) in enumerate(reversed(self.recent), 1):
            if now - stamp >= .1:
                break
            if (cycle, echo) == (frame[4], frame[5]):
                mm_s = int.from_bytes(frame[6:8], "little")
                rms = math.nan if mm_s == 65535 else mm_s * .001
                self.odometry[-offset] = (*self.odometry[-offset][:-1], (rms,))
                break


    def append(self, p, now):
        cycle = p.tx_cycle_count
        if self.last is not None:
            previous, stamp = self.last
            delta = (cycle - previous) % 256
            if now - stamp >= 0.5:
                self.samples.clear()
                self.clock.clear()
                self.odometry.clear()
                self.recent.clear()
                self.window.clear()
            elif not 0 < delta < 128:
                return
            else:
                self.tick += delta
                if delta != 1:
                    self.window.clear()
        self.last = cycle, now
        rps = tuple(getattr(p, f"motor_feedback_{i}") for i in range(4))
        if p.sync1 != UDP_4WS_SYNC1:
            self.samples.append(
                (self.tick, (math.nan,) * 4, (math.nan,) * 3, (math.nan,) * 4, rps)
            )
            self.clock.append((self.tick, now))
            return
        self.recent.append((cycle, p.check_counter, now))
        self.odometry.append((
            self.tick,
            (p.local_odom_speed_mvf_x, p.local_odom_speed_mvf_y,
             p.global_odom_speed_x, p.global_odom_speed_y),
            (p.local_odom_speed_mvf_w,),
            (p.vision_based_position_x, p.vision_based_position_y),
            (p.mouse_odom_x, p.mouse_odom_y),
            (math.nan,),
        ))
        motion = wheel_motion(rps, p.steering_angle)
        vx = vy = speed = ax = ay = accel = math.nan
        if motion is None:
            self.window.clear()
        else:
            vx, vy, omega = motion
            speed = math.hypot(vx, vy)
            self.window.append(motion)
            if len(self.window) == WINDOW + 1:
                # 過去の速度を現在の機体座標に回してから差を取る。円弧の向心加速度も含む。
                old_x, old_y, old_w = self.window[0]
                yaw = (sum(v[2] for v in self.window) - (old_w + omega) / 2) * PERIOD
                c, s = math.cos(yaw), math.sin(yaw)
                ax = (vx - c * old_x - s * old_y) / (WINDOW * PERIOD)
                ay = (vy + s * old_x - c * old_y) / (WINDOW * PERIOD)
                accel = math.hypot(ax, ay)
        target = math.hypot(p.output_vel_x, p.output_vel_y)
        self.clock.append((self.tick, now))
        self.samples.append(
            (
                self.tick,
                (speed, target, vx, vy),
                (accel, ax, ay),
                tuple(map(math.degrees, p.steering_angle)),
                rps,
            )
        )
