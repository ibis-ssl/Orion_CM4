"""4輪の回転慣性と平面剛体を接地力で結び、荷重移動・摩擦円・支持限界を計算する。"""

import math

import numpy as np

from .identify import RPM, Y

DT = 0.002
X = (0.042, -0.050, -0.050, 0.042)
G = 9.80665
# Mainと共通の諸元と、ログだけでは分離できない応答の仮定。
DEFAULTS = {
    "mass_kg": 2.0,
    "inertia_kgm2": 0.0081,
    "height_m": 0.03,
    "tilt_inertia_kgm2": 0.00405,
    "mu": 2.0,
    "lateral_ns_m": 80.0,
    "motor_tau_s": 0.004,
    "transfer_tau_s": 0.016,
    "force_n_a": 0.005 * 3.3 / 0.009,
}


# 各支持点の荷重の総和と二軸のモーメントを満たす最小ノルム解。
def load_maps():
    a = np.array([[1.0] * 4, X, Y])
    maps = []
    for excluded in (-1, 0, 1, 2, 3):
        idx = [j for j in range(4) if j != excluded]
        b = np.zeros((4, 3))
        b[idx] = np.linalg.pinv(a[:, idx])
        maps.append(b.tolist())
    return maps


MAPS = load_maps()
EDGES = [(X[j], Y[j], Y[j] - Y[j - 1], X[j - 1] - X[j]) for j in range(4)]


def loads(mass, height, ax, ay):
    """荷重中心から支持辺への最短符号付き距離を返す。負なら静的支持不能。"""
    x, y = -height * ax / G, -height * ay / G
    margin = min(
        ((x - u) * nx + (y - v) * ny) / math.hypot(nx, ny) for u, v, nx, ny in EDGES
    )
    # 支持多角形から出た場合は重心直下から境界まで戻す。限界超過は別途記録。
    if margin < 0:
        scale = min(
            (u * nx + v * ny) / (x * nx + y * ny)
            for u, v, nx, ny in EDGES
            if x * nx + y * ny < u * nx + v * ny
        )
        x *= scale
        y *= scale

    def distribute(b):
        return [mass * G * (c + dx * x + dy * y) for c, dx, dy in b]

    normal = distribute(MAPS[0])
    if min(normal) < -1e-9:
        # 四点支持の解で荷重が最小の輪を除外し、残る三点で解き直す。
        normal = distribute(MAPS[1 + normal.index(min(normal))])
    if min(normal) >= -1e-9:
        return [max(0, n) for n in normal], margin
    raise ArithmeticError("支持荷重の解が存在しません")


class Rocking:
    """支持辺まわりの倒立振子。再接地時の反発はゼロとする。"""

    def __init__(self):
        self.edge = None
        self.angle = self.rate = 0.0
        self.tipped = False

    def step(self, cfg, ax, ay, normal, margin):
        height = cfg["height_m"]
        mass = cfg["mass_kg"]
        if self.edge is None:
            if margin >= 0:
                return normal
            self.edge = min(range(4), key=lambda j: edge_margin(j, height, ax, ay))
        j = self.edge
        x, y, nx, ny = EDGES[j]
        length = math.hypot(nx, ny)
        nx, ny = nx / length, ny / length
        d = -x * nx - y * ny
        c, s = math.cos(self.angle), math.sin(self.angle)
        # 重心から支持辺までの水平距離、接地面からの高さで復元・転倒モーメントを求める。
        arm = d * c - height * s
        z = height * c + d * s
        moment = mass * ((ax * nx + ay * ny) * z - G * arm)
        inertia = cfg["tilt_inertia_kgm2"] + mass * (height**2 + d**2)
        self.rate += DT * moment / inertia
        self.angle += DT * self.rate
        if self.angle <= 0:
            self.edge = None
            self.angle = self.rate = 0.0
            return normal
        self.tipped = self.angle >= math.atan2(d, height)
        # 浮き上がり中は支点となる辺の2輪だけで支持する。
        fraction = (
            (-height * ax / G - x) * (X[j - 1] - x)
            + (-height * ay / G - y) * (Y[j - 1] - y)
        ) / length**2
        result = [0.0] * 4
        result[j - 1] = mass * G * max(0.0, min(1.0, fraction))
        result[j] = mass * G - result[j - 1]
        return result


def edge_margin(j, height, ax, ay):
    x, y, nx, ny = EDGES[j]
    return ((-height * ax / G - x) * nx + (-height * ay / G - y) * ny) / math.hypot(
        nx, ny
    )


class Body:
    def __init__(self, params):
        self.rock = Rocking()
        self.cfg = {**DEFAULTS, **params.get("physics", {})}
        # 直進時には4輪と機体が一体で加速する。等価質量が求まらない場合は明示指定する。
        if "wheel_mass_kg" not in self.cfg:
            self.cfg["wheel_mass_kg"] = (
                self.cfg["force_n_a"] / params["accel_per_amp"]
                - self.cfg["mass_kg"] / 4
            )
        if any(not math.isfinite(v) or v <= 0 for v in self.cfg.values()):
            raise ValueError("物理係数には正の有限値を指定してください")
        self.x = self.y = self.vx = self.vy = self.omega = self.yaw = 0.0
        self.ax = self.ay = self.transfer_x = self.transfer_y = 0.0
        self.rpm = [0.0] * 4
        self.current = [0.0] * 4
        self.normal, self.margin = loads(
            self.cfg["mass_kg"], self.cfg["height_m"], 0, 0
        )
        self.long_force = self.side_force = [0.0] * 4
        self.slip = [0.0] * 4
        self.saturated = self.limited = False
        self.loss = 0.0

    def advance(self, angle, amps, p, noise):
        cfg = self.cfg
        mass, inertia, rotor = cfg["mass_kg"], cfg["inertia_kgm2"], cfg["wheel_mass_kg"]
        # 速度はこの周期の初めの機体座標に固定して積分する。
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        u0, v0 = c * self.vx + s * self.vy, -s * self.vx + c * self.vy
        u, v = u0, v0
        spin = [rpm / RPM for rpm in self.rpm]
        moving = min(1, sum(map(abs, spin)) / 0.6)
        # 40 msの角速度残差を等価な外乱モーメントに換算する。
        omega = (
            self.omega
            + moving * (p["yaw_bias"] + noise[4] * p["yaw_noise"]) * DT / 0.04
        )
        self.normal, self.margin = loads(
            mass, cfg["height_m"], self.transfer_x, self.transfer_y
        )
        self.normal = self.rock.step(
            cfg, self.transfer_x, self.transfer_y, self.normal, self.margin
        )
        self.limited = False
        axes = []
        for j, a in enumerate(angle):
            # 逆起電力による上限は駆動側だけに適用。制動側にも10 A上限を適用する。
            emf = self.rpm[j] / (32.96 * 36)
            voltage = p["voltage"] * 500 / (32.96 * 24)
            hi = min(10.0, max(0.0, (voltage - emf) / 0.461))
            lo = max(-10.0, min(0.0, (-voltage - emf) / 0.461))
            request = max(lo, min(hi, amps[j]))
            self.limited |= abs(amps[j]) >= 9.999 or request != amps[j]
            self.current[j] += (request - self.current[j]) * (
                -math.expm1(-DT / cfg["motor_tau_s"])
            )
            # 車輪軸の抵抗は直進等配分での対地加速度から力に換算する。
            effective = mass / 4 + rotor
            drag = effective * (p["rolling"] + p["viscous"] * abs(spin[j]))
            applied = (
                self.current[j] * cfg["force_n_a"]
                + moving * effective * noise[j] * p["accel_noise"]
            )
            free = spin[j] + DT * applied / rotor
            spin[j] = math.copysign(max(0, abs(free) - DT * drag / rotor), free)
            tx, ty = math.cos(a), -math.sin(a)
            arm = X[j] * ty - Y[j] * tx
            side_arm = X[j] * tx + Y[j] * ty
            axes.append((tx, ty, arm, side_arm))

        # 各接点の縦・横の力積を反復更新する。縦は転がり拘束、横は有限剛性。
        # 合力をμN以内に射影し、縦の反作用だけをモーター側へ戻す。
        longitudinal, lateral = [0.0] * 4, [0.0] * 4
        # 同じ横滑り速度では輪荷重に比例して横力が生じ、浮いた輪には接地力が生じない。
        compliance = [
            mass * G / (4 * DT * cfg["lateral_ns_m"] * max(n, 1e-9))
            for n in self.normal
        ]
        for sweep in range(6):
            for j in range(4) if sweep % 2 == 0 else range(3, -1, -1):
                tx, ty, r, b = axes[j]
                old_t, old_n = longitudinal[j], lateral[j]
                vt = u * tx + v * ty + r * omega
                vn = -u * ty + v * tx + b * omega
                t = old_t + (spin[j] - vt) / (1 / mass + r * r / inertia + 1 / rotor)
                n = old_n - (vn + compliance[j] * old_n) / (
                    1 / mass + b * b / inertia + compliance[j]
                )
                cap = DT * cfg["mu"] * self.normal[j]
                length = math.hypot(t, n)
                if length > cap:
                    t *= cap / length
                    n *= cap / length
                longitudinal[j], lateral[j] = t, n
                dt, dn = t - old_t, n - old_n
                u += (dt * tx - dn * ty) / mass
                v += (dt * ty + dn * tx) / mass
                omega += (r * dt + b * dn) / inertia
                spin[j] -= dt / rotor

        self.long_force = [a / DT for a in longitudinal]
        self.side_force = [a / DT for a in lateral]
        self.saturated = False
        for j, (tx, ty, r, b) in enumerate(axes):
            self.slip[j] = spin[j] - (u * tx + v * ty + omega * r)
            lateral_speed = -u * ty + v * tx + omega * b
            self.loss += max(
                0, longitudinal[j] * self.slip[j] - lateral[j] * lateral_speed
            )
            self.saturated |= (
                self.normal[j] > 0
                and math.hypot(self.long_force[j], self.side_force[j])
                >= 0.9999 * cfg["mu"] * self.normal[j]
            )
        self.rpm = [w * RPM for w in spin]
        self.ax, self.ay = (u - u0) / DT, (v - v0) / DT
        blend = -math.expm1(-DT / cfg["transfer_tau_s"])
        self.transfer_x += blend * (self.ax - self.transfer_x)
        self.transfer_y += blend * (self.ay - self.transfer_y)
        vx, vy = c * u - s * v, s * u + c * v
        self.x += (self.vx + vx) * DT / 2
        self.y += (self.vy + vy) * DT / 2
        self.yaw += DT * (self.omega + omega) / 2
        self.vx, self.vy, self.omega = vx, vy, omega
