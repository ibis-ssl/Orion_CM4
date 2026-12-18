"""MainのHALモックとRadxaの操舵戦略を、オフラインの車輪・IMUモデルに接続する。"""

import ctypes as ct
import math
import os
import random
import shutil
import struct
import subprocess
import sys
from collections import deque
from pathlib import Path

from .identify import DEN, RPM, X, Y

ROOT = Path(__file__).resolve().parents[2]
DT = 0.002
Vec = ct.c_double * 4
Limits = ct.c_int * 4
# 0番機の校正端から30度内側の指令上限（mrad）
LIMITS = (8328, 8340, 8341, 8315)


def plant_args(exe):
    return [str(exe), "plant", *map(str, LIMITS)]


def build(fw, out):
    subprocess.run([sys.executable, "Script/test_drivers.py"], cwd=fw, check=True)
    compiler = (
        shutil.which("clang++")
        or shutil.which("g++")
        or "C:/Program Files/LLVM/bin/clang++.exe"
    )
    flags = ["-std=c++17", "-shared", "-Icm4/bridge"]
    if os.name != "nt":
        flags.append("-fPIC")
    elif "clang" in compiler and "version 17." in subprocess.check_output(
        [compiler, "--version"], text=True
    ):
        flags.append("-D_ALLOW_COMPILER_AND_STL_VERSION_MISMATCH")
    subprocess.run(
        [compiler, *flags, "host/atlas_sim/strategy.cpp", "-o", str(out)],
        cwd=ROOT,
        check=True,
    )


def strategy(lib):
    plan = ct.CDLL(str(lib)).plan
    plan.argtypes = [ct.POINTER(ct.c_uint8), ct.c_int, ct.c_double, Vec, Vec, Limits]
    plan.restype = ct.c_int
    return plan


def command(plan, ms, agility, speed, direction, plant, stop=False):
    p = bytearray(64)
    p[0], p[1], p[22], p[23] = (
        254,
        (ms // 20 + 1) % 201,
        40 if stop else 32,
        3 if agility is None else 5,
    )
    for offset, value in [
        (8, 0),
        (12, 5000),
        (14, 3000),
        (16, 2000),
        (24, 1000 * speed),
        (26, 1000 * direction),
    ]:
        struct.pack_into(">H", p, offset, 32767 + round(value))
    if agility is not None:
        p[28:32] = bytes([65, 49, round(255 * agility), 153])
        p[40:44] = bytes([1, 0, 150, 20])
        if not plan(
            (ct.c_uint8 * 64).from_buffer(p),
            ms,
            plant.yaw,
            Vec(*plant.angle),
            Vec(*plant.rpm),
            Limits(*LIMITS),
        ):
            raise RuntimeError("Radxaの候補選択に失敗しました")
    return p.hex()


def exchange(proc, plant, packet=""):
    values = [
        plant.p["voltage"],
        round(math.degrees(plant.omega) * 32.768),
        *(round(a * 1000) for a in plant.angle),
        *(round(r) for r in plant.rpm),
    ]
    line = " ".join(map(str, values)) + (" " + packet if packet else "")
    proc.stdin.write(line + "\n")
    proc.stdin.flush()
    out = list(map(float, proc.stdout.readline().split()))
    if len(out) != 14:
        raise RuntimeError(f"Main模擬制御の応答異常 {proc.poll()} {line}")
    return out


class Plant:
    def __init__(self, params, seed, noise):
        self.p, self.rng, self.noise = params, random.Random(seed), noise
        self.x = self.y = self.yaw = self.omega = self.vx = self.vy = 0.0
        self.angle, self.rpm = [0.0] * 4, [0.0] * 4
        self.delay = [deque([0.0] * (s["delay_ms"] // 2)) for s in params["steering"]]
        self.usage = self.travel = self.distance = 0.0

    def step(self, tick, out):
        p = self.p
        if tick % 20 == 0:
            self.disturbance = [self.rng.gauss(0, self.noise) for _ in range(5)]
        vx = vy = moment = 0.0
        for j, s in enumerate(p["steering"]):
            target, ma = out[2 + 3 * j : 4 + 3 * j]
            self.delay[j].append(target * 0.001)
            delta = (self.delay[j].popleft() - self.angle[j]) * (
                -math.expm1(-DT * s["gain"])
            )
            delta = max(-DT * s["rate"], min(DT * s["rate"], delta))
            self.travel += abs(delta)
            self.angle[j] += delta
            self.usage += (ma * 0.001) ** 2 * DT
            v = self.rpm[j] / RPM
            # 動いていないときは観測残差で自走させない。クーロン抵抗で零を越えない。
            disturbance = self.disturbance[j] * p["accel_noise"] * min(1, abs(v) / 0.15)
            v += (ma * 0.001 * p["accel_per_amp"] - p["viscous"] * v + disturbance) * DT
            v = math.copysign(max(0, abs(v) - DT * p["rolling"]), v)
            self.rpm[j] = v * RPM
            u, w = v * math.cos(self.angle[j]), -v * math.sin(self.angle[j])
            vx += u / 4
            vy += w / 4
            moment += X[j] * w - Y[j] * u
        moving = min(1, sum(map(abs, self.rpm)) / (4 * RPM * 0.15))
        self.omega = p["yaw_gain"] * moment / DEN + moving * (
            p["yaw_bias"] + p["yaw_noise"] * self.disturbance[4]
        )
        self.yaw += DT * self.omega
        vy += 0.004 * self.omega
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.vx, self.vy = vx * c - vy * s, vx * s + vy * c
        self.x += self.vx * DT
        self.y += self.vy * DT
        self.distance += math.hypot(self.vx, self.vy) * DT
