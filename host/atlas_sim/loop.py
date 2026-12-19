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

from host.lib.atlas_motion import encode_motion

from .contact import DT, Body

ROOT = Path(__file__).resolve().parents[2]
# 0番機の校正端から50度内側の指令上限の近似値（追加の20度を350 mradに切り上げ）
LIMITS = (7978, 7990, 7991, 7965)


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
    try:
        plan = ct.CDLL(str(lib)).plan_uart
    except AttributeError as e:
        raise RuntimeError(
            "--build でMainモックと操舵戦略を再ビルドしてください"
        ) from e
    plan.argtypes = [ct.POINTER(ct.c_uint8), ct.c_int, ct.c_char_p, ct.c_int]
    plan.restype = ct.c_int
    return plan


def command(
    plan,
    ms,
    agility,
    speed,
    direction,
    plant,
    stop=False,
    *,
    profile=None,
    distance=None,
    manual=False,
    acceleration=5.0,
):
    p = bytearray(64)
    p[0], p[1], p[22], p[23] = (
        254,
        (ms // 20 + 1) % 201,
        40 if stop else 32,
        3 if agility is None else 5,
    )
    for offset, value in [
        (8, 0),
        (12, 1000 * acceleration),
        (14, 3000),
        (16, 2000),
        (24, 1000 * speed),
        (26, 1000 * direction),
    ]:
        struct.pack_into(">H", p, offset, 32767 + round(value))
    if agility is not None:
        p[28:32] = bytes([65, 49, round(255 * agility), 153])
        p[40:44] = bytes([1, 0, 150, 20])
        if profile:
            encode_motion(p, profile, distance, manual=manual)
        if not plan(
            (ct.c_uint8 * 64).from_buffer(p),
            ms,
            plant.frame,
            plant.received,
        ):
            raise RuntimeError("Radxaの候補選択に失敗しました")
    plant.sent_speed = (int.from_bytes(p[24:26], "big") - 32767) * 0.001
    plant.sent_agility = p[30] / 255 if agility is not None else None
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
    fields, _, frame = proc.stdout.readline().partition("|")
    out = list(map(float, fields.split()))
    plant.ms += 2 if plant.ms else 20
    if frame:
        plant.frame = bytes.fromhex(frame)
        if len(plant.frame) != 208:
            raise RuntimeError("Mainの帰還サイズが異常です")
        plant.received = plant.ms
    if len(out) != 14:
        raise RuntimeError(f"Main模擬制御の応答異常 {proc.poll()} {line}")
    return out


class Plant(Body):
    def __init__(self, params, seed, noise):
        super().__init__(params)
        self.frame = None
        self.received = self.ms = 0
        self.p, self.rng, self.noise = params, random.Random(seed), noise
        self.angle = [0.0] * 4
        self.delay = [deque([0.0] * (s["delay_ms"] // 2)) for s in params["steering"]]
        self.usage = self.travel = self.distance = 0.0

    def step(self, tick, out):
        p = self.p
        if tick % 20 == 0:
            self.disturbance = [self.rng.gauss(0, self.noise) for _ in range(5)]
        amps = []
        for j, s in enumerate(p["steering"]):
            target, ma = out[2 + 3 * j : 4 + 3 * j]
            self.delay[j].append(target * 0.001)
            delta = (self.delay[j].popleft() - self.angle[j]) * (
                -math.expm1(-DT * s["gain"])
            )
            delta = max(-DT * s["rate"], min(DT * s["rate"], delta))
            self.travel += abs(delta)
            self.angle[j] += delta
            amps.append(ma * 0.001)
        self.advance(self.angle, amps, p, self.disturbance)
        self.usage += sum(a * a for a in self.current) * DT
        self.distance += math.hypot(self.vx, self.vy) * DT
