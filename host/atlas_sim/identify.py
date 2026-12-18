"""AtlasのGUI帰還から車輪の実効抵抗・操舵応答とヨー外乱を同定する。"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

RPM = 60 * 3.3 / (2 * np.pi * 0.009)
X = (0.046, -0.046, -0.046, 0.046)  # 4輪の取付位置の平均を原点とする
Y = (-0.052, -0.044, 0.044, 0.052)
DEN = sum(x * x + y * y for x, y in zip(X, Y))


def samples(path):
    rows = []
    with path.open(encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            if (
                r["drive_code"] != "2"
                or r["fault"] != "0"
                or r["mode"] not in ("3", "5")
            ):
                continue
            keys = ["rx_s", "imu_yaw_deg", "battery_v"]
            keys += [
                f"{key}_{i}"
                for key in (
                    "rpm",
                    "steer_deg",
                    "steer_target_deg",
                    "ff_ma",
                    "pid_applied_ma",
                )
                for i in range(4)
            ]
            if all(r.get(k) for k in keys):
                rows.append(
                    [float(r[k]) for k in keys] + [int(r["cycle"]), int(r["mode"])]
                )
    a = np.asarray(rows)
    if len(a) < 200:
        raise ValueError(f"{path}: 有効な走行帰還が不足しています")
    a = a[np.isfinite(a).all(axis=1)]
    # 8 ms周期。欠測区間・モード切替をまたぐ差分を除く。
    idx = np.arange(6, len(a) - 5)
    dt = a[idx + 5, 0] - a[idx, 0]
    jumps = (np.diff(a[:, -2]) % 256 != 1) | (np.diff(a[:, -1]) != 0)
    segment = np.r_[0, np.cumsum(jumps)]
    idx = idx[
        (segment[idx - 6] == segment[idx + 5])
        & (np.abs(dt - 0.04) < 0.006)
        & (np.abs(a[idx + 5, 0] - a[idx - 6, 0] - 0.088) < 0.008)
    ]
    if len(idx) < 100:
        raise ValueError("8 ms周期の連続区間が不足しています")
    return a, idx


def robust(x, y):
    w = np.ones_like(y)
    for _ in range(6):
        b, _, rank, _ = np.linalg.lstsq(x * w[:, None], y * w, rcond=None)
        if rank != x.shape[1]:
            raise ValueError("同定に必要な速度・電流の変化が不足しています")
        e = np.abs(x @ b - y)
        w = np.sqrt(np.minimum(1, 2 * np.median(e) / (e + 1e-9)))
    return b


def measure(path, model=None):
    a, i = samples(path)
    dt = a[i + 5, 0] - a[i, 0]
    v = a[:, 3:7] / RPM
    ang, target = np.radians(a[:, 7:11]), np.radians(a[:, 11:15])
    amps = (a[:, 15:19] + a[:, 19:23]) * 0.001
    m = {
        "source": path.parent.name,
        "windows": len(i),
        "voltage": float(np.median(a[i, 2])),
    }
    errors = {}
    # 電流と抵抗を加速度換算し、停止・反転を除いた40 ms平均を回帰する。
    avg = sum(amps[i + k] for k in range(5)) / 5
    speed = (v[i] + v[i + 5]) / 2
    valid = (v[i] * v[i + 5] > 0.01) & (np.abs(speed) > 0.12)
    design = np.column_stack([avg[valid], -np.sign(speed[valid]), -speed[valid]])
    accel = ((v[i + 5] - v[i]) / dt[:, None])[valid]
    if model is None:
        gain, drag, visc = robust(design, accel)
        if min(gain, drag, visc) < 0:
            raise ValueError(f"抵抗を分離できません {gain} {drag} {visc}")
        m.update(accel_per_amp=gain, rolling=drag, viscous=visc)
    p = model or m
    residual = accel - design @ [p["accel_per_amp"], p["rolling"], p["viscous"]]
    m["accel_noise"] = float(np.median(np.abs(residual)) * 1.4826)
    errors["wheel_40ms_mae_mps"] = float(np.mean(abs(residual)) * 0.04)
    # 操舵角は連続角のまま扱う。初期誤差と速度飽和から各軸の短時間応答を求める。
    m["steering"] = []
    for j in range(4):
        rate = (ang[i + 2, j] - ang[i, j]) / 0.016
        active = (abs(rate) > 0.3) | (abs(target[i, j] - ang[i, j]) > 0.03)
        if active.sum() < 50:
            raise ValueError("操舵データ不足")

        def loss(k, delay, cap, j=j, rate=rate, active=active):
            pred = np.clip((target[i - delay, j] - ang[i, j]) * k, -cap, cap)
            return float(np.mean(abs(rate[active] - pred[active])))

        if model is None:
            cap = float(np.percentile(abs(rate[active]), 98))
            _, k, delay = min(
                (loss(k, d, cap), k, d) for d in range(7) for k in range(2, 65)
            )
            m["steering"].append(
                {
                    "rate": cap,
                    "delay_ms": delay * 8,
                    "gain": -np.log1p(-min(0.98, k * 0.016)) / 0.016,
                }
            )
        axis = p["steering"][j]
        errors[f"steer{j}_16ms_mae_deg"] = np.degrees(
            0.016
            * loss(
                -np.expm1(-axis["gain"] * 0.016) / 0.016,
                axis["delay_ms"] // 8,
                axis["rate"],
            )
        )
    # 車輪の推定旋回成分で説明できないIMU角速度を移動時の外乱として扱う。
    turn = np.sum(v * (-np.cos(ang) * Y - np.sin(ang) * X), axis=1) / DEN
    gyro = np.radians((a[i + 5, 1] - a[i, 1] + 180) % 360 - 180) / dt
    moving = np.mean(abs(v[i]), axis=1) > 0.15
    yaw_x = np.column_stack([sum(turn[i + k] for k in range(5)) / 5, np.ones(len(i))])[
        moving
    ]
    if model is None:
        m["yaw_gain"], m["yaw_bias"] = robust(yaw_x, gyro[moving])
    error = gyro[moving] - yaw_x @ [p["yaw_gain"], p["yaw_bias"]]
    m["yaw_noise"] = float(np.median(abs(error)) * 1.4826)
    errors["yaw_40ms_mae_deg"] = np.degrees(np.mean(abs(error)) * 0.04)
    return m, errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("train", type=Path)
    parser.add_argument("--check", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    params, fit = measure(args.train)
    params["fit"] = fit
    if args.check:
        params["validation"] = dict(
            source=args.check.parent.name, **measure(args.check, params)[1]
        )
    result = json.dumps(params, indent=2, allow_nan=False)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(result + "\n", encoding="utf8")
    print(result)
