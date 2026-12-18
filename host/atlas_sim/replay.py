"""実機のMode 3指令を閉ループ再生し、別ログの車輪由来速度とIMUを比較する。"""

import argparse
import csv
import json
import subprocess
from pathlib import Path

import numpy as np

from .identify import RPM
from .loop import ROOT, Plant, exchange, plant_args


def load(directory, name):
    with (directory / name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def replay(proc, directory, params, start, end):
    commands = [
        r for r in load(directory, "commands.csv") if start <= float(r["tx_s"]) < end
    ]
    if not commands or any(r["mode"] != "3" or r["flags"] != "32" for r in commands):
        raise ValueError("停止直後から続くMode 3の走行区間を指定してください")
    tx = np.array([float(r["tx_s"]) for r in commands])
    packets = [bytes([254]) + bytes.fromhex(r["packet_hex"])[2:] for r in commands]
    rows = [
        r
        for r in load(directory, "feedback.csv")
        if r["mode"] == "3"
        and r["drive_code"] == "2"
        and r["tx_s"]
        and tx[0] <= float(r["tx_s"]) <= tx[-1]
        and r["imu_yaw_deg"]
        and all(r[f"{k}_{j}"] for j in range(4) for k in ("rpm", "steer_deg"))
    ]
    if len(rows) < 100 or max(abs(float(rows[0][f"rpm_{i}"])) for i in range(4)) > 175:
        raise ValueError("静止発進の帰還が不足しています")
    plant = Plant(params, 1, 0)
    plant.angle = list(np.radians([float(rows[0][f"steer_deg_{i}"]) for i in range(4)]))
    stop = bytearray(packets[0])
    stop[1], stop[22] = (stop[1] - 1) % 201, 40
    exchange(proc, plant, stop.hex())
    idx = 0
    log = []
    margins = []
    # GUI受信時刻の通信遅延は、先頭帰還と最初の送信の差で合わせる。
    for tick in range(
        round((float(rows[-1]["rx_s"]) - float(rows[0]["rx_s"])) * 500) + 2
    ):
        packet = ""
        if idx < len(tx) and tx[idx] - tx[0] <= tick * 0.002:
            packet = packets[idx].hex()
            idx += 1
        plant.step(tick, exchange(proc, plant, packet))
        if plant.rock.tipped:
            raise ValueError("転倒限界のため再生を終了しました")
        margins.append(plant.margin)
        wheel = (
            np.mean(
                np.array(plant.rpm) * np.exp(1j * (plant.yaw - np.array(plant.angle)))
            )
            / RPM
        )
        log.append((plant.vx, plant.vy, plant.yaw, wheel.real, wheel.imag))
    rx = np.array([float(r["rx_s"]) for r in rows])
    sim = np.asarray(log)[np.rint((rx - rx[0]) * 500).astype(int)]
    angle = np.radians([[float(r[f"steer_deg_{i}"]) for i in range(4)] for r in rows])
    velocity = np.array([[float(r[f"rpm_{i}"]) for i in range(4)] for r in rows]) / RPM
    yaw = np.unwrap(np.radians([float(r["imu_yaw_deg"]) for r in rows]))
    yaw -= yaw[0]
    measured = (velocity * np.exp(-1j * angle)).mean(axis=1) * np.exp(1j * yaw)
    predicted = sim[:, 0] + 1j * sim[:, 1]
    odo = sim[:, 3] + 1j * sim[:, 4]
    return {
        "wheel_speed_mae_mps": float(np.mean(abs(abs(odo) - abs(measured)))),
        "wheel_vector_mae_mps": float(np.mean(abs(odo - measured))),
        "min_margin_mm": round(min(margins) * 1000, 3),
        "support_exceeded_ms": 2 * sum(m < 0 for m in margins),
        "samples": len(rows),
        "speed_mae_mps": float(np.mean(abs(abs(predicted) - abs(measured)))),
        "vector_mae_mps": float(np.mean(abs(predicted - measured))),
        "yaw_mae_deg": float(np.degrees(np.mean(abs(yaw - sim[:, 2])))),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("start", type=float)
    parser.add_argument("end", type=float)
    parser.add_argument(
        "--fw", type=Path, default=ROOT.parent / "CubeProjects/4WS_MainFW"
    )
    parser.add_argument(
        "--params", type=Path, default=Path(__file__).with_name("atlas0.json")
    )
    args = parser.parse_args()
    with subprocess.Popen(
        plant_args(args.fw / "build/host-tests/test_drivers.exe"),
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        text=True,
    ) as proc:
        print(
            replay(
                proc,
                args.directory,
                json.loads(args.params.read_text()),
                args.start,
                args.end,
            )
        )
