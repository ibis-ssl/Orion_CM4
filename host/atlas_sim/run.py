"""Atlasの複合コースを実制御で走らせ、到達時間と電流・操舵量を比較する。"""

import argparse
import csv
import json
import math
import os
import subprocess
from pathlib import Path

from host.lib.atlas_motion import CORNERS, PROFILES, route_profile

from .accuracy import Accuracy
from .loop import DT, ROOT, Plant, build, command, exchange, plant_args, strategy
from .report import report


# 各区間は（通過点列、目標速度、終点で停止するか）。単位はm、m/s。
def arc(radius=0.35):
    return [
        (radius * math.sin(j * math.pi / 16), radius * (1 - math.cos(j * math.pi / 16)))
        for j in range(1, 25)
    ]


COURSES = {
    "intercept": [
        ([(2.6, 0.75)], 3.0, False),
        ([(2.1, 2.0)], 2.0, True),
        ([(-0.3, 0.4)], 2.6, True),
    ],
    "slalom": [
        (
            [(0.85, 0.36), (1.65, -0.38), (2.45, 0.36), (3.25, -0.38), (4.2, 0)],
            1.7,
            True,
        )
    ],
    "fast_arc": [(arc(0.55), 2.0, False), ([(-0.55, -1.8)], 2.5, True)],
    "arc_exit": [(arc(), 0.8, False), ([(-0.35, -1.8)], 2.5, True)],
}


def run(
    proc,
    plan,
    params,
    seed,
    noise,
    agility,
    name,
    trace,
    corner_speed=None,
    acceleration=5.0,
):
    policy = agility if isinstance(agility, str) else None
    if policy:
        agility = 1.0
    p = Plant(params, seed, noise)
    exchange(proc, p, command(plan, 0, agility, 0, 0, p, True))
    tick = 0
    rows = []
    for stage, (points, goal, stop) in enumerate(COURSES[name], 1):
        accuracy = Accuracy(
            COURSES[name], stage, name in ("arc_exit", "fast_arc") and stage == 1
        )
        profile = policy
        if policy == "route":
            stages = COURSES[name]
            origin = (0, 0) if stage == 1 else stages[stage - 2][0][-1]
            following = (
                stages[stage][0][0] if stage < len(stages) and not stop else None
            )
            profile = route_profile(origin, points, following)
        start = tick
        index = held = settled = precise = 0
        reach = on_target = None
        done = False
        usage, travel, distance = p.usage, p.travel, p.distance
        peak_yaw = peak_current = peak_slip = 0
        min_load = min_margin = math.inf
        saturated = limited = lifted = exceeded = 0
        tilt = 0.0
        loss = p.loss
        while tick - start < 6000:
            if tick % 10 == 0:
                # 20 msごとに位置をフィードバックし、通過点を順番に追う。
                if name == "fast_arc" and stage == 1:
                    phase = math.atan2(p.x, 0.55 - p.y)
                    if phase < -math.pi / 2:
                        phase += math.tau
                    index = min(len(points) - 1, max(index, int(phase * 16 / math.pi)))
                while index + 1 < len(points) and math.dist(
                    points[index], (p.x, p.y)
                ) < (0.105 if name == "arc_exit" else 0.23):
                    index += 1
                gx, gy = points[index]
                gap = math.hypot(gx - p.x, gy - p.y)
                direction = math.atan2(gy - p.y, gx - p.x)
                if name == "fast_arc" and stage == 1:
                    # 円の接線に半径誤差の補正を加え、通過点の切替で指令角が跳ぶのを避ける。
                    radius = -points[-1][0]
                    error = math.hypot(p.x, radius - p.y) - radius
                    direction = math.remainder(
                        math.atan2(p.x, radius - p.y) + math.atan2(error, 0.22),
                        math.tau,
                    )
                speed = goal
                # 迎撃点に到達する前から減速し、通過後も次の目標へ連続して指令する。
                if name == "intercept" and stage == 1 and corner_speed is not None:
                    speed = min(
                        goal, math.sqrt(corner_speed**2 + 2 * 3.5 * max(0, gap - 0.08))
                    )
                if stop and index == len(points) - 1:
                    speed = (
                        min(goal, math.sqrt(2 * 3.5 * gap), 5 * gap)
                        if gap > 0.025
                        else 0.0
                    )
                gap_to_turn = (
                    gap
                    if profile in CORNERS and not stop and index == len(points) - 1
                    else None
                )
                packet = command(
                    plan,
                    tick * 2 + 20,
                    agility,
                    speed,
                    direction,
                    p,
                    profile=profile,
                    distance=gap_to_turn,
                    acceleration=acceleration,
                )
                speed = p.sent_speed
            else:
                packet = ""
            out = exchange(proc, p, packet)
            p.step(tick, out)
            errors = accuracy.sample(p.x, p.y, p.vx, p.vy, speed, direction)
            tick += 1
            min_load = min(min_load, *p.normal)
            min_margin = min(min_margin, p.margin)
            peak_current = max(peak_current, *map(abs, p.current))
            peak_slip = max(peak_slip, *map(abs, p.slip))
            saturated += int(p.saturated)
            limited += int(p.limited)
            exceeded += int(p.margin < 0)
            tilt = max(tilt, p.rock.angle)
            lifted += int(min(p.normal) < 1e-6)
            elapsed = (tick - start) * DT
            peak_yaw = max(peak_yaw, abs(p.yaw))
            along = p.vx * math.cos(direction) + p.vy * math.sin(direction)
            cross = p.vy * math.cos(direction) - p.vx * math.sin(direction)
            held = (
                held + 1
                if along >= goal * 0.9
                and abs(cross) <= goal * 0.2
                and speed >= goal * 0.9
                else 0
            )
            if held == 50 and reach is None:
                reach = (tick - start - 49) * DT
            precise = (
                precise + 1
                if math.hypot(along - goal, cross) <= goal * 0.05
                and speed >= goal * 0.95
                else 0
            )
            if precise == 50 and on_target is None:
                on_target = (tick - start - 49) * DT
            remaining = math.dist(points[-1], (p.x, p.y))
            arrived = index == len(points) - 1 and remaining <= 0.08
            if name == "fast_arc" and stage == 1:
                # 270度の終端法線を横切るまで。外側を通っても次周に入らない。
                arrived = p.x < -0.25 and p.y <= 0.55 and index == len(points) - 1
            settled = settled + 1 if arrived and math.hypot(p.vx, p.vy) <= 0.10 else 0
            done = settled >= 50 if stop else arrived
            if p.rock.tipped:
                done = False
            if tick % 10 == 0 or done or p.rock.tipped:
                trace.writerow(
                    [
                        tick * DT,
                        stage,
                        index,
                        p.x,
                        p.y,
                        p.vx,
                        p.vy,
                        math.degrees(p.yaw),
                        gx,
                        gy,
                        speed,
                        direction,
                        *out,
                        *p.angle,
                        *p.rpm,
                        *p.current,
                        *p.normal,
                        *p.long_force,
                        *p.side_force,
                        *p.slip,
                        p.ax,
                        p.ay,
                        p.omega,
                        p.margin,
                        math.degrees(p.rock.angle),
                        p.saturated,
                        p.limited,
                        *errors,
                        p.sent_agility,
                        profile,
                    ]
                )
            if done or p.rock.tipped:
                break
        rows.append(
            {
                "course": name,
                "seed": seed,
                "mode": 3 if agility is None else 5,
                "agility": policy or agility,
                "profile": profile,
                "stage": stage,
                "stop": stop,
                "goal_mps": goal,
                "arrival_s": elapsed if done else None,
                "speed90_s": reach,
                "speed5pct_s": on_target,
                **accuracy.summary(),
                "timeout": not done and not p.rock.tipped,
                "support_exceeded": min_margin < 0,
                "support_exceeded_ms": exceeded * 2,
                "peak_tilt_deg": round(math.degrees(tilt), 4),
                "tipped": p.rock.tipped,
                "min_margin_mm": round(1000 * min_margin, 3),
                "min_load_N": round(min_load, 3),
                "lift_ms": 2 * lifted,
                "friction_limit_ms": 2 * saturated,
                "current_limit_ms": 2 * limited,
                "peak_current_A": round(peak_current, 3),
                "peak_slip_mps": round(peak_slip, 4),
                "slip_loss_J": round(p.loss - loss, 4),
                "remaining_m": round(remaining, 4),
                "distance_m": round(p.distance - distance, 3),
                "peak_yaw_deg": round(math.degrees(peak_yaw), 2),
                "current2_A2s": round(p.usage - usage, 3),
                "steer_rad": round(p.travel - travel, 3),
            }
        )
        if not done:
            break
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--fw", type=Path, default=ROOT.parent / "CubeProjects/4WS_MainFW"
    )
    parser.add_argument(
        "--params", type=Path, default=Path(__file__).with_name("atlas0.json")
    )
    parser.add_argument("--out", type=Path, default=ROOT / "runtime/atlas_sim")
    parser.add_argument("--build", action="store_true")
    parser.add_argument("--seeds", type=int, nargs="+", default=[1])
    parser.add_argument("--noise", type=float, default=1.0)
    parser.add_argument("--agility", type=float, nargs="+", default=[0.6, 0.8, 1.0])
    parser.add_argument(
        "--courses",
        choices=COURSES,
        nargs="+",
        default=["intercept", "slalom", "arc_exit"],
    )
    parser.add_argument("--acceleration", type=float, default=5.0)
    parser.add_argument(
        "--corner-speed", type=float, help="迎撃点の通過速度指令の上限 [m/s]"
    )
    parser.add_argument(
        "--profiles",
        nargs="+",
        choices=["route", *PROFILES],
        help="固定機動性の代わりにRadxaの移動設定を比較",
    )
    args = parser.parse_args()
    if not 0 < args.acceleration <= 20:
        parser.error("accelerationは0超20以下で指定してください")
    if args.profiles and args.corner_speed is not None:
        parser.error("移動設定と通過速度の二重指定はできません")
    if args.corner_speed is not None and not 0 <= args.corner_speed <= 3:
        parser.error("corner-speedは0～3で指定してください")
    if not 0 <= args.noise <= 5 or any(not 0 <= g <= 1 for g in args.agility):
        parser.error("noiseは0～5、agilityは0～1で指定してください")
    if args.profiles:
        args.agility = args.profiles
    args.out.mkdir(parents=True, exist_ok=True)
    lib = (
        ROOT
        / "runtime/atlas_sim"
        / ("strategy.dll" if os.name == "nt" else "strategy.so")
    )
    lib.parent.mkdir(parents=True, exist_ok=True)
    if args.build:
        build(args.fw, lib)
    exe = args.fw / "build/host-tests/test_drivers.exe"
    if not lib.exists() or not exe.exists():
        parser.error("初回は --build を指定してください")
    plan = strategy(lib)
    params = json.loads(args.params.read_text(encoding="utf8"))
    params["physics"] = Plant(params, 0, 0).cfg
    config = {
        "params": params,
        "seeds": args.seeds,
        "noise": args.noise,
        "corner_speed": args.corner_speed,
        "acceleration": args.acceleration,
        "agility": args.agility,
        "courses": {k: COURSES[k] for k in args.courses},
    }
    (args.out / "settings.json").write_text(
        json.dumps(config, indent=2), encoding="utf8"
    )
    results = []
    for seed in args.seeds:
        for name in args.courses:
            for g in [None, *args.agility]:
                label = "m3" if g is None else f"m5-{g}"
                path = args.out / f"{name}-{label}-{seed}.csv"
                with (
                    path.open("w", newline="", encoding="utf8") as f,
                    subprocess.Popen(
                        plant_args(exe),
                        stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE,
                        text=True,
                    ) as proc,
                ):
                    w = csv.writer(f)
                    w.writerow(
                        [
                            "s",
                            "stage",
                            "waypoint",
                            "x",
                            "y",
                            "vx",
                            "vy",
                            "yaw_deg",
                            "goal_x",
                            "goal_y",
                            "cmd_speed",
                            "cmd_rad",
                            "ref_vx",
                            "ref_vy",
                        ]
                        + [
                            f"{k}{i}"
                            for i in range(4)
                            for k in ("target_mrad", "ma", "target_rpm")
                        ]
                        + [
                            f"{k}{i}"
                            for k in (
                                "angle_rad",
                                "rpm",
                                "current_A",
                                "load_N",
                                "long_N",
                                "side_N",
                                "slip_mps",
                            )
                            for i in range(4)
                        ]
                        + [
                            "ax",
                            "ay",
                            "omega",
                            "margin_m",
                            "tilt_deg",
                            "friction_limit",
                            "current_limit",
                            "path_mm",
                            "direction_abs_deg",
                            "vector_error_mps",
                            "sent_agility",
                            "profile",
                        ]
                    )
                    rows = run(
                        proc,
                        plan,
                        params,
                        seed,
                        args.noise,
                        g,
                        name,
                        w,
                        args.corner_speed,
                        args.acceleration,
                    )
                if proc.returncode:
                    raise RuntimeError(f"Main終了コード {proc.returncode}")
                results.extend(rows)
                print(
                    seed,
                    name,
                    label,
                    [(r["arrival_s"], r["speed90_s"]) for r in rows],
                    flush=True,
                )
    with (args.out / "summary.csv").open("w", newline="", encoding="utf8") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0]))
        w.writeheader()
        w.writerows(results)
    report(args.out, config, results)


if __name__ == "__main__":
    main()
