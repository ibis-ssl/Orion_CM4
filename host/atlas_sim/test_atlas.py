"""オフラインで車輪抵抗、外乱の再現性、到達判定と試行の独立性を検証する。"""

import csv
import json
import math
import struct
import subprocess
import unittest
from io import StringIO
from pathlib import Path

from cm4.bridge.packet_codec import encode_two_byte
from host.lib.atlas_motion import route_profile
from host.lib.main_dualsense import PadControl, Sample

from .accuracy import Accuracy
from .contact import DT, G, X, Y, loads
from .identify import RPM
from .loop import LIMITS, ROOT, Plant, command, exchange, plant_args, strategy
from .run import COURSES, run

PARAMS = json.loads(Path(__file__).with_name("atlas0.json").read_text())
FW = ROOT.parent / "CubeProjects/4WS_MainFW/build/host-tests/test_drivers.exe"
LIB = ROOT / "runtime/atlas_sim/strategy.dll"
if not LIB.exists():
    LIB = LIB.with_suffix(".so")


class AtlasTest(unittest.TestCase):
    def start_reversal(self, proc, plan, agility, outer=(0, 3)):
        edge = min(LIMITS[0], LIMITS[3]) / 1000
        p = Plant(PARAMS, 1, 0)
        for i, delay in enumerate(p.delay):
            p.angle[i] = .065 - edge + (math.pi if i not in outer else 0)
            for j in range(len(delay)):
                delay[j] = p.angle[i]
        exchange(proc, p, command(plan, 0, agility, 0, 0, p, True))
        for tick in range(650):
            goal = edge - math.tau + (-.065 if tick < 300 else .288)
            packet = command(plan, p.ms, agility, 1.9, goal, p) if tick % 10 == 0 else ""
            out = exchange(proc, p, packet)
            if out[2] > -7000:
                return p, goal, out
            p.step(tick, out)
        self.fail("反転が始まらない")

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_edge_resume_with_residual(self):
        # Mode 3の15度境界を検証する。
        agility = None
        for residual, speed in ((600, 1.9), (294, 1.9), (262, 1.9), (261, 1.9),
                                (232, 1.9), (232, 0), (0, 1.9)):
            with (
                self.subTest(agility=agility, residual=residual, speed=speed),
                subprocess.Popen(plant_args(FW), stdin=-1, stdout=-1, text=True) as proc,
            ):
                plan = strategy(LIB)
                p, goal, out = self.start_reversal(proc, plan, agility)
                p.rpm = [0] * 4
                p.omega = 0
                p.angle = [x * .001 for x in out[2::3]]
                p.angle[1] += .600
                allowed = residual <= 261
                refs = []
                for tick in range(-20, 70):
                    if tick == 0:
                        p.angle[1] += (residual - 600) * .001
                    packet = command(plan, p.ms, agility, speed, goal, p) if tick % 10 == 0 else ""
                    out = exchange(proc, p, packet)
                    if tick < 0:
                        self.assertEqual(out[4::3], [0] * 4)
                        continue
                    refs.append(math.hypot(*out[:2]))
                    if not speed:
                        # 中立でも方位補正は有効。並進指令は復活させない。
                        self.assertAlmostEqual(refs[-1], 0, places=5)
                    if not allowed:
                        self.assertEqual(out[4::3], [0] * 4)
                if allowed and speed:
                    self.assertGreater(refs[5], 0)
                    if residual:
                        self.assertLess(refs[5], .04)
                    else:
                        self.assertGreater(refs[5], .04)
                    self.assertGreater(refs[-1] - refs[-11], .09)

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_stop_during_reversal(self):
        with subprocess.Popen(plant_args(FW), stdin=-1, stdout=-1,
                              stderr=-1, text=True) as proc:
            plan = strategy(LIB)
            p, goal, out = self.start_reversal(proc, plan, 1)
            self.assertTrue(any(out[4::3]))
            # ホスト版は手動制御を抜けると応答を終了する。
            p.step(0, out)
            with self.assertRaises(RuntimeError):
                exchange(proc, p, command(plan, p.ms, 1, 0, goal, p, True))
            self.assertIn("state=0 reason=STOP", proc.stderr.read())

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_edge_contact(self):
        # 反転側だけが固着した場合、他の軸が動いても保護を解除しない。
        with subprocess.Popen(plant_args(FW), stdin=-1, stdout=-1,
                              stderr=-1, text=True) as proc:
            plan = strategy(LIB)
            p, goal, out = self.start_reversal(proc, plan, 1)
            fixed = p.angle[0]
            for tick in range(80):
                p.step(tick, out)
                p.angle[0] = fixed
                packet = command(plan, p.ms, 1, 1.9, goal, p) if tick % 10 == 0 else ""
                try:
                    out = exchange(proc, p, packet)
                except RuntimeError:
                    self.assertIn("STEER_STALL", proc.stderr.read())
                    return
            self.fail("反転中の固着を検出できない")

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_replan_during_reversal(self):
        # 全輪が端にいるときも対角2輪を残し、反転途中の新指令に追従する。
        for turn in (-.5, .5):
            with (
                self.subTest(turn=turn),
                subprocess.Popen(plant_args(FW), stdin=-1, stdout=-1, text=True) as proc,
            ):
                plan = strategy(LIB)
                p, goal, out = self.start_reversal(proc, plan, 1, range(4))
                self.assertEqual([t > -7000 for t in out[2::3]], [True, False, True, False])
                for tick in range(850):
                    self.assertTrue(any(out[4::3]))
                    p.step(tick, out)
                    self.assertGreater(min(p.normal), 0)
                    if tick == 30:
                        goal += turn
                    packet = command(plan, p.ms, 1, 1.9, goal, p) if tick % 10 == 0 else ""
                    out = exchange(proc, p, packet)
                self.assertGreater(math.hypot(p.vx, p.vy), 1.7)
                self.assertLess(abs(math.remainder(math.atan2(p.vy, p.vx)-goal, math.tau)), .15)

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_unwind_passive_rotation(self):
        # 停止ログの角度と受動回転を与え、巻き戻し中の実電流指令を検査する。
        with subprocess.Popen(plant_args(FW), stdin=-1, stdout=-1, text=True) as proc:
            plan = strategy(LIB)
            p = Plant(PARAMS, 1, 0)
            p.angle = list(map(math.radians, (152, 402, 295, 218)))
            for i, delay in enumerate(p.delay):
                for j in range(len(delay)):
                    delay[j] = p.angle[i]
            exchange(proc, p, command(plan, 0, 1, 0, 0, p, True))
            winding = False
            starts = 0
            for tick in range(950):
                packet = ""
                if tick % 10 == 0:
                    packet = command(plan, p.ms, 1, 0, 0, p)
                    active = bool(bytes.fromhex(packet)[44])
                    if active and not winding:
                        starts += 1
                        start = tick
                    if winding and not active:
                        for actual, target in zip(p.angle, (152, 42, -65, 38)):
                            self.assertAlmostEqual(math.degrees(actual), target, delta=10)
                    winding = active
                p.rpm = [0, 384 if winding and 5 < tick-start < 28 else 0, 0, 0]
                out = exchange(proc, p, packet)
                if winding:
                    self.assertEqual(out[3::3], [0]*4)
                    self.assertEqual(out[4::3], [0]*4)
                p.step(tick, out)
            self.assertEqual(starts, 1)
            self.assertFalse(winding)

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_edge_with_lagging_feedback(self):
        # 実走行でG1が端から約23度遅れた条件を左右で再現する。
        edge = LIMITS[1] / 1000
        for sign in (-1, 1):
            with (
                self.subTest(sign=sign),
                subprocess.Popen(plant_args(FW), stdin=-1, stdout=-1, text=True) as proc,
            ):
                plan = strategy(LIB)
                p = Plant(PARAMS, 1, 0)
                for i, delay in enumerate(p.delay):
                    p.angle[i] = sign * (-edge + .065 + (0 if i == 1 else math.pi))
                    for j in range(len(delay)):
                        delay[j] = p.angle[i]
                exchange(proc, p, command(plan, 0, 1, 0, 0, p, True))
                for tick in range(800):
                    if tick >= 350:
                        p.angle[1] = sign * (-edge + math.radians(23))
                    goal = sign * (edge - math.tau + (-.065 if tick < 350 else .288))
                    packet = command(plan, p.ms, 1, 2.7, goal, p) if tick % 10 == 0 else ""
                    out = exchange(proc, p, packet)
                    if tick == 350:
                        self.assertGreater(max(map(abs, p.rpm)), 2 * RPM)
                    if tick >= 350:
                        self.assertTrue(any(out[4::3]))
                        if sign * out[5] > -7000:
                            self.assertLessEqual(max(map(abs, p.rpm)), .23 * RPM)
                            break
                    p.step(tick, out)
                else:
                    self.fail("減速後もG1の反転が始まらない")

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_front_wheels_at_edge(self):
        # G0・G3が操舵端、G1・G2は逆回転で同方向へ走る状態から方向を変更する。
        edge = min(LIMITS[0], LIMITS[3]) / 1000
        initial = edge - .065
        for sign in (-1, 1):
            for excess in (.048, .288):
                direction = edge - math.tau + excess
                with (
                    self.subTest(sign=sign, direction=direction),
                    subprocess.Popen(
                        plant_args(FW), stdin=-1, stdout=-1, text=True
                    ) as proc,
                ):
                    plan = strategy(LIB)
                    p = Plant(PARAMS, 1, 0)
                    for i, delay in enumerate(p.delay):
                        p.angle[i] = sign * (-initial if i in (0, 3) else -initial + math.pi)
                        for j in range(len(delay)):
                            delay[j] = p.angle[i]
                    exchange(proc, p, command(plan, 0, 1, 0, 0, p, True))
                    flipped = False
                    for tick in range(1150):
                        goal = sign * (initial - math.tau if tick < 300 else direction)
                        packet = (
                            command(plan, p.ms, 1, 1.9, goal, p)
                            if tick % 10 == 0
                            else ""
                        )
                        out = exchange(proc, p, packet)
                        for target, limit in zip(out[2::3], LIMITS):
                            self.assertLessEqual(abs(target), limit)
                        if tick >= 300:
                            self.assertTrue(any(out[4::3]))
                        if not flipped and sign * out[2] > -7000:
                            self.assertLessEqual(max(map(abs, p.rpm)), .23 * RPM)
                            flipped = True
                        p.step(tick, out)
                        self.assertLess(abs(math.degrees(p.yaw)), 6)
                        self.assertGreater(min(p.normal), 0)
                    self.assertEqual(flipped, excess > math.radians(5))
                    self.assertGreater(min(map(abs, out[4::3])), 6000)

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_stick_heading_hold(self):
        # 右スティックを0.3秒だけ左へ倒し、中立復帰後も左向きまで旋回する。
        for agility in (None, 1):
            with (
                self.subTest(agility=agility),
                subprocess.Popen(plant_args(FW), stdin=-1, stdout=-1, text=True) as proc,
            ):
                p = Plant(PARAMS, 1, 0)
                plan = strategy(LIB)
                pad = PadControl()
                for sample in (Sample(), Sample(r1=True)):
                    pad.update(sample, can_drive=True, can_calibrate=False, now=0)
                exchange(proc, p, command(plan, 0, agility, 0, 0, p, True))
                for tick in range(2000):
                    packet = ""
                    if tick % 10 == 0:
                        sample = Sample(r1=True, right_x=-32768 if tick < 150 else 0)
                        intent = pad.update(sample, can_drive=True, can_calibrate=False, now=tick * DT)
                        body = bytearray.fromhex(command(plan, p.ms, agility, 0, 0, p))
                        body[8:10] = encode_two_byte(intent.heading, math.pi)
                        packet = body.hex()
                    p.step(tick, exchange(proc, p, packet))
                self.assertAlmostEqual(math.degrees(p.yaw), 90, delta=2)

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_manual_yaw_across_wrap(self):
        # 目標方位を2 rad/sで2.26秒間変化させ、±180°の境界を越えて保持する。
        for sign in (-1, 1):
            with (
                self.subTest(sign=sign),
                subprocess.Popen(
                    plant_args(FW), stdin=-1, stdout=-1, text=True
                ) as proc,
            ):
                plan = strategy(LIB)
                p = Plant(PARAMS, 1, 0)
                exchange(proc, p, command(plan, 0, 1, 0, 0, p, True))
                for tick in range(1750):
                    packet = ""
                    if tick % 10 == 0:
                        body = bytearray.fromhex(command(plan, p.ms, 1, 0, 0, p))
                        target = sign * 2 * min(2.26, tick * DT)
                        wrapped = math.remainder(target, math.tau)
                        struct.pack_into(
                            ">H", body, 8, 32767 + round(wrapped * 32767 / math.pi)
                        )
                        packet = body.hex()
                    p.step(tick, exchange(proc, p, packet))
                    if tick == 1129:
                        self.assertGreater(sign * math.degrees(p.yaw), 200)
                self.assertAlmostEqual(p.yaw, sign * 4.52, delta=math.radians(4))

    def test_profile_selection(self):
        self.assertEqual(route_profile((0, 0), [(1, 0)]), "fast")
        self.assertEqual(route_profile((0, 0), [(1, 0)], (1, 1)), "fast_corner")
        self.assertEqual(route_profile((0, 0), COURSES["arc_exit"][0][0]), "arc")
        self.assertEqual(route_profile((0, 0), COURSES["slalom"][0][0]), "precise")

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_manual_corner(self):
        plan = strategy(LIB)
        for profile, limit in [("fast_corner", 0.5), ("precise_corner", 0.75)]:
            p = Plant(PARAMS, 1, 0.0)
            with subprocess.Popen(
                plant_args(FW), stdin=-1, stdout=-1, text=True
            ) as proc:
                exchange(
                    proc,
                    p,
                    command(
                        plan,
                        0,
                        1,
                        0,
                        0,
                        p,
                        True,
                        profile=profile,
                        distance=1.0,
                        manual=True,
                    ),
                )
                for tick in range(650):
                    packet = ""
                    if tick % 10 == 0:
                        packet = command(
                            plan,
                            20 + tick * 2,
                            1,
                            2.0,
                            0,
                            p,
                            profile=profile,
                            distance=1.0,
                            manual=True,
                        )
                        body = bytes.fromhex(packet)
                        self.assertEqual(body[28:30], b"A1")
                        self.assertEqual(body[45:49], bytes(4))
                    p.step(tick, exchange(proc, p, packet))
                self.assertAlmostEqual(p.sent_speed, limit)
                command(
                    plan,
                    1320,
                    1,
                    2.0,
                    1.57,
                    p,
                    profile=profile,
                    distance=1.0,
                    manual=True,
                )
                self.assertAlmostEqual(p.sent_speed, 2.0)

    def test_reference_geometry(self):
        path = Accuracy(COURSES["intercept"], 2)
        self.assertAlmostEqual(path.distance(2.35, 1.375), 0)
        self.assertAlmostEqual(path.distance(2.7, 0.75), 0.1)
        arc = Accuracy(COURSES["arc_exit"], 1, True)
        self.assertAlmostEqual(arc.distance(0.36, 0.35), 0.01)
        self.assertAlmostEqual(arc.distance(0, 0.7), 0)
        self.assertAlmostEqual(arc.distance(-0.1, 0), 0.1)
        path = Accuracy(COURSES["slalom"], 1)
        self.assertAlmostEqual(path.distance(1.25, -0.01), 0)

    def test_accuracy(self):
        a = Accuracy(COURSES["slalom"], 1)
        self.assertIsNone(a.sample(0, 0, 0, 0, 1, 0)[1])
        self.assertIsNone(a.summary()["direction_mae_deg"])
        self.assertEqual(a.sample(0, 0, -1, 0, 1, 0)[1], 180)
        self.assertLess(a.sample(0, 0, -1, -0.001, 1, 3.141)[1], 0.1)
        self.assertAlmostEqual(a.summary()["direction_coverage"], 2 / 3)

    def test_rest_and_rolling(self):
        p = Plant(PARAMS, 7, 1)
        for i in range(100):
            p.step(i, [0] * 14)
        self.assertEqual(p.distance, 0)
        p.noise = 0
        p.rpm = [RPM] * 4
        for i in range(600):
            before = p.rpm[0]
            p.step(i, [0] * 14)
            self.assertTrue(0 <= p.rpm[0] <= before)
        self.assertAlmostEqual(p.rpm[0], 0)

    def test_load_transfer(self):
        for ax, ay in ((0, 0), (14, 0), (10, 10), (-9, -9)):
            f, margin = loads(2, 0.03, ax, ay)
            self.assertGreater(margin, 0)
            self.assertGreaterEqual(min(f), 0)
            self.assertAlmostEqual(sum(f), 2 * G)
            self.assertAlmostEqual(sum(x * n for x, n in zip(X, f)), -2 * 0.03 * ax)
            self.assertAlmostEqual(sum(y * n for y, n in zip(Y, f)), -2 * 0.03 * ay)
        self.assertLess(loads(2, 0.03, 17, 0)[1], 0)
        self.assertLess(loads(2, 0.03, -14, 0)[1], 0)

    def test_brief_and_sustained_overload(self):
        p = Plant(PARAMS, 0, 0)

        def apply(ax):
            normal, margin = loads(2, 0.03, ax, 0)
            return p.rock.step(p.cfg, ax, 0, normal, margin)

        n = apply(18)
        self.assertGreater(p.rock.angle, 0)
        self.assertEqual(n[0] + n[3], 0)
        for _ in range(10):
            apply(0)
        self.assertIsNone(p.rock.edge)
        for _ in range(300):
            apply(18)
            if p.rock.tipped:
                break
        self.assertTrue(p.rock.tipped)

    def test_cornering_reaction(self):
        # 等速で車輪軸だけを回す。駆動電流は直進抵抗の補償分に固定。
        p = Plant(PARAMS, 0, 0)
        p.vx = 0.8
        p.rpm = [0.8 * RPM] * 4
        amps = (PARAMS["rolling"] + PARAMS["viscous"] * 0.8) / PARAMS["accel_per_amp"]
        for i in range(100):
            p.advance([p.yaw - i * DT * 0.8 / 0.35] * 4, [amps] * 4, PARAMS, [0] * 5)
            self.assertFalse(p.limited or p.saturated)
        self.assertAlmostEqual(sum(p.side_force), 2 * 0.8**2 / 0.35, delta=0.1)
        self.assertLess(abs(sum(p.long_force)), 0.1)
        self.assertLess(p.normal[2], p.normal[1])

    def test_lift_and_slip(self):
        p = Plant(PARAMS, 0, 0)
        p.transfer_x = p.transfer_y = 10
        p.current = [10.0] * 4
        p.advance([0] * 4, [10] * 4, PARAMS, [0] * 5)
        self.assertEqual(p.normal[3], 0)
        self.assertEqual(p.long_force[3], 0)
        self.assertGreater(p.slip[3], 0)
        self.assertTrue(p.limited and p.saturated)
        for n, t, b in zip(p.normal, p.long_force, p.side_force):
            self.assertLessEqual(t * t + b * b, (p.cfg["mu"] * n) ** 2 + 1e-8)

    def test_seed(self):
        def trial(seed):
            p = Plant(PARAMS, seed, 1)
            for i in range(100):
                p.step(i, [0, 0] + [400, 1800, 0] * 4)
            return p.x, p.y, p.yaw

        self.assertEqual(trial(1), trial(1))
        self.assertNotEqual(trial(1), trial(2))

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_uart(self):
        plan = strategy(LIB)
        p = Plant(PARAMS, 0, 0)
        with subprocess.Popen(plant_args(FW), stdin=-1, stdout=-1, text=True) as proc:
            exchange(proc, p, command(plan, 0, 1, 0, 0, p, True))
            self.assertEqual(p.frame[:2], bytes([0xAB, 0xEB]))
            packet = command(plan, 20, 1, 0.8, 0, p)
            exchange(proc, p, packet)
            for _ in range(5):
                exchange(proc, p)
            self.assertEqual(p.frame[3], bytes.fromhex(packet)[1])
            self.assertEqual(p.frame[184:186], bytes([0xAB, 0xEE]))
            with self.assertRaises(RuntimeError):
                command(plan, p.received + 41, 1, 0.8, 0, p)
            p.frame = p.frame[:-1] + bytes([p.frame[-1] ^ 1])
            with self.assertRaises(RuntimeError):
                command(plan, p.ms, 1, 0.8, 0, p)

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_fast_arc(self):
        plan = strategy(LIB)
        with subprocess.Popen(plant_args(FW), stdin=-1, stdout=-1, text=True) as proc:
            rows = run(
                proc, plan, PARAMS, 1, 1, 1.0, "fast_arc", csv.writer(StringIO())
            )
        self.assertEqual(proc.returncode, 0)
        self.assertLess(rows[0]["arrival_s"], 1.9)
        self.assertLess(rows[0]["path_rms_mm"], 100)
        self.assertTrue(all(r["min_load_N"] > 0 and r["arrival_s"] for r in rows))

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_continuous_turn_at_steering_limits(self):
        plan = strategy(LIB)
        for acceleration in (5, 8):
            for rate in (-6, -4, 4, 6):
                with (
                    self.subTest(acceleration=acceleration, rate=rate),
                    subprocess.Popen(
                        plant_args(FW), stdin=-1, stdout=-1, text=True
                    ) as proc,
                ):
                    p = Plant(PARAMS, 1, 1)
                    exchange(proc, p, command(plan, 0, 1, 0, 0, p, True))
                    minimum = math.inf
                    for tick in range(1400):
                        packet = ""
                        if tick % 10 == 0:
                            packet = command(
                                plan,
                                tick * 2 + 20,
                                1,
                                3,
                                math.remainder(rate * tick * DT, math.tau),
                                p,
                                acceleration=acceleration,
                            )
                        p.step(tick, exchange(proc, p, packet))
                        minimum = min(minimum, *p.normal)
                        self.assertGreater(p.margin, 0)
                    self.assertGreater(minimum, 0)
                    self.assertGreater(p.distance, 1)

    @unittest.skipUnless(FW.exists() and LIB.exists(), "先に run --build を実行")
    def test_course(self):
        plan = strategy(LIB)
        for agility in (None, 0.6, 1.0):
            with subprocess.Popen(
                plant_args(FW), stdin=-1, stdout=-1, text=True
            ) as proc:
                rows = run(
                    proc,
                    plan,
                    PARAMS,
                    1,
                    1.0,
                    agility,
                    "arc_exit",
                    csv.writer(StringIO()),
                )
            self.assertEqual(proc.returncode, 0)
            self.assertEqual(len(rows), 2)
            self.assertEqual(rows[0]["current_limit_ms"], 0)
            self.assertEqual(rows[0]["friction_limit_ms"], 0)
            self.assertGreater(rows[0]["min_margin_mm"], 0)
            self.assertTrue(
                all(not r["timeout"] and r["remaining_m"] <= 0.08 for r in rows)
            )
            self.assertTrue(
                0
                < rows[1]["speed90_s"]
                <= rows[1]["speed5pct_s"]
                < rows[1]["arrival_s"]
            )
            if agility == 0.6:
                self.assertIsNone(rows[0]["speed90_s"])
