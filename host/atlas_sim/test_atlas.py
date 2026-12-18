"""オフラインで車輪抵抗、外乱の再現性、到達判定と試行の独立性を検証する。"""

import csv
import json
import subprocess
import unittest
from io import StringIO
from pathlib import Path

from .loop import ROOT, RPM, Plant, plant_args, strategy
from .run import run

PARAMS = json.loads(Path(__file__).with_name("atlas0.json").read_text())
FW = ROOT.parent / "CubeProjects/4WS_MainFW/build/host-tests/test_drivers.exe"
LIB = ROOT / "runtime/atlas_sim/strategy.dll"
if not LIB.exists():
    LIB = LIB.with_suffix(".so")


class AtlasTest(unittest.TestCase):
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
        self.assertEqual(p.rpm[0], 0)

    def test_seed(self):
        def trial(seed):
            p = Plant(PARAMS, seed, 1)
            for i in range(100):
                p.step(i, [0, 0] + [400, 1800, 0] * 4)
            return p.x, p.y, p.yaw

        self.assertEqual(trial(1), trial(1))
        self.assertNotEqual(trial(1), trial(2))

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
