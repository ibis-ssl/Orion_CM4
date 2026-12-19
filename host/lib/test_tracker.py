"""Tracker復号・比較・受信の単体テスト。Trackerが無い場合の挙動も確認する。"""

import math
import struct
import unittest
from unittest.mock import patch

from host.lib.tracker import (
    TrackerHistory,
    TrackerReceiver,
    compare,
    decode_tracker_packet,
    metrics,
)


def varint(n):
    out = bytearray()
    while True:
        b = n & 0x7F
        n >>= 7
        out.append(b | (0x80 if n else 0))
        if not n:
            return bytes(out)


def field(number, wire, payload):
    key = varint(number << 3 | wire)
    return key + (varint(len(payload)) + payload if wire == 2 else payload)


def vec(x, y):
    return field(1, 5, struct.pack("<f", x)) + field(2, 5, struct.pack("<f", y))


def robot(id_, team, vx, vy, theta=0.0, visibility=1.0):
    rid = field(1, 0, varint(id_)) + field(2, 0, varint(team))
    return (field(1, 2, rid) + field(2, 2, vec(0, 0)) + field(3, 5, struct.pack("<f", theta))
            + field(4, 2, vec(vx, vy)) + field(6, 5, struct.pack("<f", visibility)))


def packet(stamp, robots, frame=1):
    body = field(1, 0, varint(frame)) + field(2, 1, struct.pack("<d", stamp))
    body += b"".join(field(4, 2, r) for r in robots)
    return field(1, 2, b"uuid") + field(3, 2, body)


class DecodeTest(unittest.TestCase):
    def test_decode_selects_robots(self):
        data = packet(12.5, [robot(3, 2, 1.0, 0.5), robot(4, 1, 0.0, 0.0)], frame=7)
        frame, stamp, robots = decode_tracker_packet(data)
        self.assertEqual((frame, stamp), (7, 12.5))
        self.assertEqual([(r.id, r.team) for r in robots], [(3, 2), (4, 1)])
        self.assertAlmostEqual(robots[0].vx, 1.0)

    def test_broken_data_is_dropped(self):
        data = packet(1.0, [robot(0, 2, 1, 0)])
        for bad in (b"", b"\xff\xff\xff", data[:-3], data[:10], bytes(range(50))):
            self.assertEqual(decode_tracker_packet(bad)[2], [])


def history(speeds, step=0.01):
    h = TrackerHistory()
    for i, v in enumerate(speeds):
        h.add(i * step, None, 100 + i * step, robot_tuple(v))
    return h


def robot_tuple(v, theta=0.0):
    from host.lib.tracker import Robot
    return Robot(0, 2, 0, 0, theta, v, 0.0, 0.0, 1.0)


class HistoryTest(unittest.TestCase):
    def test_acceleration_and_body_frame(self):
        h = history([i * 0.02 for i in range(40)])  # 2 m/s^2
        self.assertAlmostEqual(h.snapshot()[-1].accel, 2.0, places=3)
        h = TrackerHistory()
        h.add(0, None, 0, robot_tuple(1.0, theta=math.pi / 2))
        sample = h.snapshot()[0]
        self.assertAlmostEqual(sample.bvx, 0.0, places=6)
        self.assertAlmostEqual(sample.bvy, -1.0, places=6)

    def test_duplicate_frames_are_dropped(self):
        h = TrackerHistory()
        for _ in range(7):
            h.add(0.0, 1, 5.0, robot_tuple(1.0))
        self.assertEqual(len(h.snapshot()), 1)

    def test_invisible_robot_is_ignored(self):
        h = TrackerHistory()
        from host.lib.tracker import Robot
        self.assertIsNone(h.add(0, None, 0, Robot(0, 2, 0, 0, 0, 1, 0, 0, 0.0)))
        self.assertEqual(h.snapshot(), ())


def main_rows(count=300, lag=0):
    samples, clock = [], []
    for i in range(count):
        target = 1.0 if (i // 100) % 2 == 0 else 0.0
        samples.append((i, (math.nan, target, 0.0, 0.0), (math.nan, 0.0, 0.0), (), ()))
        clock.append((i, i * 0.008))
    return samples, clock


class CompareTest(unittest.TestCase):
    def test_empty_tracker_gives_no_rows(self):
        samples, clock = main_rows(10)
        self.assertIsNone(compare(samples, clock, (), 0, 5))
        self.assertEqual(metrics(None)["lag_ms"], None)

    def test_lag_and_ratio(self):
        samples, clock = main_rows()
        h = TrackerHistory()
        lag = 0.064
        for i in range(0, 300 * 8 + 200):
            t = i * 0.001
            v = 1.0 if (int((t - lag) / 0.008) // 100) % 2 == 0 and t >= lag else 0.0
            h.add(t, None, 100 + t, robot_tuple(v))
        rows = compare(samples, clock, h.snapshot(), 0, 2.0)
        result = metrics(rows)
        self.assertAlmostEqual(result["lag_ms"], 64, delta=16)
        self.assertGreater(result["peak_accel"], 0)
        self.assertIsNotNone(result["accel_ratio"])

    def test_stale_tracker_is_nan(self):
        samples, clock = main_rows(20)
        h = TrackerHistory()
        h.add(50.0, None, 1, robot_tuple(1))
        h.add(50.01, None, 1.01, robot_tuple(1))
        self.assertIsNone(compare(samples, clock, h.snapshot(), 0, 5))


class ReceiverTest(unittest.TestCase):
    def test_socket_failure_does_not_raise(self):
        with patch("host.lib.tracker.open_multicast_socket", side_effect=OSError("no route")):
            rx = TrackerReceiver()
            self.assertIsNone(rx._open())
            self.assertIn("no route", rx.status(0))
            rx.start()
            rx.close()

    def test_unreceived_status_and_garbage(self):
        rx = TrackerReceiver(team="blue", robot_id=3)
        self.assertEqual(rx.status(0), "Tracker 未受信")
        rx.handle(b"garbage", 1.0)
        rx.handle(packet(1.0, [robot(9, 2, 1, 0)]), 1.0)
        self.assertEqual(rx.history.snapshot(), ())
        rx.handle(packet(1.0, [robot(3, 2, 1, 0)]), 1.0)
        self.assertEqual(len(rx.history.snapshot()), 1)


if __name__ == "__main__":
    unittest.main()
