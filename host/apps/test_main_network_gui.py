"""ネットワークGUIの送信境界、指令照合と欠損した操舵角を検証する。"""

import os
import unittest
from unittest.mock import patch

from host.lib.main_network import Link
from host.lib.main_dualsense import Sample
from host.lib.feedback.packet import calc_feedback_crc8, crc8_atm


def feedback(counter):
    data = bytearray(128)
    data[:2] = b"\xab\xeb"
    data[3] = counter
    data[100:104] = b"\xff\xff\x7f\xff"
    data[2] = calc_feedback_crc8(data)
    return data


class NetworkGuiTest(unittest.TestCase):
    def setUp(self):
        with patch("host.lib.main_network.open_multicast_socket"), patch("socket.socket"):
            self.link = Link(0, 12345, "127.0.0.1")
        self.robot = "192.168.20.100"

    def test_source_crc_and_missing_steer(self):
        frame = feedback(10)
        self.link.receive(frame, "192.168.20.101", 10)
        frame[2] ^= 1
        self.link.receive(frame, self.robot, 10)
        self.assertFalse(self.link.fresh(10))
        self.assertEqual(self.link.errors, 1)
        self.link.receive(feedback(10), self.robot, 10)
        wheels = self.link.status(10)["feedback"]["wheels"]
        self.assertIsNone(wheels[0][2])
        self.assertEqual(wheels[1][2], 0)
        self.assertIsNone(wheels[1][1])
        self.assertIsNone(wheels[1][3])
        self.assertIsNone(self.link.status(11)["feedback"])

    def test_drive_status(self):
        def raw(cycle):
            f = feedback(10)
            f[4] = cycle
            f[2] = calc_feedback_crc8(f)
            return f

        state = bytearray([171, 236, 0, 1, 235, 255, 6, 10])
        state[2] = crc8_atm(state[3:])
        self.link.receive_drive(state, self.robot, 10)
        self.assertIsNone(self.link.drive_status(10))
        self.link.receive(raw(255), self.robot, 10)
        self.assertEqual(self.link.drive_status(10), "起動失敗")
        for code in (1, 2, 3, 4, 5, 7, 128):
            msg = bytearray(state)
            msg[5:7] = bytes([code, code])
            msg[2] = crc8_atm(msg[3:])
            self.link.receive(raw(code), self.robot, 10.01)
            self.link.receive_drive(msg, self.robot, 10.01)
            self.assertEqual(self.link.drive_status(10.01) == "AI駆動許可", code == 128)
        self.link.receive(raw(128), self.robot, 10.09)
        self.link.receive_drive(msg, self.robot, 10.09)
        self.assertIsNone(self.link.drive_status(10.12))
        for bad in (msg[:-1], msg + b"x", state[:2]+b"xx"+state[4:]):
            self.link.receive_drive(bad, self.robot, 10.13)
        self.link.receive_drive(msg, "192.168.20.101", 10.14)
        self.assertIsNone(self.link.drive_status(10.14))
        self.link.receive_drive(msg, self.robot, 10.15)
        self.link.receive(raw(128), self.robot, 10.15)
        self.assertEqual(self.link.drive_status(10.15), "AI駆動許可")
        self.link.receive(feedback(10)[:1] + b"\xea" + feedback(10)[2:], self.robot, 10.16)
        self.assertIsNone(self.link.drive_status(10.16))

    def test_machine_identity(self):
        for sync, expected in ((0xEA, "orion"), (0xEB, "4ws")):
            frame = feedback(10)
            frame[1] = sync
            self.link.receive(frame, self.robot, 10)
            self.assertEqual(self.link.status(10)["feedback"]["machine_type"], expected)

    def test_orion_cannot_enable_atlas_commands(self):
        frame = feedback(1)
        frame[1] = 0xEA
        self.link.receive(frame, self.robot, 10)
        cmd = bytearray(64)
        cmd[22:24] = bytes([16, 3])
        self.link.update(dict(action="start", rate=50, body=cmd), 10)
        self.assertEqual(self.link.command[22:24], bytes([8, 3]))

    def test_echo_and_stop(self):
        self.link.receive(feedback(200), self.robot, 10)
        cmd = bytearray(64)
        cmd[23] = 5
        cmd[10:12] = bytes([3, 4])
        message = dict(action="start", rate=50, body=cmd)
        self.link.update(message, 10)
        self.link.send(self.link.command, 10)
        self.link.receive(feedback(0), self.robot, 10.02)
        self.link.receive(feedback(0), self.robot, 10.03)
        self.assertAlmostEqual(self.link.rtt, 20)
        self.link.stop()
        data, target = self.link.tx.sendto.call_args.args
        self.assertEqual(target, (self.robot, 12345))
        self.assertEqual(len(data), 65)
        self.assertEqual(data[0], data[2])
        self.assertEqual(data[11:13], bytes(2))
        self.assertEqual(data[23:27], bytes.fromhex("08 03 7F FF"))
        self.link.update(dict(message, action="update"), 10.04)
        self.assertIsNone(self.link.command)

    def test_calibration_hold(self):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from host.apps.main_network_gui import QApplication, Console
        app = QApplication.instance() or QApplication([])
        with patch("host.apps.main_network_gui.DualSense") as device:
            device.return_value.name = "DualSense"
            window = Console()
            self.assertIsNotNone(app)
            window.timer.stop()
            window.isActiveWindow = lambda: True
            window.link = self.link
            window.fresh = True
            self.link.receive(feedback(10), self.robot, 10)

            def poll(stamp, **keys):
                device.return_value.poll.return_value = Sample(**keys)
                window.poll_pad(stamp)
                return window.command()

            self.assertTrue(poll(10, options=True)[22] & 8)
            poll(10.02)
            for key in (True, True, False, True, False, True, False):
                poll(window.last_poll + .02, l1=key)
            self.assertEqual(window.mode, 3)
            frame = poll(10.20, options=True)
            self.assertEqual(frame[22:28], bytes.fromhex("10 03 7F FF 7F FF"))
            self.assertEqual(frame[10:12], bytes(2))
            self.assertEqual(poll(10.22, options=True)[22], 16)
            self.assertTrue(poll(10.24)[22] & 8)
            self.assertFalse(poll(10.26, r1=True)[22] & 8)
            frame = poll(10.28, r1=True, left_y=-32768, right_x=-32768)
            self.assertEqual(frame[22:26], bytes.fromhex("20 03 80 31"))
            window.vision.setChecked(True)
            self.assertEqual(window.command()[22], 0x21)
            self.assertGreater(int.from_bytes(frame[8:10], "big"), 32767)
            self.assertTrue(poll(10.30, r1=True, cross=True)[22] & 8)
            self.assertTrue(poll(10.32, r1=True)[22] & 8)
            poll(10.34)
            self.assertEqual(poll(10.36, options=True)[22], 16)
            self.assertTrue(poll(10.38, options=True, cross=True)[22] & 8)
            self.assertTrue(poll(10.40, options=True)[22] & 8)
            poll(10.42)
            poll(10.44, options=True)
            window.show_status({})
            self.assertFalse(window.calibrating)
            self.assertTrue(poll(10.46, r1=True)[22] & 8)
            window.link = None
            window.close()

    def test_no_feedback_only_stops(self):
        cmd = bytearray(64)
        cmd[22:24] = bytes([16, 3])
        self.link.update(dict(action="start", rate=50, body=cmd), 10)
        self.assertEqual(self.link.command[22:24], bytes([8, 3]))

    def test_manual_is_local_only(self):
        self.link.receive(feedback(5), self.robot, 10)
        cmd = bytearray(64)
        cmd[23] = 6
        with self.assertRaises(ValueError):
            self.link.update(dict(action="start", rate=50, body=cmd), 10)
        self.link.tx.sendto.assert_not_called()
