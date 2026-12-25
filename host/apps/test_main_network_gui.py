"""ネットワークGUIの送信境界、指令照合と欠損した操舵角を検証する。"""

import csv
import math
import os
import struct
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

from host.lib.feedback.packet import calc_feedback_crc8, crc8_atm
from host.lib.main_dualsense import (
    DualSense,
    PadControl,
    Sample,
    _connection,
    _is_dualsense,
)
from host.lib.main_network import Link, neutral_command
from host.lib.main_network_log import SessionLog


def feedback(counter):
    data = bytearray(128)
    data[:2] = b"\xab\xeb"
    data[3] = counter
    data[100:104] = b"\xff\xff\x7f\xff"
    data[2] = calc_feedback_crc8(data)
    return data


class DualSenseTest(unittest.TestCase):
    guid = "030057564c050000e60c000000006800"

    def test_heading_direction_hold_and_reset(self):
        control = PadControl()

        def poll(sample):
            return control.update(sample, can_drive=True, can_calibrate=False, now=0)

        poll(Sample())
        self.assertTrue(poll(Sample(r1=True)).enabled)
        for x, y, angle in [
            (-32768, 0, 90), (32767, 0, -90), (0, 32767, 180),
            (20000, 20000, -135), (-12000, -12000, 45), (0, -32768, 0),
        ]:
            for _ in range(10):
                intent = poll(Sample(r1=True, right_x=x, right_y=y))
                self.assertAlmostEqual(math.degrees(intent.heading), angle)
            self.assertEqual(poll(Sample(r1=True, right_x=16383)).heading, intent.heading)
            self.assertEqual(poll(Sample(r1=True)).heading, intent.heading)
        intent = poll(Sample(r1=True, up=True, right_x=-16384))
        self.assertEqual((intent.vx, intent.vy, intent.heading), (1, 0, math.pi/2))
        self.assertEqual(poll(Sample()).heading, 0)
        self.assertEqual(poll(Sample(r1=True)).heading, 0)
        poll(Sample(r1=True, right_x=20000))
        self.assertEqual(poll(None).heading, 0)
        self.assertFalse(poll(Sample(r1=True, right_x=20000)).enabled)

    def test_face_buttons_cannot_arm_or_resume(self):
        control = PadControl()

        def step(**keys):
            return control.update(Sample(**keys), can_drive=True, can_calibrate=True, now=0)

        for key in ("square", "triangle", "circle", "cross"):
            step()
            self.assertFalse(step(r1=True, **{key: True}).enabled)
            self.assertFalse(step(r1=True).enabled)
        step()
        self.assertTrue(step(r1=True).enabled)
        self.assertTrue(step(r1=True, circle=True).dribble)
        self.assertFalse(step(circle=True).dribble)
        self.assertFalse(step(r1=True, circle=True).enabled)

    def test_wireless_identity(self):
        self.assertTrue(_is_dualsense("Wireless Controller", self.guid))
        self.assertFalse(_is_dualsense("Wireless Controller", self.guid.replace("e60c", "cc09")))
        with patch("host.lib.main_dualsense.os.name", "nt"), \
                patch("host.lib.main_dualsense._windows_path") as path:
            path.return_value = b"hid#{00001124-0000-1000-8000-00805f9b34fb}_vid&0002054c_pid&0ce6"
            self.assertEqual(_connection(0, self.guid), "Bluetooth")
            path.return_value = b"hid#vid_054c&pid_0ce6&mi_03"
            self.assertEqual(_connection(0, self.guid), "USB")
            path.return_value = b""
            self.assertIsNone(_connection(0, self.guid))

    @patch("host.lib.main_dualsense._connection", return_value="Bluetooth")
    @patch("host.lib.main_dualsense.time.monotonic")
    def test_reconnect_requires_release(self, clock, connection):
        pad = DualSense.__new__(DualSense)
        pad.device = pad.name = None
        pad.next_scan = 0
        pad.pygame, pad.controller = MagicMock(), MagicMock()
        pad.controller.get_count.return_value = 1
        device = pad.controller.Controller.return_value
        device.name = "Wireless Controller"
        device.as_joystick.return_value.get_guid.return_value = self.guid
        device.get_axis.return_value = 0
        control = PadControl()

        def enabled(t, r1):
            clock.return_value = t
            device.get_button.side_effect = lambda key: r1 and key == pad.pygame.CONTROLLER_BUTTON_RIGHTSHOULDER
            return control.update(pad.poll(), can_drive=True, can_calibrate=False, now=t).enabled

        self.assertFalse(enabled(0, False))
        self.assertIn("Bluetooth", pad.name)
        self.assertFalse(enabled(.2, False))
        self.assertTrue(enabled(.3, True))
        device.attached.return_value = False
        self.assertFalse(enabled(.4, True))
        device.attached.return_value = True
        self.assertFalse(enabled(1, False))
        self.assertFalse(enabled(1.2, True))
        self.assertFalse(enabled(1.3, False))
        self.assertTrue(enabled(1.4, True))


class NetworkGuiTest(unittest.TestCase):
    def setUp(self):
        with patch("host.lib.main_network.open_multicast_socket"), patch("socket.socket"):
            self.link = Link(0, 12345, "127.0.0.1")
        self.robot = "192.168.20.100"

    def test_reserved_multicast_port(self):
        error = PermissionError()
        error.winerror = 10013
        with patch("host.lib.main_network.open_multicast_socket", side_effect=error):
            link = Link(0, 12345, "127.0.0.1")
        with link.rx, link.tx:
            self.assertTrue(link.use_relay)
            self.assertGreater(link.rx.getsockname()[1], 0)
            self.assertIsNone(link.drive_rx)
            link.send(neutral_command(), 1)
            self.assertEqual(link.sent, 0)
            frame = feedback(10)
            state = bytearray([171, 236, 0, 1, 235, 0, 6, 10])
            state[2] = crc8_atm(state[3:])
            batch = bytes([128]) + frame + bytes([8]) + state
            link.receive_batch(batch, self.robot, 1)
            self.assertEqual(link.drive_status(1), "起動失敗")
            self.assertIsNone(link.drive_status(1.11))
            link.receive_batch(batch[:20], self.robot, 2)
            self.assertEqual(link.received, 1)
            self.assertEqual(link.errors, 1)

    def test_other_permission_error(self):
        self.assertFalse(self.link.use_relay)
        with (
            patch("host.lib.main_network.open_multicast_socket", side_effect=PermissionError()),
            self.assertRaises(PermissionError),
        ):
            Link(0, 12345, "127.0.0.1")

    def test_odometry_plot_pairing(self):
        data = feedback(7)
        struct.pack_into("<ff", data, 36, -.25, .5)
        struct.pack_into("<fff", data, 88, 1, -2, 3)
        struct.pack_into("<ffff", data, 112, 4, 5, -6, 7)

        def common(cycle, now):
            data[4] = cycle
            data[2] = calc_feedback_crc8(data)
            self.link.receive(data, self.robot, now)

        def diagnostic(cycle, rms, now, echo=7):
            msg = bytearray(struct.pack("<4B2BHf", 171, 240, 0, 1, cycle, echo, rms, 0))
            msg[2] = crc8_atm(msg[3:])
            self.link.receive_drive(msg, self.robot, now)

        common(255, 1)
        diagnostic(0, 125, 1.005)
        common(0, 1.008)
        diagnostic(255, 500, 1.009)
        diagnostic(0, 0, 1.010, echo=8)
        common(2, 1.024)
        diagnostic(2, 65535, 1.025)
        rows = self.link.status(1.03)["odometry"]
        self.assertEqual(rows[0], (0, (1, -2, -6, 7), (3,), (4, 5), (-.25, .5), (.5,)))
        self.assertEqual(rows[1][-1], (.125,))
        self.assertEqual(rows[2][0], 3)
        self.assertTrue(math.isnan(rows[2][-1][0]))
        diagnostic(2, 50, 1.13)
        self.assertTrue(math.isnan(self.link.motion.odometry[-1][-1][0]))
        self.assertFalse(self.link.status(2)["odometry"])

    def test_motion_and_gaps(self):
        from host.lib.main_motion import M_PER_REV, POSITIONS, wheel_motion
        # 左旋回だけなら、車輪位置の非対称分を補正した機体中心の並進は0。
        speeds = [math.hypot(x, y) / M_PER_REV for x, y in POSITIONS]
        angles = [-math.atan2(x, -y) for x, y in POSITIONS]
        for value, expected in zip(wheel_motion(speeds, angles), (0, 0, 1)):
            self.assertAlmostEqual(value, expected)
        data = feedback(1)
        struct.pack_into(">4H", data, 100, *([32767]*4))
        struct.pack_into("<ff", data, 64, 0, 2)
        for i in range(9):
            data[4] = (250+i) % 256
            struct.pack_into("<4f", data, 72, *([(1+.008*i)/M_PER_REV]*4))
            data[2] = calc_feedback_crc8(data)
            self.link.receive(data, self.robot, 1+i*.008)
        rows = self.link.status(1.07)["samples"]
        self.assertEqual(len(rows), 9)
        self.assertAlmostEqual(rows[-1][1][0], 1.064, places=5)
        self.assertEqual(rows[-1][1][1], 2)
        self.assertAlmostEqual(rows[-1][2][1], 1, places=4)
        for cycle in (4, 5):
            data[4] = cycle
            if cycle == 5:
                data[100:102] = bytes([255, 255])
            data[2] = calc_feedback_crc8(data)
            self.link.receive(data, self.robot, 1.1)
        rows = self.link.status(1.1)["samples"]
        self.assertTrue(math.isnan(rows[-2][2][0]))
        self.assertTrue(math.isnan(rows[-1][1][0]))
        self.assertTrue(math.isnan(rows[-1][3][0]))
        self.assertEqual(rows[-1][3][1], 0)
        self.assertFalse(self.link.status(2)["samples"])

    def test_diagnostics_and_power(self):
        data = feedback(7)
        data[29:32] = bytes([24, 23, 21])
        struct.pack_into("<f", data, 32, 15.25)
        data[2] = calc_feedback_crc8(data)
        self.link.receive(data, self.robot, 1)
        for size, tag, echo in ((48, 237, 6), (24, 238, 7), (48, 237, 7)):
            frame = bytearray(size)
            frame[:6] = bytes([171, tag, 0, 1, 0, echo])
            frame[2] = crc8_atm(frame[3:])
            self.link.receive_drive(frame, self.robot, 1.01)
            if echo == 6:
                self.assertIsNone(self.link.status(1.01)["diag"])
        status = self.link.status(1.02)
        self.assertEqual(status["feedback"]["temperatures"], (24, 23, 21))
        self.assertEqual(status["feedback"]["capacitor"], 15.25)
        self.assertEqual(len(status["diag"]), 48)
        self.assertEqual(len(status["bounds"]), 24)
        self.assertIsNone(self.link.status(1.11)["diag"])

    def test_csv_full_rate_and_pairing(self):
        with tempfile.TemporaryDirectory() as folder:
            log = SessionLog(0, folder)
            self.link.recorder = log
            now = log.start
            body = neutral_command()
            body[22] = 32
            struct.pack_into(">H", body, 24, 32867)
            self.link.context = (3, True, Sample(left_y=-32768, r1=True))
            self.link.send(body, now)
            for i in range(125):
                stamp = now + .008 * (i+1)
                data = feedback(1)
                data[4] = cycle = (255+i) % 256
                struct.pack_into("<f", data, 13, 179.9 if i == 0 else -179.9)
                struct.pack_into("<f", data, 72, -2.5)
                data[108] = 26
                data[2] = calc_feedback_crc8(data)
                state = bytearray([171, 236, 0, 1, 235, cycle, 2, 1])
                state[2] = crc8_atm(state[3:])
                if i == 0:
                    self.link.receive_drive(state, self.robot, stamp)
                self.link.receive(data, self.robot, stamp)
                if i == 1:
                    self.link.receive_drive(state, self.robot, stamp+.001)
            data[2] ^= 1
            self.link.receive(data, self.robot, now+1.1)
            log.close()
            self.assertIsNone(log.error)
            with (log.path / "feedback.csv").open(encoding="utf-8-sig", newline="") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 125)
            self.assertEqual([r["drive_code"] for r in rows[:3]], ["2", "2", ""])
            self.assertEqual(rows[0]["yaw_rate_est_deg_s"], "")
            self.assertAlmostEqual(float(rows[1]["yaw_rate_est_deg_s"]), 25, places=2)
            self.assertEqual(float(rows[1]["rpm_0"]), -150)
            self.assertEqual(rows[0]["steer_deg_0"], "")
            self.assertEqual(rows[0]["steer_temp_c_0"], "26")
            self.assertAlmostEqual(float(rows[0]["speed_m_s"]), .1)
            self.assertEqual(rows[-1]["tx_s"], "")
            with (log.path / "commands.csv").open(encoding="utf-8-sig", newline="") as f:
                tx, = csv.DictReader(f)
            self.assertEqual(tx["packet_hex"], self.link.last_packet.hex())
            self.assertEqual(tx["left_y"], "-32768")
            self.assertEqual(tx["r1"], "1")
            self.assertEqual(tx["tx_s"], rows[0]["tx_s"])

    def test_delayed_diagnostics_only_in_csv(self):
        with tempfile.TemporaryDirectory() as folder:
            log = SessionLog(0, folder)
            self.link.recorder = log
            for cycle, delay, echo in ((1, .18, 10), (2, .26, 10), (3, .15, 11)):
                now = log.start + cycle
                raw = feedback(10)
                raw[4] = cycle
                raw[2] = calc_feedback_crc8(raw)
                self.link.receive(raw, self.robot, now)
                for msg in (bytearray([171,236,0,1,235,cycle,2,echo]),
                            bytearray([171,237,0,1,cycle,echo,255,0])+bytearray(40),
                            bytearray(struct.pack("<6BHf",171,240,0,1,cycle,echo,125,-15))):
                    msg[2] = crc8_atm(msg[3:])
                    self.link.receive_drive(msg, self.robot, now+delay)
                self.assertIsNone(self.link.drive_status(now+delay))
                self.assertIsNone(self.link.diagnostics(now+delay)[0])
            log.close()
            with (log.path / "feedback.csv").open(encoding="utf-8-sig", newline="") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([(r["drive_code"], r["target_rpm_0"], r["wheel_rms_m_s"]) for r in rows],
                             [("2", "0", "0.125"), ("", "", ""), ("", "", "")])

    def test_strategy_feedback_log(self):
        with tempfile.TemporaryDirectory() as folder:
            log = SessionLog(0, folder)
            self.link.recorder = log
            body = neutral_command()
            body[22:24] = bytes([40, 5])
            body[28:32] = b"A1" + bytes([102, 153])
            body[40] = 1
            self.link.send(body, log.start)
            data = feedback(1)
            struct.pack_into("<f", data, 20, 3)
            odom = bytearray(struct.pack("<6BHf", 171, 240, 0, 1, 0, 1, 125, -15))
            odom[2] = crc8_atm(odom[3:])
            self.link.receive_drive(odom, self.robot, log.start+.009)
            struct.pack_into("<ff", data, 64, 1.25, -0.5)
            data[56] = 12
            data[2] = calc_feedback_crc8(data)
            diag = bytearray(48)
            diag[:8] = bytes([171,237,0,1,0,1,255,102])
            struct.pack_into("<4h8h4H4h", diag, 8, 1571,-32768,0,0, -1200,0,0,0, 200,0,0,0,
                             1,3000,1,2, -500,0,0,0)
            diag[2] = crc8_atm(diag[3:])
            self.link.receive_drive(diag, self.robot, log.start+.009)
            self.link.receive(data, self.robot, log.start+.01)
            diag[7] = 0
            self.link.receive_drive(diag, self.robot, log.start+.011)
            log.close()
            with (log.path / "feedback.csv").open(encoding="utf-8-sig", newline="") as f:
                row, = csv.DictReader(f)
            self.assertEqual([row[k] for k in ("accel_ratio", "steer_target_deg_1", "ff_ma_0",
                                               "pid_applied_ma_0", "cal_age_ms_1", "target_rpm_0")],
                             ["0.4", "", "-1200", "200", "3000", "-500"])
            self.assertEqual((row["wheel_rms_m_s"], row["vision_diff_deg"]), ("0.125", "3.0"))
            self.assertEqual([row[k] for k in ("strategy", "agility", "yaw_priority", "relative_deg",
                                              "ref_vx", "ref_vy", "abs_cmd_a0")],
                             ["1", "0.4", "0.6", "-15.0", "1.25", "-0.5", "1.2"])

    def test_gui_session_auto_save(self):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from host.apps.main_network_gui import Console, QApplication
        app = QApplication.instance() or QApplication([])
        with tempfile.TemporaryDirectory() as folder, patch("host.apps.main_network_gui.DualSense"), \
                patch("host.lib.main_network.open_multicast_socket") as multicast, patch("socket.socket") as udp, \
                patch("host.lib.main_network.send_subscribe") as subscription:
            multicast.return_value.recvfrom.side_effect = BlockingIOError
            udp.return_value.recvfrom.side_effect = BlockingIOError  # feedback は購読 unicast ソケット
            sent = threading.Event()
            udp.return_value.sendto.side_effect = lambda *args: sent.set()
            window = Console(interface="127.0.0.1", log_dir=folder)
            window.timer.stop()
            try:
                window.pause.setChecked(True)
                with patch.object(window, "link", self.link):
                    window.show_status({})
                    window.waiting_since -= 4
                    window.show_status({})
                    self.assertIn("購読", window.state.text())
                    self.assertIn("Wi-Fi", window.state.toolTip())
                    with patch.object(self.link, "use_relay", True):
                        window.show_status({})
                        self.assertFalse(window.state.toolTip())
                frame = feedback(1)
                frame[29:32] = bytes([24, 25, 26])
                frame[108:112] = bytes([27, 28, 29, 30])
                frame[56] = 12
                frame[2] = calc_feedback_crc8(frame)
                self.link.receive(frame, self.robot, 1)
                window.show_status(self.link.status(1))
                self.assertIn("24 °C", window.power.text())
                self.assertIn("G3  30", window.steer_temps.text())
                self.assertEqual(window.table.item(0, 2).text(), "1.2")
                self.assertEqual(len(window.plot.samples), 1)
                window.views.setCurrentWidget(window.odom_plot)
                self.assertEqual(len(window.odom_plot.samples), 1)
                self.assertFalse(window.odom_plot.grab().isNull())
                window.show_status(self.link.status(2))
                self.assertFalse(window.plot.samples)
                self.assertFalse(window.odom_plot.samples)
                self.assertEqual(window.power.text(), "—")
                self.assertTrue(window.agile.isChecked())
                self.assertTrue(window.tabs.tabText(0).startswith("5 A1"))
                window.fresh = True
                with patch.object(window, "isActiveWindow", return_value=True):
                    body = window.command()
                    self.assertEqual(body[23], 5)
                    self.assertEqual(body[28:32], b"A1" + bytes([255, 153]))
                    self.assertEqual(body[40:43], bytes([1, 0, 150]))
                    self.assertTrue(body[22] & 8)
                    window.profile.setCurrentIndex(window.profile.findData("fast_corner"))
                    body = window.command()
                    self.assertTrue(body[22] & 8)
                    self.assertEqual(body[28:30], b"A2")
                    self.assertEqual(body[45:49], bytes([2, 10, 140, 1]))
                    from host.lib.main_network_log import command_fields
                    self.assertEqual(command_fields(0, bytes([0])+body)[-4:], [2, 2.7, 1, 1])
                    window.profile.setCurrentIndex(0)
                window.agile.setChecked(False)
                self.assertTrue(window.tabs.tabText(0).startswith("3 "))
                with patch.object(window, "isActiveWindow", return_value=True):
                    self.assertEqual(window.command()[23], 3)
                window.connect_link()
                self.assertTrue(sent.wait(1))
                window.clear_log()
                window.disconnect_link()
                sent.clear()
                window.connect_link()
                self.assertTrue(sent.wait(1))
            finally:
                window.close()
                app.processEvents()
            self.assertIsNone(window.recorder.error)
            self.assertEqual(len(list(Path(folder).iterdir())), 1)
            with (window.recorder.path / "commands.csv").open(encoding="utf-8-sig", newline="") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), udp.return_value.sendto.call_count)
            self.assertGreaterEqual(len(rows), 4)
            self.assertEqual(rows[-1]["flags"], "8")
            self.assertEqual(subscription.call_args.args[1:], (0, 0))

    def test_csv_unwritable_parent(self):
        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder) / "file"
            file.touch()
            log = SessionLog(0, file)
            log.close()
            self.assertTrue(log.error)
            self.assertFalse(log.ready)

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
        self.link.update({"action": "start", "rate": 50, "body": cmd}, 10)
        self.assertEqual(self.link.command[22:24], bytes([8, 3]))

    def test_echo_and_stop(self):
        self.link.receive(feedback(200), self.robot, 10)
        cmd = bytearray(64)
        cmd[23] = 5
        cmd[10:12] = bytes([3, 4])
        message = {"action": "start", "rate": 50, "body": cmd}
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
        from host.apps.main_network_gui import Console, QApplication
        app = QApplication.instance() or QApplication([])
        with patch("host.apps.main_network_gui.DualSense") as device:
            device.return_value.name = "DualSense"
            folder = tempfile.TemporaryDirectory()
            self.addCleanup(folder.cleanup)
            window = Console(log_dir=folder.name)
            self.addCleanup(window.close)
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
            self.assertEqual(struct.unpack_from(">HH", frame, 12), (32767 + 5000, 32767 + 3000))
            self.assertEqual(frame[22:24], bytes.fromhex("20 05"))
            self.assertEqual(int.from_bytes(frame[24:26], "big"), 32767 + 3000)
            window.vision.setChecked(True)
            self.assertEqual(window.command()[22], 0x21)
            self.assertEqual(int.from_bytes(frame[8:10], "big"), 49150)
            window.inputs["omega"].setValue(10)
            self.assertEqual(poll(10.29, r1=True)[8:10], frame[8:10])
            self.assertIn("+90.0°", window.vector.text())
            self.assertFalse(window.kicker.isChecked())
            self.assertEqual(poll(10.30, r1=True, cross=True)[10], 0)
            self.assertEqual(poll(10.302, r1=True, circle=True)[11], 20)
            self.assertEqual(poll(10.304, r1=True, square=True)[50:54], b"KCK1")
            self.assertEqual(poll(10.306, r1=True, square=True)[50:54], b"KCK1")
            straight = poll(10.308, r1=True, cross=True)
            self.assertEqual((straight[10], straight[22] & 2), (20, 0))
            self.assertEqual(poll(10.31, r1=True, triangle=True, cross=True)[10], 0)
            self.assertEqual(poll(10.312, r1=True, triangle=True)[10], 0)
            poll(10.314, r1=True)
            chip = poll(10.316, r1=True, triangle=True)
            self.assertEqual((chip[10], chip[22] & 2), (20, 2))
            self.assertEqual(poll(10.318)[50], 0)
            self.assertTrue(window.kicker.isChecked())
            self.assertEqual(poll(10.32, square=True)[50], 0)
            self.assertFalse(window.kicker.isChecked())
            poll(10.34)
            self.assertEqual(poll(10.36, options=True)[22], 16)
            self.assertTrue(poll(10.38, options=True, cross=True)[22] & 8)
            self.assertTrue(poll(10.40, options=True)[22] & 8)
            poll(10.42)
            poll(10.44, options=True)
            window.show_status({})
            self.assertFalse(window.calibrating)
            self.assertTrue(poll(10.46, r1=True)[22] & 8)
            window.fresh = True
            poll(10.48)
            window.agile.setChecked(False)
            poll(10.50, r1=True)
            frame = poll(10.52, r1=True, right_x=24000, right_y=-24000)
            self.assertEqual(frame[23], 3)
            self.assertEqual(int.from_bytes(frame[8:10], "big"), int(32767 * .75))
            self.assertEqual(poll(10.54, r1=True)[8:10], frame[8:10])
            self.assertEqual(int.from_bytes(poll(10.56)[8:10], "big"), 32767)
            window.link = None
            window.close()
            self.assertTrue((window.recorder.path / "feedback.csv").exists())
            self.assertFalse(window.recorder.worker.is_alive())

    def test_no_feedback_only_stops(self):
        cmd = bytearray(64)
        cmd[22:24] = bytes([16, 3])
        self.link.update({"action": "start", "rate": 50, "body": cmd}, 10)
        self.assertEqual(self.link.command[22:24], bytes([8, 3]))

    def test_manual_is_local_only(self):
        self.link.receive(feedback(5), self.robot, 10)
        cmd = bytearray(64)
        cmd[23] = 6
        with self.assertRaises(ValueError):
            self.link.update({"action": "start", "rate": 50, "body": cmd}, 10)
        self.link.tx.sendto.assert_not_called()


class TrackerTabTest(unittest.TestCase):
    """Trackerが無い・使えない環境でもGUIが従来どおり動くことを確認する。"""

    def console(self, **kwargs):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from host.apps.main_network_gui import Console, QApplication
        QApplication.instance() or QApplication([])
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        with patch("host.apps.main_network_gui.DualSense"):
            window = Console(log_dir=folder.name, **kwargs)
        window.timer.stop()
        self.addCleanup(window.close)
        return window

    def test_disabled(self):
        window = self.console()
        window.show_status({})
        self.assertIn("無効", window.tracker_state.text())

    def test_socket_failure(self):
        config = dict(group="224.5.23.2", port=10010, interface_ip="0.0.0.0", team="blue", robot_id=0)
        with patch("host.lib.tracker.open_multicast_socket", side_effect=OSError("no route")):
            window = self.console(tracker=config)
            window.tracker.thread.join(0.1)
            window.show_status({})
            self.assertTrue(window.tracker.status(0).startswith("Tracker 受信エラー") or
                            window.tracker.status(0) == "Tracker 未受信")
            window.show_status({"samples": (), "clock": ()})
