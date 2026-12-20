"""基板の版照会、更新対象の選択、再起動後の確認を実機なしで試験する。"""
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import mcu_update as u
from mcu_update import at, ab, vr

OLD = u.Version(10, 20)
NEW = u.Version(11, 21)
CAN_OK = 0x3c3c | vr.READY | vr.EXTENDED


def inventory(active=0, **versions):
    return u.Inventory(active, dict.fromkeys((*u.SLOTS, *u.ATLAS, *u.ORION), OLD) | versions, True, True)


def steer_image():
    data = bytearray(2004)
    struct.pack_into("<II", data, 0, 0x20008000, 0x08004081)
    struct.pack_into("<II", data, 512, 0x34444344, 3)
    struct.pack_into("<4sI", data, 1024, b"FWVR", 15)
    return bytes(data)


class InventoryTest(unittest.TestCase):
    @patch.object(u.time, "sleep")
    @patch.object(u.serial, "Serial")
    @patch.object(at, "update_can")
    @patch.object(u, "atlas_info")
    def test_cli_mixed_bootloaders(self, info, send, serial, sleep):
        image = steer_image()
        new = u.identify("atlas", "steer0", image)
        v2 = u.Version(10, 20, v2=True)
        info.side_effect = [inventory(steer1=v2), inventory(steer0=new, steer1=v2),
                            inventory(steer0=new, steer1=new)]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "steer.bin"
            path.write_bytes(image)
            args = ["mcu_update.py", "atlas", "apply", "--port", "mock",
                    "--steer0", str(path), "--steer1", str(path)]
            with patch.object(sys, "argv", args):
                u.main()
        self.assertEqual([(c.args[1], c.kwargs["v2"]) for c in send.call_args_list],
                         [(at.STEER0, False), (at.STEER1, True)])

    @patch.object(u.can, "update_image")
    @patch.object(vr, "read_response")
    def test_cli_one_bldc(self, read, send):
        data = bytearray(steer_image())
        data[512:520] = bytes(8)
        expected = vr.identity(data)
        entries = [(10, 20)] * 6
        entries[3] = expected
        read.side_effect = [(0, 0x3f3f | vr.EXTENDED | vr.CONFIRMED | vr.READY, entries),
                            (0, 0x3f3f | vr.EXTENDED | vr.CONFIRMED | vr.READY,
                             entries[:4] + [expected, entries[5]])]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bldc.bin"
            path.write_bytes(data)
            args = ["mcu_update.py", "orion", "apply", "--port", "mock",
                    "--bldc-can1", str(path), "--bldc-can2", str(path)]
            with patch.object(sys, "argv", args):
                u.main()
        send.assert_called_once_with("mock", bytes(data), 0, False, 255, 17)

    def test_legacy_orion_missing_peripheral(self):
        for name in u.ORION:
            inv = inventory(**{name: None})
            inv.ready = None
            with self.assertRaises(RuntimeError):
                u.plan("orion", inv, dict(main_a=NEW, main_b=NEW))

    def test_skip_inactive_and_same(self):
        for machine in ("atlas", "orion"):
            self.assertEqual(u.plan(machine, inventory(main_b=None),
                                    dict(main_a=OLD, main_b=NEW, power=OLD)), [])
            self.assertEqual(u.plan(machine, inventory(1, main_a=None),
                                    dict(main_a=NEW, main_b=OLD)), [])

    def test_order_and_mixed_versions(self):
        main = dict(main_a=NEW, main_b=NEW, power=NEW)
        self.assertEqual(u.plan("atlas", inventory(), dict(main, steer0=OLD, steer1=NEW)),
                         ["main", "steer1", "power"])
        self.assertEqual(u.plan("orion", inventory(), dict(main, sub=NEW, bldc_can2=NEW)),
                         ["sub", "bldc_can2", "power", "main"])

    def test_unknown_blocks_before_first_write(self):
        write = Mock()
        with self.assertRaises(RuntimeError):
            u.execute("atlas", lambda: inventory(power=None), write, {}, dict(steer0=NEW, power=NEW), True)
        write.assert_not_called()

    def test_plan_never_writes(self):
        write = Mock()
        u.execute("atlas", inventory, write, {}, dict(steer1=NEW), False)
        write.assert_not_called()

    def test_verify_before_next_write(self):
        write = Mock()
        with self.assertRaises(RuntimeError):
            u.execute("atlas", inventory, write, {}, dict(steer0=NEW, power=NEW), True)
        self.assertEqual(write.call_count, 1)

    def test_changed_slot_success(self):
        write = Mock()
        read = Mock(side_effect=[inventory(), inventory(1, main_b=NEW)])
        u.execute("atlas", read, write, {}, dict(main_a=NEW, main_b=NEW), True)
        self.assertEqual(write.call_count, 1)

    def test_atlas_version_query(self):
        active = at.Reply(0, 4, 0, 1, 1250, 0, 0, 20, 9)
        good = at.Reply(0, 3, 0, 0, 1250, 0, 0, 20, 10)
        link = Mock()
        link.ask.side_effect = [active, good, good, good, good._replace(state=0),
                                good, good._replace(step=1), good, good, good, good._replace(size=0)]
        inv = u.atlas_info(link)
        self.assertIsNone(inv.versions["main_b"])
        self.assertTrue(inv.versions["steer0"].v2)
        self.assertFalse(inv.versions["steer1"].v2)
        self.assertEqual(inv.versions["power"], OLD)
        self.assertEqual([c.args for c in link.ask.call_args_list[1::2]],
                         [(n, 9, s) for n, s in [(0, 0), (0, 1), (1, 0), (2, 0), (3, 0)]])

    def test_wrong_image(self):
        for machine, name in [("atlas", "power"), ("orion", "sub"), ("atlas", "main_b")]:
            with self.assertRaises(ValueError):
                u.identify(machine, name, steer_image())

    def test_v2_commit_once(self):
        image = steer_image()
        identity = u.identify("atlas", "steer0", image)
        received = bytearray()
        ops = []
        def ask(target, op, offset=0, data=b""):
            ops.append(op)
            if op == at.BEGIN_V2:
                self.assertEqual(struct.unpack("<II", data), (identity.crc, identity.build))
            if op == at.DATA:
                self.assertEqual(offset, len(received))
                received.extend(data)
            done = op == at.COMMIT
            return at.Reply(0, at.DONE if done else at.STAGING, 0, 0, len(image),
                            len(received), len(received), identity.crc, identity.build)
        at.update_can(Mock(ask=ask), 1, image, v2=True)
        self.assertEqual(ops[0], 11)
        self.assertEqual(ops.count(at.COMMIT), 1)
        self.assertEqual(received, image)

    def test_v2_refusal_no_legacy_retry(self):
        link = Mock()
        link.ask.side_effect = RuntimeError("refused")
        with self.assertRaises(RuntimeError):
            at.update_can(link, 2, steer_image(), v2=True)
        self.assertEqual(link.ask.call_count, 1)

    @patch.object(vr, "read_response")
    def test_orion_masks(self, read):
        read.return_value = (1, CAN_OK | vr.PENDING | 2, [(10, 20)] * 6)
        inv = u.orion_info("port")
        self.assertFalse(inv.confirmed)
        self.assertEqual(inv.versions["main_b"], OLD)
        with self.assertRaises(RuntimeError):
            u.plan("orion", inv, {"power": NEW})
        read.return_value = (0, 0x3f3f, [(10, 20)] * 6)
        self.assertIsNone(u.orion_info("port").ready)

    @patch.object(ab.time, "sleep")
    @patch.object(ab, "write_legacy_slow")
    @patch.object(ab.serial, "Serial")
    @patch.object(vr, "read_response")
    def test_confirm_requires_both_reads(self, read, serial, send, sleep):
        pending = (0, CAN_OK | vr.PENDING | 1, [(10, 20)] * 6)
        confirmed = (0, CAN_OK | vr.CONFIRMED | 0x101, [(10, 20)] * 6)
        read.side_effect = [pending, confirmed]
        ab.confirm_running_slot("port", 0, (10, 20))
        send.assert_called_once_with(serial.return_value, 5)
        read.side_effect = [pending, pending]
        with self.assertRaises(RuntimeError):
            ab.confirm_running_slot("port", 0, (10, 20))

    @patch.object(ab, "write_legacy_slow")
    @patch.object(vr, "read_response")
    def test_no_confirm_on_invalid_input(self, read, send):
        for masks, slot, entry in [(0x3f3f, 0, (10, 20)), (CAN_OK | vr.PENDING | 1, 1, (10, 20)),
                                   (CAN_OK | vr.PENDING | 1, 0, (10, 21))]:
            read.return_value = (slot, masks, [entry] * 6)
            with self.assertRaises(RuntimeError):
                ab.confirm_running_slot("port", 0, (10, 20))
        send.assert_not_called()

    @patch.object(ab.time, "sleep")
    @patch.object(ab, "write_legacy_slow")
    @patch.object(vr, "read_response")
    def test_missing_peripheral(self, read, send, sleep):
        for bit in range(2, 6):
            read.return_value = (0, (CAN_OK | vr.PENDING | 1) ^ (0x100 << bit), [(10, 20)] * 6)
            with patch.object(ab.time, "monotonic", side_effect=[0, 1, 16]):
                with self.assertRaises(TimeoutError):
                    ab.confirm_running_slot("port", 0, (10, 20))
        send.assert_not_called()
