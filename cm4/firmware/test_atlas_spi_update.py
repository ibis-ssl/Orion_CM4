"""J15の応答照合、非実行側への書込み、復旧対象の制限を機体なしで試験する。"""
import struct
import unittest
from unittest.mock import Mock, patch

if __package__:
    from . import atlas_spi_update as u
else:
    import atlas_spi_update as u


def image(slot, build=1):
    data = bytearray(0x423)
    struct.pack_into("<II", data, 0, 0x20020000, (0x08008000, 0x08040000)[slot]+1)
    struct.pack_into("<12sI4s", data, 0x400, b"ATLASJ13BID1", build, b"AFW1")
    return bytes(data)


def reply(q, data):
    b = struct.pack("<4s8sH2x220s", b"AFWR", q[4:12], len(data), data)
    return b + struct.pack("<I", u.crc32c(b))


class TestSpiUpdate(unittest.TestCase):
    def test_crc_and_sizes(self):
        self.assertEqual(u.crc32c(b"123456789"), 0xe3069283)
        for n in (0, 1, 216):
            p = u.packet(0, u.DATA, 65535, 216, bytes(n))
            self.assertEqual(len(p), 240)
            self.assertEqual(u.at.ab.crc32c(p[:-4]), int.from_bytes(p[-4:], "little"))
        for op, n in ((u.DATA, 217), (u.at.DATA, 49)):
            with self.assertRaises(ValueError):
                u.packet(0, op, 1, 0, bytes(n))

    def test_stale_and_corrupt(self):
        q = u.packet(0, u.INFO, 44)
        r = reply(q, struct.pack("<4BI", 0, 1, 0, 3, 50))
        self.assertEqual(u.decode(r, q), (0, 1, 0, 3, 50))
        self.assertIsNone(u.decode(r, u.packet(0, u.INFO, 45)))
        for i in (0, 4, 5, 8, 12, 16, 236):
            bad = bytearray(r)
            bad[i] ^= 1
            self.assertIsNone(u.decode(bad, q))

    def test_app_reply(self):
        q = u.packet(0, 0, 22)
        data = b"ATU1" + q[4:8] + struct.pack("<4B5I", 0, 4, 1, 1, 120000, 0, 0, 123, 42)
        valid = data + struct.pack("<I", u.crc32c(data))
        self.assertEqual(u.decode(reply(q, valid), q).build, 42)
        self.assertIsNone(u.decode(reply(q, data+bytes(4)), q))

    def test_pair(self):
        a, b = image(0), image(1)
        u.check_images(dict(main_a=a, main_b=b))
        for images in (dict(main_a=a), dict(main_a=a, main_b=a),
                       dict(main_a=a, main_b=image(1, 2)),
                       dict(main_a=a.replace(b"AFW1", b"xxxx"), main_b=b)):
            with self.assertRaises(ValueError):
                u.check_images(images)

    @patch.object(u.time, "sleep")
    def test_inactive_only(self, sleep):
        link = Mock()
        before = u.at.Reply(0, 4, 0, 1, 100, 0, 0, 42, 40)
        images = dict(main_a=image(0), main_b=image(1))
        written = bytearray()

        def ask(target, op, offset=0, data=b""):
            if op == u.INFO:
                return 0, 1, 0, 1, 41
            if op == u.BEGIN:
                self.assertEqual(data[0], 1)
            if op == u.DATA:
                self.assertEqual(offset, len(written))
                self.assertEqual(offset % 8, 0)
                written.extend(data)
                return 0, 1, 1, 0, len(written)
            if op == u.FINALIZE:
                return 0, 1, 3, 0, len(written)

        link.ask.side_effect = ask
        self.assertEqual(u.install(link, images, before), 1)
        self.assertEqual(written, images["main_b"])
        link.ask.side_effect = [None, (0, 0, 0, 3, 42)]
        with self.assertRaises(RuntimeError):
            u.install(link, images, before)

    def test_timeout_does_not_repeat_begin(self):
        bus = Mock()
        bus.exchange.return_value = u.EMPTY
        link = u.Link(bus)
        with patch.object(u.time, "monotonic", side_effect=[0, 11]):
            with self.assertRaises(TimeoutError):
                link.ask(0, u.BEGIN, data=bytes(12))
        self.assertEqual(bus.exchange.call_count, 1)

    def test_repeat_data_with_identical_sequence(self):
        bus = Mock()
        link = u.Link(bus)
        link.seq = 33
        q = u.packet(0, u.DATA, 34, 0, bytes(216))
        result = reply(q, struct.pack("<4BI", 0, 1, 1, 0, 216))
        bus.exchange.side_effect = [u.EMPTY, u.EMPTY, result]
        with patch.object(u.time, "monotonic", side_effect=[0, 1, 1, 1]):
            self.assertEqual(link.ask(0, u.DATA, data=bytes(216))[4], 216)
        self.assertEqual([c.args[0] for c in bus.exchange.call_args_list], [q, q, u.EMPTY])

    def test_no_confirm_on_wrong_build(self):
        link = Mock()
        images = dict(main_a=image(0), main_b=image(1))
        r = u.at.Reply(0, 3, 0, 0, len(images["main_a"]), 0, 0, u.crc32c(images["main_a"]), 2)
        with patch.object(u.at, "read_version", return_value=r):
            with self.assertRaises(RuntimeError):
                u.confirm(link, images, 0)
        link.ask.assert_not_called()

    def test_update_order(self):
        images = dict(main_a=image(0), main_b=image(1), sub=b"a", steer0=b"b", steer1=b"c", power=b"d")
        expected = {k: u.mcu.Version(1, 2) for k in images if k != "sub"}
        calls = []
        with patch.object(u, "check_images", return_value=expected), patch.object(u, "wait_start"), \
                patch.object(u, "inventory"), patch.object(u, "Link"), patch.object(u.mcu, "plan"), \
                patch.object(u.atlas_sub_can, "validate", return_value=(b"abc", 1, 0)), \
                patch.object(u.sub, "update", side_effect=lambda bus, pkg, apply: calls.append("sub" if apply else "check")), \
                patch.object(u.mcu, "execute", side_effect=lambda *a: calls.append(tuple(a[4]))):
            u.run(None, "apply", images)
        self.assertEqual(calls, ["check", ("main_a", "main_b"), "sub", ("steer0", "steer1", "power")])

    def test_recovery_requires_same_image(self):
        with patch.object(u, "check_images", return_value={"power": u.mcu.Version(1, 2, 3)}), \
                patch.object(u, "Link") as link, patch.object(u.at, "update_can") as update:
            link.return_value.ask.return_value = u.at.Reply(0, 4, 1, 1, 3, 0, 0, 999, 1)
            with self.assertRaises(RuntimeError):
                u.run(None, "recover", {"power": b"abc"})
            update.assert_not_called()
