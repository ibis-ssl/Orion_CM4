"""Atlasの対象照合、フレーム破損、ブロック境界と完了判定を実機なしで検証する。"""
import struct
import unittest
from unittest.mock import Mock

if __package__:
    from . import atlas_updater as u
else:
    import atlas_updater as u


def image(base, power=False):
    buf = bytearray(1832)
    struct.pack_into("<II", buf, 0, 0x20008000, base+101)
    if power:
        struct.pack_into("<4sI", buf, 1024, b"FWVR", 42)
    else:
        struct.pack_into("<II", buf, 512, 0x34444344, 3)
    return bytes(buf)


class AtlasTest(unittest.TestCase):
    def test_info_during_recovery(self):
        idle = u.Reply(0, 0, 0, 0, 0, 0, 0, 0, 0)
        for state in (u.STAGING, u.RUNNING, u.FAILED):
            link = Mock()
            link.ask.side_effect = [idle._replace(state=state, step=23), idle, idle]
            u.show_can_status(link)
            self.assertEqual([c.args for c in link.ask.call_args_list], [(1,), (2,), (3,)])

    def test_frame(self):
        b = u.frame(2, u.DATA, 65535, 896, bytes(range(48)))
        self.assertEqual(len(b), 72)
        self.assertEqual(b[:10], b"\xfeFWUP\x02\x02\xff\xff\x30")
        self.assertEqual(b[62:67], b"ATJ13")
        self.assertEqual(struct.unpack_from("<I", b, 67)[0], u.ab.crc32c(b[:67]))
        self.assertEqual(b[-1], sum(b[:-1]) & 255)
        with self.assertRaises(ValueError):
            u.frame(0, 0, 1, 0, bytes(49))

    def test_corrupt_and_stale(self):
        port = Mock(in_waiting=10)
        link = u.Link(port)
        link.seq = 5
        head = struct.pack("<4sBBH4B5I", b"ATU1", 0, 0, 6, 0, 4, 1, 1, 1234, 0, 0, 888, 3)
        good = head + struct.pack("<I", u.ab.crc32c(head))
        port.read.side_effect = [b"xyz"+head+bytes(4), good[:6]+bytes(2)+good[8:], good[:4], good[4:]]
        self.assertEqual(link.ask(0).crc, 888)

    def test_wrong_board(self):
        for target in (1, 2, 3):
            with self.assertRaises(ValueError):
                u.describe(target, image(0x08004000, target != 3))
        a = bytearray(image(0x08008000))
        with self.assertRaises(ValueError):
            u.validate_main(a, 0)
        a[1024:1032] = b"ATLASJ13"
        u.validate_main(a, 0)
        with self.assertRaises(ValueError):
            u.validate_main(a, 1)

    def test_power(self):
        data = image(0x08004000, True)
        crc, build = u.describe(3, data)
        received = bytearray()
        blocks = []
        def ask(target, op, offset=0, part=b""):
            self.assertEqual(target, 3)
            if op == u.DATA:
                self.assertEqual(offset, len(received))
                received.extend(part)
            if op == u.COMMIT:
                blocks.append(len(received))
            done = blocks and blocks[-1] == len(data)
            return u.Reply(0, u.DONE if done else u.STAGING, 0, 0, len(data),
                           len(received)-(blocks[-1] if blocks else 0),
                           blocks[-1] if blocks else 0, crc, build)
        u.update_can(Mock(ask=ask), 3, data)
        self.assertEqual(data, received)
        self.assertEqual(blocks, [896, 1792, 1832])

    def test_missing_confirmation(self):
        link = Mock()
        link.ask.return_value = u.Reply(0, 4, 0, 1, 1, 0, 0, 0, 0)
        with self.assertRaises(RuntimeError):
            u.update_can(link, 1, image(0x08004000))
