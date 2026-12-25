"""SPI保守転送の破損・番号違い・更新省略とブートからの復帰を実機なしで検査する。"""
import struct
import unittest
from unittest.mock import Mock

if __package__:
    from . import atlas_sub_spi as spi
else:
    import atlas_sub_spi as spi


class SubTest(unittest.TestCase):
    def test_poll(self):
        bus = spi.SpiBus.__new__(spi.SpiBus)
        bus.seq = 15

        def reply(seq):
            body = struct.pack("<4sIH8s10x", b"SUBR", seq, 0x611, spi.sub.APP)
            return body + struct.pack("<I", spi.sub.crc32c(body))

        bus.exchange = Mock(side_effect=[bytes(32), reply(15), reply(16)[:28] + bytes(4), reply(16)])
        self.assertEqual(bus.query(), spi.sub.APP)
        self.assertEqual(bus.exchange.call_count, 4)

    def test_plan_and_equal(self):
        for apply, build in [(False, 5), (True, 4)]:
            bus = Mock()
            bus.query.side_effect = [spi.sub.APP, (4, 7)]
            spi.update(bus, (b"app", build, 7), apply)
            bus.transfer.assert_not_called()
            bus.send.assert_called_once_with(0, bytes(8))

    def test_recover(self):
        bus = Mock()
        bus.query.side_effect = [spi.sub.BOOT, (0, 0), spi.sub.BOOT, spi.sub.APP, (4, 7)]
        spi.update(bus, (b"app", 4, 7), True)
        bus.transfer.assert_called_once_with(b"app", 7)
        bus.send.assert_called_once_with(0, bytes(8))

    def test_mismatch(self):
        bus = Mock()
        bus.query.side_effect = [spi.sub.APP, (1, 2), spi.sub.BOOT, spi.sub.APP, (3, 8)]
        with self.assertRaisesRegex(RuntimeError, "mismatch"):
            spi.update(bus, (b"app", 4, 7), True)
