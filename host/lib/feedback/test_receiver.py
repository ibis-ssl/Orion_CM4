# このファイルは共通フィードバックのCRCとUDP同期値による機体判別を検証する。
import math
import unittest
from unittest.mock import MagicMock, patch

from host.lib.feedback.packet import calc_feedback_crc8
from host.lib.feedback.receiver import (
    DEFAULT_INTERFACE_IP,
    build_subscribe_packet,
    decode_feedback_packet,
    packet_to_dict,
    resolve_feedback_interface_ip,
)


def make_frame(sync1: int) -> bytes:
    frame = bytearray(128)
    frame[:2] = bytes((0xAB, sync1))
    frame[3] = 42
    frame[2] = calc_feedback_crc8(frame)
    return bytes(frame)


class CommonFeedbackTest(unittest.TestCase):
    def test_interface_ip_uses_route_to_target_machine(self) -> None:
        sock = MagicMock()
        sock.getsockname.return_value = ("192.168.20.176", 49152)
        with patch("host.lib.feedback.receiver.socket.socket", return_value=sock):
            self.assertEqual(resolve_feedback_interface_ip(4), "192.168.20.176")
        sock.connect.assert_called_once_with(("192.168.20.104", 8000))
        sock.close.assert_called_once()

    def test_interface_ip_explicit_override_skips_route_probe(self) -> None:
        with patch("host.lib.feedback.receiver.socket.socket") as socket_factory:
            self.assertEqual(resolve_feedback_interface_ip(4, " 192.168.20.200 "), "192.168.20.200")
        socket_factory.assert_not_called()

    def test_interface_ip_falls_back_when_route_probe_fails(self) -> None:
        sock = MagicMock()
        sock.connect.side_effect = OSError("no route")
        with patch("host.lib.feedback.receiver.socket.socket", return_value=sock):
            self.assertEqual(resolve_feedback_interface_ip(4), DEFAULT_INTERFACE_IP)
        sock.close.assert_called_once()

    def test_udp_type_marker_does_not_change_crc(self) -> None:
        orion = decode_feedback_packet(make_frame(0xEA))
        four_ws = decode_feedback_packet(make_frame(0xEB))
        self.assertEqual(orion.crc8, four_ws.crc8)
        self.assertTrue(orion.is_crc_valid)
        self.assertTrue(four_ws.is_crc_valid)
        self.assertEqual(packet_to_dict(orion)["machine_type"], "orion")
        self.assertEqual(packet_to_dict(four_ws)["machine_type"], "4ws")

    def test_missing_steering_is_an_invalid_axis_on_4ws_only(self) -> None:
        data = bytearray(make_frame(0xEB))
        data[100:102] = b"\xff\xff"
        data[2] = calc_feedback_crc8(data)
        packet = decode_feedback_packet(bytes(data))
        self.assertTrue(packet.is_crc_valid)
        self.assertTrue(math.isnan(packet.steering_angle[0]))
        self.assertIsNone(packet_to_dict(packet)['steering_angle'][0])
        self.assertEqual(packet.to_bytes(), bytes(data))
        data[1] = 0xEA
        with self.assertRaises(ValueError):
            decode_feedback_packet(bytes(data))

    def test_manual_type_must_match_udp_marker(self) -> None:
        with self.assertRaisesRegex(ValueError, "unexpected feedback sync bytes"):
            decode_feedback_packet(make_frame(0xEA), "4ws")
        with self.assertRaisesRegex(ValueError, "unknown feedback sync bytes"):
            decode_feedback_packet(bytes(128))


if __name__ == "__main__":
    unittest.main()


class SubscribePacketTest(unittest.TestCase):
    def test_layout_matches_spec(self) -> None:
        packet = build_subscribe_packet(5)
        self.assertEqual(len(packet), 6)
        self.assertEqual(packet[:2], bytes((0xAB, 0x5B)))
        self.assertEqual(packet[3:], bytes((1, 5, 0)))

    def test_crc_matches_cm4_encoder(self) -> None:
        # C++ 側 (feedback_subscribers.h) と同じ CRC-8/ATM。ttl=5 の期待値を固定する。
        crc = 0
        for value in (1, 5, 0):
            crc ^= value
            for _ in range(8):
                crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
        self.assertEqual(build_subscribe_packet(5)[2], crc)

    def test_ttl_range(self) -> None:
        self.assertEqual(build_subscribe_packet(0)[4], 0)
        with self.assertRaises(ValueError):
            build_subscribe_packet(61)

    def test_relay_remote_script_is_valid_python(self) -> None:
        from host.lib.feedback.relay import REMOTE

        compile(REMOTE, "relay_remote", "exec")

