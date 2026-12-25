"""PCの更新対象選択、保守ジョブの起動と復帰確認を機体なしで試験する。"""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

from host.apps import atlas_update as app


class TestAtlasUpdate(unittest.TestCase):
    def test_select_apps_only(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            args = SimpleNamespace(target="all", build=False, main_repo=root, steer_repo=root,
                                   power_repo=root, sub_repo=root, package=None)
            for name in ("build/slot0/app.bin", "build/slot1/app.bin", "Debug/F303_boost_app.bin",
                         "build/Release/G474_SWCLDvier.bin", "build/can/9/AtlasSubBoard.asb",
                         "build/can/10/AtlasSubBoard.asb", "build/atlas-factory.bin"):
                path = root/name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(name.encode())
            files = app.artifacts(args)
            self.assertEqual(set(files), set(app.TARGETS["all"]))
            self.assertEqual(files["steer0"], files["steer1"])
            self.assertIn(b"/10/", files["sub"])
            self.assertNotIn(b"build/atlas-factory.bin", files.values())
            args.target = "steer1"
            self.assertEqual(list(app.artifacts(args)), ["steer1"])

    def test_reject_unknown_target_before_upload(self):
        client = MagicMock()
        for action, images in [("info", {"main_a": b"a"}), ("apply", {}),
                               ("apply", {"boot": b"b"}), ("erase", {"main_a": b"a"})]:
            with self.assertRaises(ValueError):
                app.execute(client, "", action, images)
        client.open_sftp.assert_not_called()

    @patch.object(app, "sudo")
    def test_interrupt_keeps_files(self, sudo):
        client = MagicMock()
        sudo.side_effect = [(1, "", "failure"), (0, "log", "")]
        with self.assertRaises(RuntimeError):
            app.execute(client, "", "apply", {"sub": b"abc"})
        command = sudo.call_args_list[0].args[2]
        self.assertIn("systemd-run --wait --collect", command)
        self.assertIn("systemctl start atlas-spi", command)
        client.open_sftp.return_value.__enter__.return_value.remove.assert_not_called()

    @patch.object(app.socket, "socket")
    def test_stop_verification(self, socket):
        sock = socket.return_value.__enter__.return_value
        commands = []

        def sent(data, addr):
            if addr[1] == 12345:
                expected = app.neutral_command()
                expected[app.CHECK_COUNTER] = data[0]
                self.assertEqual(data, app.build_packet(expected))
                commands.append(data[0])

        def receive(_):
            body = bytes([commands[-1]]) + bytes(124)
            return b"\xab\xeb" + bytes([app.crc8_atm(body)]) + body, ("192.168.20.100", 12360)

        sock.sendto.side_effect = sent
        sock.recvfrom.side_effect = receive
        app.verify_stop(0)
        self.assertEqual(len(set(commands)), 10)
