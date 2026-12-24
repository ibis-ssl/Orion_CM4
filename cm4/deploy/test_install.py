"""一時ディレクトリ内でsystemdの起動失敗と更新前の構成への復帰を検証する。"""
import shutil
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from cm4.deploy import install
from cm4.deploy.device import API, DIRECT, TARGET, WIFI, render, resolve


class InstallTest(unittest.TestCase):
    def test_restore(self):
        for profile in ("atlas-zero", "orion-cm4"):
            with self.subTest(profile=profile), tempfile.TemporaryDirectory() as d:
                root = Path(d)
                units = root / "units"
                stage = root / "stage"
                binaries = root / "cm4/bin"
                for directory in (units, stage, binaries):
                    directory.mkdir(parents=True)
                config = resolve(dict(machine_no=0, profile=profile))
                entry = TARGET if profile == "atlas-zero" else API
                names = [TARGET, *DIRECT] if entry == TARGET else [API]
                camera = root / "cm4/camera/dist/cam_server_v3"
                camera.parent.mkdir(parents=True)
                camera.touch()
                for name in names:
                    (units / name).write_text("old unit")
                for name in ("robot_feedback.out", "ai_cmd_v2.out"):
                    (binaries / name).write_text("old binary")
                    (stage / name).write_text("new binary")
                    (stage / name).chmod(0o755)

                def run(args, **kwargs):
                    if args[0] == "install":
                        shutil.copy2(args[-2], args[-1])
                    else:
                        self.assertEqual(args[0], "systemctl")
                    return Mock(returncode=0)

                def fail(_):
                    self.assertEqual((binaries / "ai_cmd_v2.out").read_text(), "new binary")
                    self.assertNotEqual((units / entry).read_text(), "old unit")
                    raise RuntimeError("startup failed")

                with patch.multiple(install, ROOT=root, SYSTEM=units, checked=lambda: config,
                                    active=lambda name: name in names, verify=fail), \
                        patch.object(install.subprocess, "run", side_effect=run) as commands, \
                        patch.object(install.shutil, "chown"):
                    with self.assertRaisesRegex(RuntimeError, "startup failed"):
                        install.install(stage, "root")
                    self.assertEqual(commands.call_args.args[0], ["systemctl", "start", entry])
                for file in binaries.iterdir():
                    self.assertEqual(file.read_text(), "old binary")
                for name in names:
                    self.assertEqual((units / name).read_text(), "old unit")
                self.assertFalse((units / WIFI).exists(), "起動に失敗したら、追加した unit も残さない")

    def test_wifi_service_only_on_cm4(self):
        for profile, expected in (("orion-cm4", True), ("atlas-zero", False)):
            units = render(resolve(dict(machine_no=0, profile=profile)), "ibis", "/home/ibis", "/home/ibis/Orion_CM4")
            self.assertEqual(WIFI in units, expected)

    def test_wifi_service_failure_does_not_fail_deploy(self):
        failure = install.subprocess.CalledProcessError(1, "systemctl")
        with patch.object(install, "systemctl", side_effect=failure) as command:
            install.enable_wifi_service()
        command.assert_called_once_with("enable", WIFI)
