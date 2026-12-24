"""構成別の起動設定と配備前照合を機体へ接続せずに検証する。"""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from cm4.deploy.device import API, DIRECT, TARGET, WIFI, render, resolve
from host.lib.fleet import deploy, inventory


class Profiles(unittest.TestCase):
    def setUp(self):
        self.host = inventory.Host(0, "192.168.20.100", "radxa", profile="atlas-zero")
        self.cfg = inventory.deployment_profile(self.host)

    def test_direct(self):
        units = render(self.cfg, "radxa", "/home/radxa", "/home/radxa/Orion_CM4")
        self.assertEqual(set(units), {TARGET, *DIRECT})
        self.assertIn("-n 100", units[DIRECT[0]])
        self.assertIn("--machine atlas", units[DIRECT[1]])
        self.assertIn("--robot-id 0", units[DIRECT[1]])
        for key in DIRECT:
            self.assertIn("/dev/ttyAML1", units[key])
            self.assertNotIn("/home/ibis", units[key])

    def test_api(self):
        config = resolve(dict(machine_no=3, profile="orion-cm4", interface="wifi1"))
        units = render(config, "ibis", "/home/ibis", "/home/ibis/Orion_CM4")
        self.assertEqual(set(units), {API, WIFI})
        self.assertIn("INTERFACE=wifi1", units[API])
        self.assertIn("ORION_MACHINE_NO=3", units[API])
        self.assertIn("/dev/serial0", units[API])

    def test_disabled_and_invalid(self):
        for profile, number in [("atlas-cubie-a7z", 0), ("atlas-zero", 11), ("../x", 0)]:
            with self.assertRaises(ValueError):
                resolve(dict(profile=profile, machine_no=number))
        with self.assertRaises(ValueError):
            inventory.deployment_profile(inventory.Host(-1, "192.168.20.100"))
        with self.assertRaises(ValueError):
            inventory.deployment_profile(inventory.Host(1, "192.168.20.100"))

    def test_duplicate(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "hosts.json"
            for row in [dict(machine_no=0), dict(machine_no=1, ip=self.host.ip)]:
                path.write_text(json.dumps({"hosts": [dict(machine_no=0), row]}))
                with self.assertRaises(ValueError):
                    inventory.load_inventory(path)

    @patch.object(deploy.ssh, "run")
    def test_state(self, run):
        for states, expected in [("active\nactive", "Running"), ("active\ninactive", "Degraded"),
                                 ("inactive\ninactive", "Stopped"), ("", "Degraded")]:
            run.return_value.stdout = states
            self.assertEqual(deploy.service_state(None, self.host, self.cfg), expected)

    @patch.object(deploy.ssh, "sftp_put_atomic")
    @patch.object(deploy.ssh, "connect", return_value=Mock())
    @patch.object(deploy.ssh, "sftp_get_text")
    def test_force_never_bypasses_identity(self, read, connect, put):
        for value in [None, '{"machine_no":0,"profile":"orion-cm4"}',
                      '{"machine_no":2,"profile":"atlas-zero"}']:
            read.return_value = value
            result = deploy.deploy_one(self.host, None, "abc", "HEAD", False, force=True)
            self.assertFalse(result.ok)
            self.assertEqual(result.stage, "preflight")
        put.assert_not_called()
