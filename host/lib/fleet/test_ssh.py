# このファイルは cm4-fleet の鍵認証で、agent の鍵の試行順を検査する。
# agent に鍵が多いと sshd の MaxAuthTries を使い切る不具合の回帰テスト。
import base64
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from host.lib.fleet import ssh


class FakeKey:
    def __init__(self, blob):
        self._blob = blob

    def asbytes(self):
        return self._blob


class IdentityAgentKeysTest(unittest.TestCase):
    def test_default_identity_key_is_tried_before_other_agent_keys(self):
        blobs = [bytes([i]) * 8 for i in range(9)]
        agent_keys = [FakeKey(b) for b in blobs]  # 正しい鍵は 8 番目
        with tempfile.TemporaryDirectory() as home:
            sshdir = Path(home, ".ssh")
            sshdir.mkdir()
            (sshdir / "id_ed25519.pub").write_text(
                "ssh-ed25519 " + base64.b64encode(blobs[7]).decode() + " me\n", encoding="utf-8")
            with mock.patch.dict("os.environ", {"HOME": home}), \
                    mock.patch.object(ssh.paramiko, "Agent") as agent:
                agent.return_value.get_keys.return_value = agent_keys
                keys = ssh._identity_agent_keys()
        self.assertEqual([k.asbytes() for k in keys], [blobs[7]])

    def test_agent_failure_returns_no_keys(self):
        with mock.patch.object(ssh.paramiko, "Agent", side_effect=RuntimeError("no agent")):
            self.assertEqual(ssh._identity_agent_keys(), [])


if __name__ == "__main__":
    unittest.main()
