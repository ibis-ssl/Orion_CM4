"""GUIの受信ポートを確保できないときだけ、SSH接続中のRadxaから帰還を中継する。"""

import os
import shlex

from host.lib.fleet.inventory import Host

# Radxaにはファイルを置かない。SSHの接続元でUDPの生存通知を送った端末だけに返す。
REMOTE = """
import os, select, socket, sys, time
peer, _, local, _ = os.environ['SSH_CONNECTION'].split()
machine = int(sys.argv[1])
group = '224.5.20.' + str(100 + machine)
inputs = []
for port in (50100 + machine, 50400 + machine):
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx.bind((group, port))
    rx.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                  socket.inet_aton(group) + socket.inet_aton(local))
    inputs.append(rx)
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
tx.bind((local, 0))
tx.connect((peer, int(sys.argv[2])))
tx.setblocking(False)
print(tx.getsockname()[1], flush=True)
expires = time.monotonic() + 5
active = False
batch = bytearray()
while time.monotonic() < expires:
    timeout = max(0, deadline - time.monotonic()) if batch else .25
    for s in select.select([0, tx, *inputs], [], [], timeout)[0]:
        if s == 0:
            sys.exit()
        if s == tx:
            if s.recv(32) == b'feedback':
                active = True
                expires = time.monotonic() + 5
            continue
        data, source = s.recvfrom(2048)
        if active and source[0] == local and len(data) in (8, 12, 24, 48, 128):
            if not batch:
                deadline = time.monotonic() + .002
            batch.append(len(data))
            batch.extend(data)
    if batch and (len(batch) >= 212 or time.monotonic() >= deadline):
        try:
            tx.send(batch)
        except BlockingIOError:
            pass
        batch.clear()
"""


def relay(machine, address, sock, password, closed, events):
    """SSH接続の待機や再認証を50 Hzの指令送信から分離する。"""
    try:
        from paramiko import AuthenticationException, SSHException

        from host.lib.fleet.ssh import PASSWORD_ENV_VAR, connect
    except ImportError:
        events.put(("error", "SSH中継には uv run --extra main-gui main-network-gui を使用してください"))
        return
    host = Host(machine, address, ssh_user="radxa")
    try:
        credential = password or os.environ.get(PASSWORD_ENV_VAR)
        with connect(host, password=credential, timeout=5) as client:
            args = [str(machine), str(sock.getsockname()[1])]
            command = shlex.join(["python3", "-u", "-c", REMOTE, *args])
            stdin, stdout, _stderr = client.exec_command(command, timeout=12)
            port = int(stdout.readline())
            if closed.is_set():
                return
            sock.connect((address, port))
            while not closed.is_set():
                if stdout.channel.exit_status_ready():
                    raise OSError("Radxaの帰還中継が終了しました")
                sock.send(b"feedback")
                closed.wait(1)
            stdin.close()
    except AuthenticationException:
        events.put(("auth", "RadxaのSSHパスワードを入力してください"))
    except SSHException as exc:
        if "No authentication methods available" in str(exc):
            events.put(("auth", "RadxaのSSHパスワードを入力してください"))
        else:
            events.put(("error", f"SSH中継の接続失敗  {exc}"))
    except (OSError, EOFError, ValueError) as exc:
        events.put(("error", f"帰還中継の失敗  {exc}"))
