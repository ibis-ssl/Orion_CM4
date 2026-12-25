"""PCからA7Zへ検証済みパッケージを送り、SSH切断後もSub更新を継続する。"""
import argparse
from getpass import getpass
from pathlib import Path
import secrets
import shlex

import paramiko

if __package__:
    from . import atlas_sub_can
else:
    import atlas_sub_can


def execute(client, password, action, package):
    if action not in ("info", "plan", "apply") or (action == "info") != (package is None):
        raise ValueError("info takes no package; plan/apply require AtlasSubBoard.asb")
    if package is not None:
        atlas_sub_can.validate(package)
    work = "/home/radxa/sub-" + secrets.token_hex(8)
    with client.open_sftp() as ftp:
        ftp.mkdir(work, mode=0o700)
        for name in ("atlas_sub_spi.py", "atlas_sub_can.py"):
            ftp.put(str(Path(__file__).with_name(name)), work + "/" + name)
        if package is not None:
            with ftp.file(work + "/image.asb", "wb") as dest:
                dest.write(package)
    # 固定のユニット名で二重実行を防ぎ、更新プログラムは一般ユーザーで実行する。
    arg = action + (" image.asb" if package is not None else "")
    script = f"""set -e
systemctl is-active --quiet atlas-spi
systemctl stop atlas-spi
trap 'systemctl start atlas-spi' EXIT
sleep .5
cd {work}
runuser -u radxa -- /usr/bin/python3 -Bu atlas_sub_spi.py {arg}
"""
    command = ("sudo -S -p '' systemd-run --wait --collect --unit=atlas-sub-update "
               f"-p SyslogIdentifier={work.split('/')[-1]} "
               "/bin/bash -c " + shlex.quote(script))
    stdin, stdout, stderr = client.exec_command(command, timeout=180)
    stdin.write(password + "\n")
    stdin.flush()
    stdin.channel.shutdown_write()
    result = stdout.channel.recv_exit_status()
    print(stderr.read().decode(errors="replace").strip())
    auth, log, _ = client.exec_command(
        f"sudo -S -p '' journalctl -b -t {work.split('/')[-1]} -o cat --no-pager")
    auth.write(password + "\n")
    auth.flush()
    auth.channel.shutdown_write()
    lines = log.read().decode(errors="replace").splitlines()
    print("\n".join(lines))
    if result:
        raise RuntimeError("Sub update job failed: check atlas-sub-update journal")
    with client.open_sftp() as ftp:
        for name in ftp.listdir(work):
            if name in ("atlas_sub_spi.py", "atlas_sub_can.py", "image.asb"):
                ftp.remove(work + "/" + name)
        if not ftp.listdir(work):
            ftp.rmdir(work)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["info", "plan", "apply"])
    parser.add_argument("package", nargs="?", type=Path)
    parser.add_argument("--host", default="192.168.20.100")
    args = parser.parse_args()
    data = args.package.read_bytes() if args.package else None
    with paramiko.SSHClient() as client:
        client.load_host_keys(str(Path.home() / ".ssh/known_hosts"))
        password = getpass("radxa SSH/sudo password: ")
        client.connect(args.host, username="radxa", password=password, timeout=8)
        execute(client, password, args.action, data)


if __name__ == "__main__":
    main()
