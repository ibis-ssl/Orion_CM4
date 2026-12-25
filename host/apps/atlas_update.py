"""PCからA7Zにアプリだけを送り、J15経由の更新結果と停止指令の往復を確認する。"""
import argparse
from getpass import getpass
from pathlib import Path
import secrets
import shlex
import shutil
import socket
import subprocess
import sys
import time

import paramiko

from cm4.bridge.packet_codec import CHECK_COUNTER, build_packet
from host.lib.feedback.packet import crc8_atm
from host.lib.feedback.receiver import send_subscribe, subscribe_endpoint
from host.lib.main_network import neutral_command

ROOT = Path(__file__).resolve().parents[2]
FIRMWARE = ROOT / "cm4/firmware"
MODULES = ("atlas_spi_update", "atlas_sub_spi", "atlas_sub_can", "atlas_updater",
           "main_ab_updater", "fw_version_reader", "mcu_update", "sub_can_updater_v2")
TARGETS = {"main": ("main_a", "main_b"), "sub": ("sub",), "steer": ("steer0", "steer1"),
           "power": ("power",), "steer0": ("steer0",), "steer1": ("steer1",)}
TARGETS["all"] = (*TARGETS["main"], "sub", *TARGETS["steer"], "power")


def build_power(root, make):
    # CubeIDEの版によってmake.exeの配置が異なる。指定時も電源repoのビルドと版付けを使う。
    if not make and sys.platform == "win32":
        candidates = Path("C:/ST").glob("STM32CubeIDE_*/STM32CubeIDE/plugins/"
                                       "com.st.stm32cube.ide.mcu.externaltools.make.win32_*/tools/bin/make.exe")
        make = next(iter(sorted(candidates)), None)
    if not make:
        subprocess.run(["pwsh", "-File", "Script/build_application.ps1"], cwd=root, check=True)
        return
    objcopy = shutil.which("arm-none-eabi-objcopy")
    if not objcopy:
        raise FileNotFoundError("arm-none-eabi-objcopy")
    subprocess.run(["pwsh", "-File", "Script/build.ps1", "-MakePath", str(make.resolve())],
                   cwd=root, check=True)
    elf = root/"Debug/F303_boost.elf"
    if not any(line.split()[:3] == ["FLASH", "0x08004000", "0x0001b800"]
               for line in elf.with_suffix(".map").read_text(errors="replace").splitlines()):
        raise ValueError("電源アプリのFlash配置が不正です")
    subprocess.run([sys.executable, "Script/stamp_fw_version.py", "Debug/F303_boost.elf",
                    "--objcopy", objcopy, "--repo", ".", "--target", "power",
                    "--log-dir", "Script/Logs/Build"], cwd=root, check=True)
    subprocess.run([objcopy, "-O", "binary", "Debug/F303_boost.elf", "Debug/F303_boost_app.bin"],
                   cwd=root, check=True)
    subprocess.run([sys.executable, "Script/generate_boot_metadata.py",
                    "Debug/F303_boost_app.bin", "Debug/F303_boost_app.metadata.bin"],
                   cwd=root, check=True)


def artifacts(args):
    if args.target == "info":
        return {}
    names = TARGETS[args.target]
    main = args.main_repo
    steer = args.steer_repo
    sub = args.sub_repo
    power = args.power_repo
    if args.build:
        for name, root, cmd in (
                ("main_a", main, ["pwsh", "-File", "Script/build_atlas.ps1"]),
                ("sub", sub, [sys.executable, "Script/build_can.py"]),
                ("steer", steer, ["pwsh", "-File", "Script/build.ps1", "-Configuration", "Release"])):
            if any(k.startswith(name) for k in names):
                subprocess.run(cmd, cwd=root, check=True)
        if "power" in names:
            build_power(power, args.make)
    paths = {"main_a": main/"build/slot0/app.bin", "main_b": main/"build/slot1/app.bin",
             "power": power/"Debug/F303_boost_app.bin"}
    for k in TARGETS["steer"]:
        paths[k] = steer/"build/Release/G474_SWCLDvier.bin"
    if "sub" in names:
        packages = (p for p in (sub/"build/can").glob("*/AtlasSubBoard.asb")
                    if p.parent.name.isdecimal())
        paths["sub"] = args.package or max(packages, key=lambda p: int(p.parent.name), default=None)
        if not paths["sub"]:
            raise FileNotFoundError("Subの.asbがありません。--build または --package を指定してください")
    return {k: paths[k].read_bytes() for k in names}


def sudo(client, password, command):
    stdin, stdout, stderr = client.exec_command("sudo -S -p '' " + command, timeout=900)
    stdin.write(password + "\n")
    stdin.flush()
    stdin.channel.shutdown_write()
    output = stdout.read().decode(errors="replace")
    error = stderr.read().decode(errors="replace")
    return stdout.channel.recv_exit_status(), output, error


def execute(client, password, action, images):
    if action not in ("info", "plan", "apply", "confirm", "recover") or set(images) - set(TARGETS["all"]):
        raise ValueError("操作または更新対象が不正です")
    if (action == "info") != (not images):
        raise ValueError("info以外は成果物が必要です")
    tag = "atlas-fw-" + secrets.token_hex(8)
    work = "/home/radxa/" + tag
    files = {k+".py": (FIRMWARE/(k+".py")).read_bytes() for k in MODULES}
    files.update({k+".bin": v for k, v in images.items()})
    with client.open_sftp() as ftp:
        ftp.mkdir(work, mode=0o700)
        for name, data in files.items():
            with ftp.file(work+"/"+name, "wb") as dest:
                dest.set_pipelined(True)
                dest.write(data)
    print(f"job={tag} work={work}", flush=True)
    # Sub単体ツールとも排他。SSHが切れてもsystemdで処理と中継復帰を完遂する。
    script = f"""set -eu
systemctl is-active --quiet atlas-spi
systemctl stop atlas-spi
trap 'systemctl start atlas-spi' EXIT
sleep 0.7
cd {work}
runuser -u radxa -- /usr/bin/python3 -Bu atlas_spi_update.py {action}
"""
    cmd = ("systemd-run --wait --collect --unit=atlas-sub-update "
           f"-p SyslogIdentifier={tag} /bin/bash -c " + shlex.quote(script))
    result, _, err = sudo(client, password, cmd)
    _, log, _ = sudo(client, password, f"journalctl -b -t {tag} -o cat --no-pager")
    print(log, flush=True)
    if result:
        if "state=4, step=" in log and "RuntimeError: Reply" in log:
            print("CAN更新エラー。給電を維持し、対象と同じFWで復旧してください。")
        raise RuntimeError(f"更新ジョブ失敗。{work} を保持しました。{err}")
    if sudo(client, password, "systemctl is-active --quiet atlas-spi")[0]:
        raise RuntimeError("atlas-spiが復帰していません")
    with client.open_sftp() as ftp:
        for name in files:
            ftp.remove(work+"/"+name)
        ftp.rmdir(work)


def verify_stop(machine):
    ip, _ = subscribe_endpoint(machine)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(.1)
        send_subscribe(sock, machine, 5)
        try:
            cmd = neutral_command()
            start = secrets.randbelow(180) + 1
            matched = 0
            for counter in range(start, start+16):
                cmd[CHECK_COUNTER] = counter
                sock.sendto(build_packet(cmd), (ip, 12345))
                deadline = time.monotonic() + .12
                while time.monotonic() < deadline:
                    try:
                        b, addr = sock.recvfrom(1024)
                    except socket.timeout:
                        continue
                    if (addr[0] == ip and len(b) == 128 and b[:2] == b"\xab\xeb"
                            and b[3] == counter and b[2] == crc8_atm(b[3:])):
                        matched += 1
                        break
                if matched == 10:
                    print("停止指令の応答番号を10件確認しました")
                    return
            raise RuntimeError(f"UDP/SPIの復帰確認不足 {matched}/10")
        finally:
            send_subscribe(sock, machine, 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", choices=("info", *TARGETS))
    parser.add_argument("--machine-no", type=int, choices=range(11), default=0)
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--apply", action="store_true", help="差分を書き込む。省略時は照合のみ")
    actions.add_argument("--recover", action="store_true", help="中断したステアV2または電源の同一FWを再転送")
    actions.add_argument("--confirm", action="store_true", help="Mainの仮起動を照合して確定")
    parser.add_argument("--build", action="store_true", help="選択した対象を先にビルド")
    parser.add_argument("--make", type=Path, help="電源ビルド用のmake.exeを指定")
    parser.add_argument("--package", type=Path, help="Subの.asbを指定")
    cube = ROOT.parent/"CubeProjects"
    ide = Path.home()/"STM32CubeIDE/workspace_1.17.0"
    parser.add_argument("--main-repo", type=Path, default=cube/"4WS_MainFW")
    parser.add_argument("--steer-repo", type=Path, default=cube/"G474_SWCLDvier")
    parser.add_argument("--sub-repo", type=Path, default=ide/"AtlasSubBoard_V1")
    parser.add_argument("--power-repo", type=Path, default=ide/"F303_boost")
    args = parser.parse_args()
    if args.recover and (args.build or args.target not in ("steer0", "steer1", "power")):
        parser.error("復旧には失敗した1枚の同じビルドを指定してください")
    if args.confirm and (args.build or args.target != "main"):
        parser.error("確定には仮起動時と同じMain A/Bを使ってください")
    if args.target == "info" and (args.build or args.apply):
        parser.error("infoは照会専用です")
    if args.package and (args.build or args.target not in ("sub", "all")):
        parser.error("--packageはsub/allでビルドしない場合だけ指定できます")
    action = ("info" if args.target == "info" else "confirm" if args.confirm else
              "recover" if args.recover else "apply" if args.apply else "plan")
    images = artifacts(args)
    host, _ = subscribe_endpoint(args.machine_no)
    with paramiko.SSHClient() as client:
        client.load_host_keys(str(Path.home()/".ssh/known_hosts"))
        password = getpass("radxa SSH/sudo password: ")
        client.connect(host, username="radxa", password=password, timeout=8)
        execute(client, password, action, images)
    verify_stop(args.machine_no)


if __name__ == "__main__":
    main()
