"""検証済みのブリッジとunitを切り替え、起動失敗時に直前の構成へ戻す。"""
import os
from pathlib import Path
import pwd
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.request

if __package__:
    from .device import API, DIRECT, TARGET, WIFI, HERE, checked, render
else:
    from device import API, DIRECT, TARGET, WIFI, HERE, checked, render

ROOT = HERE.parents[1]
SYSTEM = Path("/etc/systemd/system")


def systemctl(*args):
    subprocess.run(["systemctl", *args], check=True, timeout=60)


def active(unit):
    return subprocess.run(["systemctl", "is-active", "--quiet", unit]).returncode == 0


def verify(cfg):
    consecutive = 0
    for _ in range(15):
        time.sleep(1)
        if cfg["startup"] == "direct":
            ready = all(active(name) for name in DIRECT) and not active(API)
            consecutive = consecutive + 1 if ready else 0
            if consecutive >= 3:
                return
        else:
            try:
                ip = "192.168.20." + str(100 + cfg["machine_no"])
                opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
                with opener.open(f"http://{ip}:8000/status", timeout=1) as response:
                    if response.status == 200:
                        return
            except OSError:
                pass
    raise RuntimeError("サービスの起動を確認できません")


def enable_wifi_service():
    """定期スキャンを止める常駐。無くてもブリッジは動くので、失敗しても配備は成功とする。"""
    try:
        systemctl("enable", WIFI)
        systemctl("restart", WIFI)
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
        print(f"警告: Wi-Fi の定期スキャンを止める常駐を起動できません: {error}", file=sys.stderr)


def install(stage, user):
    cfg = checked()
    home = pwd.getpwnam(user).pw_dir
    units = render(cfg, user, home, str(ROOT))
    target = TARGET if cfg["startup"] == "direct" else API
    opposite = [API] if target == TARGET else [TARGET, *DIRECT]
    if any(active(name) for name in opposite):
        raise RuntimeError("別の起動方式が稼働中です。先に停止してください")
    if target == API and not (ROOT / "cm4/camera/dist/cam_server_v3").is_file():
        raise RuntimeError("カメラ実行ファイルがありません")
    bindir = ROOT / "cm4/bin"
    if not bindir.is_dir():
        bindir.mkdir()
        shutil.chown(bindir, user=user)
    files = {bindir / name: stage / name for name in ("robot_feedback.out", "ai_cmd_v2.out")}
    if not all(src.is_file() and os.access(src, os.X_OK) for src in files.values()):
        raise RuntimeError("ブリッジのビルドを確認してください")
    running = active(target)
    enabled = subprocess.run(["systemctl", "is-enabled", "--quiet", target]).returncode == 0
    with tempfile.TemporaryDirectory(prefix="sbc-install-") as tmp:
        backup = Path(tmp)
        for name, text in units.items():
            src = backup / ("new-" + name)
            src.write_text(text, encoding="utf-8")
            files[SYSTEM / name] = src
        for dest in files:
            if dest.exists():
                shutil.copy2(dest, backup / dest.name)
        stop = [target, *DIRECT] if target == TARGET else [API]
        if running or (target == TARGET and any(map(active, DIRECT))):
            systemctl("stop", *stop)
        try:
            for dest, src in files.items():
                options = ["-m", "0644"] if dest.parent == SYSTEM else ["-m", "0755", "-o", user]
                subprocess.run(["install", *options, str(src), str(dest)], check=True)
            systemctl("daemon-reload")
            systemctl("enable", target)
            systemctl("start", target)
            verify(cfg)
        except Exception:
            subprocess.run(["systemctl", "stop", *stop])
            if not enabled:
                subprocess.run(["systemctl", "disable", target])
            for dest in files:
                old = backup / dest.name
                if old.exists():
                    shutil.copy2(old, dest)
                    if dest.parent == bindir:
                        shutil.chown(dest, user=user)
                else:
                    dest.unlink(missing_ok=True)
            systemctl("daemon-reload")
            if running:
                systemctl("start", target)
            raise
    if WIFI in units:
        enable_wifi_service()


if __name__ == "__main__":
    install(Path(sys.argv[1]), os.environ["SUDO_USER"])
