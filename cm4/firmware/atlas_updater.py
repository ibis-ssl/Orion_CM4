"""Atlas専用。J13を占有し、MainのA/B更新とCAN基板の更新結果を照合する。"""
import argparse
from pathlib import Path
import secrets
import struct
import subprocess
import time
from typing import NamedTuple
import zlib

import serial

if __package__:
    from . import main_ab_updater as ab
else:
    import main_ab_updater as ab


MAIN, STEER0, STEER1, POWER = range(4)
INFO, BEGIN, DATA, COMMIT, ENTER, CONFIRM, VERSION, ABORT, RESTART = range(9)
VERSION_QUERY, VERSION_READ, BEGIN_V2 = 9, 10, 11
IDLE, STAGING, RUNNING, DONE, FAILED = range(5)


class Reply(NamedTuple):
    rejected: int
    state: int
    step: int
    error: int
    size: int
    staged: int
    written: int
    crc: int
    build: int


def frame(target, op, seq, offset=0, data=b""):
    if len(data) > 48:
        raise ValueError("payload")
    packet = struct.pack("<5sBBHBI48s5s", b"\xfeFWUP", target, op, seq, len(data), offset, data, b"ATJ13")
    packet += struct.pack("<I", ab.crc32c(packet))
    return packet + bytes([sum(packet) & 255])


class Link:
    def __init__(self, port):
        self.port = port
        self.seq = secrets.randbelow(65536)

    def ask(self, target, op=INFO, offset=0, data=b""):
        self.seq = (self.seq + 1) & 65535
        raw = frame(target, op, self.seq, offset, data)
        prefix = b"ATU1" + raw[5:9]
        # 同じ位置への再送は受信済みデータと照合される。確定要求は再送しない。
        for _ in range(5 if op in (INFO, DATA, VERSION_READ) else 1):
            self.port.write(raw)
            self.port.flush()
            end = time.monotonic() + .4
            buf = bytearray()
            while time.monotonic() < end:
                buf.extend(self.port.read(self.port.in_waiting or 1))
                pos = buf.find(prefix)
                if pos < 0:
                    del buf[:-7]
                    continue
                if len(buf) < pos+36:
                    continue
                b = buf[pos:pos+36]
                del buf[:pos+36]
                if ab.crc32c(b[:32]) != int.from_bytes(b[32:], "little"):
                    continue
                r = Reply(*struct.unpack_from("<4B5I", b, 8))
                if r.rejected:
                    raise RuntimeError(f"拒否 target={target} op={op} {r}")
                return r
        if op in (ENTER, CONFIRM, RESTART):
            return  # 正常時は応答前にリセットされる。起動先を別途照合する。
        raise TimeoutError(f"応答なし target={target} op={op} offset={offset}")

    def ready(self, slot, state, image):
        time.sleep(1)
        end = time.monotonic()+10
        while time.monotonic() < end:
            r = self.ask(MAIN)
            if r.step != slot or r.state != state or r.crc != ab.crc32c(image) or r.size != len(image):
                raise RuntimeError(f"起動イメージ不一致 {r}")
            if r.error == 1:
                print("Main", r, flush=True)
                return r
            if r.error == 2:
                break
            time.sleep(.2)
        raise RuntimeError(f"周辺基板起動未完了 {r}")


def validate_main(image, slot):
    ab.validate_image(image, slot)
    if image[0x400:0x408] != b"ATLASJ13":
        raise ValueError("Atlas Main以外のイメージ")


def update_main(link, images):
    for slot, image in enumerate(images):
        validate_main(image, slot)
    before = link.ask(MAIN)
    if before.state == 3 and before.step in (0, 1):
        image = images[before.step]
        r = link.ready(before.step, 3, image)
        link.ask(MAIN, CONFIRM, r.crc)
        link.ready(before.step, 4, image)
        return
    if before.state != 4 or before.step not in (0, 1):
        raise RuntimeError(f"確定済みスロットから開始してください {before}")
    slot = before.step ^ 1
    image = images[slot]
    link.ask(MAIN, ENTER, before.crc)
    time.sleep(.5)
    boot = ab.MainBootloader.from_serial(link.port)
    boot.serial.reset_input_buffer()
    status, target, _, valid, generation = boot.request(ab.MSG_INFO, timeout=3)
    if status or target != slot or not valid & (1 << before.step):
        raise RuntimeError("更新先が一致しません")
    crc = ab.crc32c(image)
    print(f"Main slot={slot} generation={generation} crc={crc:08X}", flush=True)
    result = boot.request(ab.MSG_BEGIN, struct.pack("<B3xII", slot, len(image), crc), timeout=12)
    if result[0]:
        raise RuntimeError(result)
    for at in range(0, len(image), ab.CHUNK_SIZE):
        part = image[at:at+ab.CHUNK_SIZE]
        result = boot.request(ab.MSG_CHUNK, struct.pack("<IIH", at, ab.crc32c(part), len(part))+part)
        if result[0] not in (0, 3) or result[4] != at+len(part):
            raise RuntimeError(result)
    result = boot.request(ab.MSG_FINALIZE, timeout=5)
    if result[0] or result[4] != len(image):
        raise RuntimeError(result)
    if boot.request(ab.MSG_REBOOT)[0]:
        raise RuntimeError("再起動失敗")
    r = link.ready(slot, 3, image)
    link.ask(MAIN, CONFIRM, r.crc)
    link.ready(slot, 4, image)


def describe(target, image):
    power = target == POWER
    if target not in (POWER, STEER0, STEER1) or not 0x408 <= len(image) <= (0x1b800 if power else 0x18000):
        raise ValueError("対象またはサイズ不正")
    sp, pc = struct.unpack_from("<II", image)
    if not (0x20000000 < sp <= (0x20008000 if power else 0x20020000) and sp % 8 == 0
            and pc & 1 and 0x08004000 <= pc-1 < 0x08004000+len(image)):
        raise ValueError("ベクター不正")
    if power:
        tag, build = struct.unpack_from("<4sI", image, 0x400)
        if tag != b"FWVR" or not build:
            raise ValueError("電源基板の識別子不正")
        return ab.crc32c(image), build
    if struct.unpack_from("<II", image, 0x200) != (0x34444344, 3):
        raise ValueError("ステア基板の識別子不正")
    return zlib.crc32(image), 0


def read_version(link, target, slot=0):
    """各回の要求でキャッシュを更新し、照会失敗を過去の成功と区別する。"""
    link.ask(target, VERSION_QUERY, slot)
    deadline = time.monotonic() + 1.5
    while True:
        r = link.ask(target, VERSION_READ, slot)
        if r.state != RUNNING or time.monotonic() >= deadline:
            return r
        time.sleep(.05)


def update_can(link, target, image, *, v2=False):
    crc, build = describe(target, image)
    if v2:
        if target not in (STEER0, STEER1):
            raise ValueError("V2はステア専用です")
        tag, build = struct.unpack_from("<4sI", image, 0x400)
        if tag != b"FWVR" or not build:
            raise ValueError("ステアのビルドID不正")
        crc = ab.crc32c(image)
    print(f"target={target} size={len(image)} crc={crc:08X} build={build:08X}", flush=True)
    link.ask(target, BEGIN_V2 if v2 else BEGIN, len(image), struct.pack("<II", crc, build))
    block = 896 if target == POWER else len(image)
    last = None
    for start in range(0, len(image), block):
        end = min(start+block, len(image))
        for at in range(start, end, 48):
            part = image[at:min(at+48, end)]
            r = link.ask(target, DATA, at, part)
            if r.staged != at+len(part)-start or r.state != STAGING:
                raise RuntimeError(r)
        try:
            r = link.ask(target, COMMIT)
        except TimeoutError:
            r = link.ask(target)
        deadline = time.monotonic()+180
        while r.state == RUNNING:
            if time.monotonic() > deadline:
                raise TimeoutError(r)
            if last != r.written//8192:
                last = r.written//8192
                print("written", r.written, flush=True)
            time.sleep(.04)
            r = link.ask(target)
        if end < len(image) and (r.state != STAGING or r.written != end):
            raise RuntimeError(r)
    if (r.state != DONE or r.crc != crc or r.size != len(image)
            or r.written != len(image) or r.build != build):
        raise RuntimeError(r)
    print("verified", r)


def check_services(port):
    if port == "/dev/ttyAML1":
        for unit in ("orion-command", "orion-feedback"):
            check = subprocess.run(["systemctl", "is-active", unit], capture_output=True, text=True)
            if check.stdout.strip() not in ("inactive", "failed"):
                raise RuntimeError(f"{unit} の停止を確認してください")


def show_can_status(link):
    # ステアの転送中・中断後はMainが他基板の照会を禁止するため状態だけを読む。
    statuses = {}
    for target in (STEER0, STEER1, POWER):
        statuses[target] = link.ask(target)
        print(target, statuses[target])
    if any(statuses[t].state in (STAGING, RUNNING, FAILED) for t in (STEER0, STEER1)):
        print("ステアの更新状態を確認してください。電源版の再照会を省略しました")
    elif statuses[POWER].state == IDLE:
        link.ask(POWER, VERSION)
        time.sleep(.3)
        version = link.ask(POWER)
        print("power version", version if version.build else "未取得")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyAML1")
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("info")
    sub.add_parser("restart", help="停止中のMainを再起動する。操舵は再校正が必要")
    main_cmd = sub.add_parser("main")
    main_cmd.add_argument("slots", type=Path, nargs=2)
    for name in ("steer0", "steer1", "power"):
        command = sub.add_parser(name)
        command.add_argument("image", type=Path)
        if name != "power":
            command.add_argument("--v2", action="store_true", help="互換ブート導入済みステアの復旧専用")
    args = parser.parse_args()
    check_services(args.port)
    with serial.Serial(args.port, ab.UART_BAUD, timeout=.015, write_timeout=2, exclusive=True) as port:
        link = Link(port)
        time.sleep(.4)
        port.reset_input_buffer()
        print("current", link.ask(MAIN), flush=True)
        if args.action == "info":
            show_can_status(link)
        elif args.action == "restart":
            before = link.ask(MAIN)
            link.ask(MAIN, RESTART, before.crc)
            time.sleep(2)
            after = link.ask(MAIN)
            print("after restart", after)
            if after.error != 1:
                raise RuntimeError("周辺起動を確認できません")
        elif args.action == "main":
            update_main(link, [p.read_bytes() for p in args.slots])
        else:
            update_can(link, {"steer0":STEER0, "steer1":STEER1, "power":POWER}[args.action],
                       args.image.read_bytes(), v2=getattr(args, "v2", False))


if __name__ == "__main__":
    main()
