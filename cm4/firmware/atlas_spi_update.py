"""J15の240バイト保守転送でMainとCAN基板を更新し、再起動後の版を照合する。"""
import argparse
from pathlib import Path
import struct
import time

if __package__:
    from . import atlas_sub_can, atlas_sub_spi as sub, atlas_updater as at, mcu_update as mcu
else:
    import atlas_sub_can, atlas_sub_spi as sub, atlas_updater as at, mcu_update as mcu

# A7Zの低クロック設定でも空読みを含む各フレームを短時間で検査する。
def _entry(value):
    for _ in range(8):
        value = (value >> 1) ^ (0x82F63B78 if value & 1 else 0)
    return value


TABLE = tuple(map(_entry, range(256)))


def crc32c(data):
    crc = 0xffffffff
    for b in data:
        crc = (crc >> 8) ^ TABLE[(crc ^ b) & 255]
    return crc ^ 0xffffffff


BOOT = 0x80
INFO, BEGIN, DATA, FINALIZE, REBOOT = range(0x81, 0x86)
EMPTY = bytes(240)


def packet(target, op, seq, arg=0, data=b""):
    if len(data) > (216 if op == DATA else 48):
        raise ValueError("保守データ長超過")
    body = struct.pack("<4sBBHIH2x220s", b"AFW1", target, op, seq, arg, len(data), data)
    return body + struct.pack("<I", crc32c(body))


def decode(raw, request):
    if (len(raw) != 240 or raw[:4] != b"AFWR" or raw[4:12] != request[4:12]
            or raw[15] or crc32c(raw[:236]) != int.from_bytes(raw[236:], "little")):
        return None
    length, = struct.unpack_from("<H", raw, 12)
    if request[5] & BOOT:
        if length == 8 and raw[14] == raw[16]:
            return struct.unpack_from("<4BI", raw, 16)
        return None
    body = raw[16:52]
    if (length != 36 or body[:8] != b"ATU1" + request[4:8] or raw[14] != body[8]
            or crc32c(body[:32]) != int.from_bytes(body[32:], "little")):
        return None
    return at.Reply(*struct.unpack_from("<4B5I", body, 8))


class Link(at.Link):
    def ask(self, target, op=at.INFO, offset=0, data=b""):
        self.seq = (self.seq + 1) & 65535
        req = packet(target, op, self.seq, offset, data)
        reset = target == 0 and op in (at.ENTER, at.CONFIRM, at.RESTART, REBOOT)
        limit = {BEGIN: 10, FINALIZE: 3, INFO: 2}.get(op, .18 if reset else .35)
        # 送信直後のMISOは前の応答。空読みで同一要求の結果だけを受け取る。
        for _ in range(3 if op in (at.INFO, at.VERSION_READ, at.DATA, DATA, INFO) else 1):
            self.port.exchange(req)
            deadline = time.monotonic() + limit
            while time.monotonic() < deadline:
                response = decode(self.port.exchange(EMPTY), req)
                if response is not None:
                    if response[0]:
                        raise RuntimeError(f"拒否 target={target} op={op} offset={offset} {response}")
                    return response
                if op in (BEGIN, FINALIZE, INFO):
                    time.sleep(.008)
        if not reset:
            raise TimeoutError(f"応答なし target={target} op={op} offset={offset}")


def verify_running(link, slot, state, image):
    r = link.ready(slot, state, image)
    v = at.read_version(link, 0, slot)
    expected = mcu.identify("atlas", mcu.SLOTS[slot], image)
    if v.state != at.DONE or (v.build, v.crc, v.size) != (expected.build, expected.crc, expected.size):
        raise RuntimeError(f"起動版の照合失敗 {v}")
    return r


def install(link, images, before):
    if before.state != 4 or before.error != 1 or before.step not in (0, 1):
        raise RuntimeError(f"更新開始不可 {before}")
    slot = before.step ^ 1
    image = images[mcu.SLOTS[slot]]
    checksum = crc32c(image)
    link.ask(0, at.ENTER, before.crc)
    time.sleep(.65)
    _, target, _, valid, gen = link.ask(0, INFO)
    if target != slot or not valid & (1 << before.step):
        raise RuntimeError("ブートの更新先不一致")
    print(f"Main slot={slot} generation={gen} crc={checksum:08X}", flush=True)
    link.ask(0, BEGIN, 0, struct.pack("<B3xII", slot, len(image), checksum))
    for offset in range(0, len(image), 216):
        chunk = image[offset:offset+216]
        r = link.ask(0, DATA, offset, chunk)
        if r[1] != slot or r[4] != offset + len(chunk):
            raise RuntimeError(f"書込み位置不一致 {r}")
        if r[4] % (128 * 216) == 0 or r[4] == len(image):
            print(f"Main {r[4]}/{len(image)}", flush=True)
    r = link.ask(0, FINALIZE)
    if r[1:3] != (slot, 3) or r[4] != len(image):
        raise RuntimeError(f"仮起動準備失敗 {r}")
    link.ask(0, REBOOT)
    return slot


def confirm(link, images, slot):
    image = images[mcu.SLOTS[slot]]
    r = verify_running(link, slot, 3, image)
    link.ask(0, at.CONFIRM, r.crc)
    verify_running(link, slot, 4, image)


def check_images(images):
    if set(images) - {*mcu.SLOTS, *mcu.ATLAS, "sub"}:
        raise ValueError("対象不明")
    expected = {k: mcu.identify("atlas", k, v) for k, v in images.items() if k != "sub"}
    a, b = (expected.get(k) for k in mcu.SLOTS)
    if bool(a) != bool(b) or (a and a.build != b.build):
        raise ValueError("同一ビルドのMain A/Bが必要です")
    if a and any(images[k][0x410:0x414] != b"AFW1" for k in mcu.SLOTS):
        raise ValueError("J15保守に未対応のMainです")
    if "sub" in images:
        atlas_sub_can.validate(images["sub"])
    return expected


def wait_start(link):
    deadline = time.monotonic() + 10
    while True:
        try:
            r = link.ask(0)
        except TimeoutError:
            if time.monotonic() >= deadline:
                raise
        else:
            if r.error:
                return r
            if time.monotonic() >= deadline:
                raise TimeoutError(f"周辺基板の起動待ち {r}")
        time.sleep(.2)


def inventory(link):
    # 周辺の版応答を取りこぼした場合は新しい照会を発行する。書込みは再実行しない。
    for attempt in range(3):
        inv = mcu.atlas_info(link)
        if all(inv.versions[name] for name in mcu.ATLAS):
            break
        if attempt < 2:
            time.sleep(.2)
    return inv


def run(bus, action, images):
    expected = check_images(images)
    link = Link(bus)
    if action == "recover":
        if len(images) != 1 or not set(images) <= set(mcu.ATLAS):
            raise ValueError("復旧対象はステアまたは電源の1枚です")
        name, image = next(iter(images.items()))
        target = mcu.ATLAS[name]
        r = link.ask(target)
        v = expected[name]
        if r.state != at.FAILED or (r.size, r.crc, r.build) != (v.size, v.crc, v.build):
            raise RuntimeError(f"中断した対象と版が一致しません {r}")
        at.update_can(link, target, image, v2=name.startswith("steer"))
        current = inventory(link).versions[name]
        if not current or not current.matches(v):
            raise RuntimeError(f"{name} の再起動後の版が一致しません")
        return
    if action == "confirm":
        r = link.ask(0)
        if r.state != 3 or set(images) != set(mcu.SLOTS):
            raise RuntimeError("同一ビルドの仮起動のみ確定可能")
        confirm(link, images, r.step)
        return
    apply = action == "apply"
    package = atlas_sub_can.validate(images["sub"]) if "sub" in images else None
    if action == "info" or expected:
        print("Main", wait_start(link), flush=True)
        for name, target in mcu.ATLAS.items():
            status = link.ask(target)
            if status.state in (at.STAGING, at.RUNNING, at.FAILED):
                print(name, status, flush=True)
                if status.state == at.FAILED:
                    print(f"{name} の最終更新に失敗。版を取得できない場合は同じ成果物で --recover を指定してください。", flush=True)
        inv = inventory(link)
        if expected:
            mcu.plan("atlas", inv, expected)
        if action == "info" or package:
            try:
                sub.update(bus, package, False)
            except (RuntimeError, TimeoutError) as exc:
                if package:
                    raise
                print("Sub UNKNOWN", exc, flush=True)
        def read():
            nonlocal inv
            if inv is None:
                return inventory(link)
            result, inv = inv, None
            return result

        def write(name, data, current):
            if name == "main":
                slot = install(link, data, link.ask(0))
                confirm(link, data, slot)
            else:
                at.update_can(link, mcu.ATLAS[name], data[name],
                              v2=name.startswith("steer") and current.versions[name].v2)

        # Mainの確定後にSub、ステア、最後に給電元の順で処理する。
        main = {k: v for k, v in expected.items() if k in mcu.SLOTS}
        can = {k: v for k, v in expected.items() if k in mcu.ATLAS}
        if main or action == "info":
            mcu.execute("atlas", read, write, images, main, apply)
        if package and apply:
            sub.update(bus, package, True)
            inv = None
        if can:
            mcu.execute("atlas", read, write, images, can, apply)
    elif package:
        sub.update(bus, package, apply)


def main():
    import fcntl
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("info", "plan", "apply", "confirm", "recover"))
    args = parser.parse_args()
    images = {k: Path(k+".bin").read_bytes() for k in (*mcu.SLOTS, *mcu.ATLAS, "sub")
              if Path(k+".bin").is_file()}
    if (args.action == "info") != (not images):
        parser.error("info以外は更新ファイルが必要です")
    with open("/dev/spidev2.0", "r+b", buffering=0) as spi:
        fcntl.flock(spi, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(spi, 0x40016B01, b"\0")
        run(sub.SpiBus(spi), args.action, images)


if __name__ == "__main__":
    main()
