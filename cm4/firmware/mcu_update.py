"""AtlasとOrionの各基板のFWを照合し、指定された差分だけを給電順に更新する。"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import struct
import time

import serial

if __package__:
    from . import atlas_updater as at, fw_version_reader as vr, main_ab_updater as ab, sub_can_updater_v2 as can
else:
    import atlas_updater as at, fw_version_reader as vr, main_ab_updater as ab, sub_can_updater_v2 as can


SLOTS = ("main_a", "main_b")
ATLAS = {"steer0": at.STEER0, "steer1": at.STEER1, "power": at.POWER}
ORION = {"sub": (4, 255), "bldc_can1": (16, 255), "bldc_can2": (255, 17), "power": (100, 255)}


@dataclass(frozen=True)
class Version:
    build: int
    crc: int
    size: int = 0
    v2: bool = False

    def matches(self, image):
        return (self.build == image.build and self.crc == image.crc
                and (not self.size or self.size == image.size))


@dataclass
class Inventory:
    active: int
    versions: dict[str, Version | None]
    confirmed: bool
    ready: bool | None

    @property
    def running(self):
        if self.active not in (0, 1):
            raise RuntimeError("Mainの稼働スロット不明")
        return SLOTS[self.active]


def identify(machine, name, image):
    if name in SLOTS:
        slot = SLOTS.index(name)
        if machine == "atlas":
            at.validate_main(image, slot)
            if image[0x408:0x40c] != b"BID1" or len(image) < 0x410:
                raise ValueError("Atlas MainにBID1がありません")
            build, = struct.unpack_from("<I", image, 0x40c)
            if not build:
                raise ValueError("Atlas Mainのbuild ID不正")
            return Version(build, ab.crc32c(image), len(image))
        ab.validate_image(image, slot)
    else:
        # F303は同じベクター範囲を使用する。基板ごとの成果物の指定は利用者が行う。
        target = ATLAS[name] if machine == "atlas" else at.POWER
        if target == at.POWER and image[0x200:0x208] == struct.pack("<II", 0x34444344, 3):
            raise ValueError("ステア用イメージです")
        at.describe(target, image)
        if name.startswith("bldc") and len(image) > 108 * 1024:
            raise ValueError("BLDCのアプリ領域を超過")
    return Version(*vr.identity(image), len(image))


def atlas_info(link):
    current = link.ask(at.MAIN)
    versions = {}
    for name in (*SLOTS, *ATLAS):
        slot = SLOTS.index(name) if name in SLOTS else 0
        r = at.read_version(link, ATLAS.get(name, at.MAIN), slot)
        valid = (r.state == at.DONE and not r.error and (r.build or name in SLOTS)
                 and (r.size or name == "power"))
        versions[name] = Version(r.build, r.crc, r.size, r.step == 1) if valid else None
    inv = Inventory(current.step, versions, current.state == 4, current.error == 1)
    active = versions[inv.running]
    if not active or (active.crc, active.size) != (current.crc, current.size):
        raise RuntimeError("Mainの状態と稼働スロットの照合結果が一致しません")
    return inv


def orion_info(port):
    active, masks, entries = vr.read_response(port)
    versions = {}
    for i, (name, entry) in enumerate(zip(vr.TARGETS, entries)):
        valid = masks & (0x100 << i) or (i == active and masks & vr.PENDING)
        versions[name] = Version(*entry) if entry[0] and masks & (1 << i) and valid else None
    extended = bool(masks & vr.EXTENDED)
    return Inventory(active, versions, bool(masks & vr.CONFIRMED) if extended else
                     active in (0, 1) and versions[SLOTS[active]] is not None,
                     bool(masks & vr.READY) if extended else None)


def plan(machine, inv, expected):
    if not inv.confirmed or not inv.versions[inv.running]:
        raise RuntimeError("Mainが未確定です。先に同一イメージで起動を確認してください")
    changes = []
    # 非稼働側はロールバック用に保存し、比較対象には稼働側を使う。
    order = (inv.running, *ATLAS) if machine == "atlas" else (*ORION, inv.running)
    for name in order:
        if name not in expected:
            continue
        current = inv.versions[name]
        if current is None:
            raise RuntimeError(f"{name} の版を確認できません。自動更新を中止します")
        if not current.matches(expected[name]):
            changes.append("main" if name == inv.running else name)
    if changes and inv.ready is False:
        raise RuntimeError("Mainの周辺起動が未完了です")
    if machine == "orion" and "main" in changes and any(not inv.versions[n] for n in ORION):
        raise RuntimeError("Mainの起動確定に必要な周辺4枚を確認できません")
    return changes


def execute(machine, read, write, images, expected, apply):
    inv = read()
    print(f"active={inv.running} confirmed={inv.confirmed} ready={inv.ready}")
    for name, v in inv.versions.items():
        value = f"build={v.build} crc32c={v.crc:08x}" if v else "UNKNOWN"
        if v and v.size:
            value += f" size={v.size}"
        if v and name.startswith("steer"):
            value += " CAN=" + ("v2" if v.v2 else "legacy")
        if name in SLOTS and name != inv.running:
            value += " INACTIVE"
        elif name in expected and v:
            value += " SAME" if v.matches(expected[name]) else " DIFFERENT"
        print(name, value)
    if not expected:
        return
    changes = plan(machine, inv, expected)
    print("update:", changes, flush=True)
    if not apply:
        return
    for name in changes:
        if name not in plan(machine, inv, expected):
            continue
        target = SLOTS[1 - inv.active] if name == "main" else name
        write(name, images, inv)
        after = read()
        if (not after.confirmed or after.ready is False or
                after.running != (target if name == "main" else inv.running) or
                not after.versions[target] or not after.versions[target].matches(expected[target])):
            raise RuntimeError(f"{target} 更新後の照合失敗")
        print("verified", target, flush=True)
        inv = after
    if plan(machine, inv, expected):
        raise RuntimeError("更新済みの基板に差分が残っています")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("machine", choices=("atlas", "orion"))
    parser.add_argument("action", choices=("info", "plan", "apply"))
    parser.add_argument("--port")
    for name in dict.fromkeys((*SLOTS, *ATLAS, *ORION)):
        parser.add_argument("--" + name.replace("_", "-"), type=Path)
    args = parser.parse_args()
    atlas = args.machine == "atlas"
    port = args.port or ("/dev/ttyAML1" if atlas else "/dev/serial0")
    allowed = (*SLOTS, *(ATLAS if atlas else ORION))
    paths = {k: v for k, v in vars(args).items() if isinstance(v, Path)}
    if set(paths) - set(allowed) or ("main_a" in paths) != ("main_b" in paths):
        parser.error("対象機種と指定基板、Main A/Bの組み合わせを確認してください")
    if bool(paths) != (args.action != "info"):
        parser.error("infoはファイル指定不要、plan/applyは更新する基板のbinを指定してください")
    images = {k: path.read_bytes() for k, path in paths.items()}
    expected = {k: identify(args.machine, k, data) for k, data in images.items()}
    if atlas:
        at.check_services(port)
        with serial.Serial(port, ab.UART_BAUD, timeout=.015, write_timeout=2, exclusive=True) as uart:
            time.sleep(.4)
            uart.reset_input_buffer()
            link = at.Link(uart)

            def write_atlas(name, data, inv):
                if name == "main":
                    at.update_main(link, [data[k] for k in SLOTS])
                else:
                    at.update_can(link, ATLAS[name], data[name],
                                  v2=name.startswith("steer") and inv.versions[name].v2)

            execute("atlas", lambda: atlas_info(link), write_atlas, images, expected, args.action == "apply")
    else:
        def write_orion(name, data, inv):
            if name == "main":
                ab.update_images(port, [data[k] for k in SLOTS])
            else:
                can.update_image(port, data[name], 0, False, *ORION[name])

        execute("orion", lambda: orion_info(port), write_orion, images, expected, args.action == "apply")


if __name__ == "__main__":
    main()
