"""A7ZのJ15保守通信でMainのCAN1に接続したAtlas Subだけを更新する。"""
import argparse
import ctypes
from pathlib import Path
import secrets
import struct
import time

if __package__:
    from . import atlas_sub_can as sub
else:
    import atlas_sub_can as sub


class SpiBus(sub.Bus):
    def __init__(self, fd):
        self.fd = fd
        self.seq = secrets.randbits(32)
        self.response = None
        self.exchange(bytes(32))

    def exchange(self, packet):
        import fcntl
        length = len(packet)
        tx = ctypes.create_string_buffer(packet, length)
        rx = ctypes.create_string_buffer(length)
        msg = struct.pack("=QQIIHBBI", ctypes.addressof(tx), ctypes.addressof(rx),
                          length, 5000000, 0, 8, 0, 0)
        time.sleep(0.0005)
        if fcntl.ioctl(self.fd, 0x40206B00, bytearray(msg)) != length:
            raise IOError("short SPI transfer")
        return rx.raw

    def send(self, cid, data):
        self.response = None
        self.seq = (self.seq + 1) & 0xffffffff
        body = struct.pack("<4sIH8s10x", b"SUB1", self.seq, cid, data)
        self.exchange(body + struct.pack("<I", sub.crc32c(body)))
        deadline = time.monotonic() + (2.5 if cid == 0x610 and data[0] == 2 else 0.65)
        while time.monotonic() < deadline:
            reply = self.exchange(bytes(32))
            if (reply[:4] != b"SUBR" or reply[4:10] != body[4:10] or
                    sub.crc32c(reply[:28]) != int.from_bytes(reply[28:], "little")):
                continue
            status = reply[18]
            if status == 4 and cid in (0x611, 0x610):
                return  # CAN側の再試行は共通のquery/commandに任せる。
            if status:
                reason = {1: "Main busy", 2: "request denied", 3: "CAN1 TX full"}
                raise RuntimeError(f"0x{cid:x}: {reason.get(status, status)}")
            if cid in (0x611, 0x610):
                self.response = (0x664 if cid == 0x611 else 0x654, reply[10:18])
            return
        raise TimeoutError(f"No SPI reply from Main for 0x{cid:x}")

    def receive(self, seconds):
        if self.response is not None:
            answer, self.response = self.response, None
            yield answer


def update(bus, package, apply):
    mode = bus.query()
    old, checksum = bus.query(version=True)
    print(f"{mode.decode()} build={old} CRC32C={checksum:08X}", flush=True)
    if package:
        image, build, crc = package
        print(f"Target build={build} CRC32C={crc:08X}", flush=True)
        if mode == sub.APP and (old, checksum) == (build, crc):
            print("Already current")
        elif apply:
            if mode == sub.APP:
                bus.send(0x600, b"OFWUP\x04\0\0")
                time.sleep(0.15)
            bus.query(expected=sub.BOOT)
            print("ASB1BOOT confirmed", flush=True)
            bus.transfer(image, crc)
            time.sleep(0.3)
            bus.query(expected=sub.APP)
            if bus.query(version=True) != (build, crc):
                raise RuntimeError("Running version mismatch")
            print(f"Verified ASB1APP1 build={build} CRC32C={crc:08X}")
    if mode == sub.APP or (package and apply):
        bus.send(0, bytes(8))


def main():
    import fcntl
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["info", "plan", "apply"])
    parser.add_argument("package", nargs="?", type=Path)
    args = parser.parse_args()
    if (args.action == "info") != (args.package is None):
        parser.error("info takes no package; plan/apply require AtlasSubBoard.asb")
    package = sub.validate(args.package.read_bytes()) if args.package else None
    with open("/dev/spidev2.0", "r+b", buffering=0) as spi:
        fcntl.flock(spi, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(spi, 0x40016B01, b"\0")
        update(SpiBus(spi), package, args.action == "apply")


if __name__ == "__main__":
    main()
