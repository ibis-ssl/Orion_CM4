# Update Atlas Sub via a dedicated WeAct SLCAN bus and verify the running image.
import argparse, secrets, struct, time
from pathlib import Path


def crc32c(data):
    crc = 0xFFFFFFFF
    for x in data:
        crc ^= x
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82F63B78 if crc & 1 else 0)
    return crc ^ 0xFFFFFFFF


assert crc32c(b"123456789") == 0xE3069283


def validate(pkg):
    if not 0x414 <= len(pkg) <= 0x5804:
        raise ValueError("Invalid Atlas package length")
    image = pkg[:-4]
    (crc,) = struct.unpack("<I", pkg[-4:])
    sp, pc = struct.unpack_from("<II", image)
    magic, build, model, base = struct.unpack_from("<4sI4sI", image, 1024)
    if (
        magic != b"FWVR"
        or model != b"ASB1"
        or not build
        or base != 0x08002000
        or sp != 0x20008000
        or not pc & 1
        or not base <= pc < base + len(image)
        or crc32c(image) != crc
    ):
        raise ValueError("Invalid Atlas target, vector or CRC32C")
    return image, build, crc


APP = b"ASB1APP1"
BOOT = b"ASB1BOOT"


class Bus:
    def __init__(self, port):
        self.port = port
        self.buf = bytearray()
        for cmd in (b"C", b"V", b"S8", b"O"):
            port.write(cmd + b"\r")
            reply = port.read_until(b"\r")
            if not (reply.startswith(b"WeAct") if cmd == b"V" else reply == b"\r"):
                raise RuntimeError(f"SLCAN {cmd}: {reply!r}")

    def send(self, cid, data):
        if len(data) != 8:
            raise ValueError("DLC")
        self.port.write(f"t{cid:03X}8{data.hex().upper()}\r".encode())

    def receive(self, seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            if 13 not in self.buf:
                self.buf.extend(self.port.read(self.port.in_waiting or 1))
                continue
            line, _, self.buf = self.buf.partition(b"\r")
            line = line.lstrip(b"\x07")
            if line.startswith(b"t") and len(line) >= 5:
                yield int(line[1:4], 16), bytes.fromhex(line[5:21].decode())
            elif line.startswith((b"T", b"R", b"r")):
                raise RuntimeError("Unexpected CAN traffic")

    def query(self, version=False, expected=None):
        for _ in range(12):
            self.send(0x611, b"\x04" + (b"" if version else b"ASB?").ljust(7, b"\0"))
            for cid, data in self.receive(0.18):
                if cid != 0x664 or len(data) != 8:
                    continue
                if version and data not in (APP, BOOT):
                    return struct.unpack("<II", data)
                if (
                    not version
                    and data in (APP, BOOT)
                    and (not expected or expected == data)
                ):
                    return data
        raise TimeoutError(f"Atlas identification/version timeout, expected {expected}")

    def command(self, op, token, value=0):
        # 消去以外は同じトークンで応答欠落を補い、周期的なCAN競合を避ける。
        for attempt in range(3 if op == 2 else 12):
            if attempt:
                time.sleep(.002 + ((attempt * 7) % 13) * .001)
            self.send(0x610, struct.pack("<BBBBI", op, 4, token, 0, value))
            for cid, data in self.receive(2 if op == 2 else 0.35):
                if cid != 0x654 or len(data) != 8:
                    continue
                ack, status, node, echo, out = struct.unpack("<BBBBI", data)
                if (ack, node, echo) == (op | 128, 4, token):
                    if status and not (op == 5 and status in (3, 4)):
                        raise RuntimeError(f"op={op} status={status} at {out:#x}")
                    return status, out
            if op == 7:
                return None
        raise TimeoutError(f"No reply for op={op}")

    def transfer(self, image, crc):
        session = secrets.randbelow(255) + 1
        self.command(1, session)
        if self.command(2, session, len(image)) != (0, 0) or self.command(
            3, session, crc
        ) != (0, crc):
            raise RuntimeError("Session mismatch")
        for offset in range(0, len(image), 896):
            block = image[offset : offset + 896]
            end = offset + len(block)
            for attempt in range(5):
                token = (session + offset // 896 + attempt * 37) & 255
                if self.command(4, token, offset) != (0, offset):
                    raise RuntimeError("Offset mismatch")
                for n in range(0, len(block), 7):
                    self.send(
                        0x480 + n // 7,
                        bytes([token]) + block[n : n + 7].ljust(7, b"\xff"),
                    )
                    time.sleep(0.001 + attempt * 0.001)
                status, pos = self.command(5, token, crc32c(block))
                if pos == end and status in (0, 3):
                    print(f"{end}/{len(image)}", flush=True)
                    break
                print(f"Retrying offset={offset} status={status} pos={pos}", flush=True)
            else:
                raise RuntimeError("Block not accepted")
        if self.command(6, session) != (0, len(image)):
            raise RuntimeError("Commit failed")
        self.command(7, session)


def run(port, package=None, *, plan=False, skip_equal=False):
    import serial

    if package:
        image, build, crc = validate(Path(package).read_bytes())
    with serial.Serial(port, 1000000, timeout=0.05, write_timeout=1) as stream:
        try:
            bus = Bus(stream)
            seen = {cid for cid, _ in bus.receive(0.18)}
            if package and seen - {0x204, 0x214, 0x240}:
                raise RuntimeError(f"Use an isolated Sub bus. Seen {seen}")
            mode = bus.query()
            old, checksum = bus.query(version=True)
            print(
                f"{mode.decode()} build={old} CRC32C={checksum:08X} seen={sorted(map(hex, seen))}",
                flush=True,
            )
            if not package:
                return
            same = mode == APP and (old, checksum) == (build, crc)
            print(
                f"Target build={build} CRC32C={crc:08X}",
                "current" if same else "update required",
            )
            if plan or (same and skip_equal):
                return
            if mode == APP:
                bus.send(0x600, b"OFWUP\x04\0\0")
                time.sleep(0.1)
            bus.query(expected=BOOT)
            print("ASB1BOOT confirmed", flush=True)
            bus.transfer(image, crc)
            time.sleep(0.2)
            bus.query(expected=APP)
            if bus.query(version=True) != (build, crc):
                raise RuntimeError("Running version mismatch")
            print(f"Verified ASB1APP1 build={build} CRC32C={crc:08X}")
        finally:
            stream.write(b"C\r")
            stream.flush()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True)
    parser.add_argument("--write", type=Path)
    args = parser.parse_args()
    run(args.port, args.write)
