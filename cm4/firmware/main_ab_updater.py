"""CM4からMain bootloaderのOFW1 UARTを使い、inactive A/B slotを更新・確定する。"""

from __future__ import annotations

import argparse
import secrets
import struct
import time
from pathlib import Path

import serial

if __package__:
    from . import fw_version_reader as vr
else:
    import fw_version_reader as vr

UART_BAUD = 1_000_000
LEGACY_SIZE = 72
MAGIC = b"OFW1"
HEADER_SIZE = 12
CHUNK_SIZE = 896
MAX_PAYLOAD = 920
MSG_INFO, MSG_BEGIN, MSG_CHUNK, MSG_FINALIZE, MSG_REBOOT = range(1, 6)


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc32c(data: bytes) -> int:
    crc = 0xFFFFFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82F63B78 if crc & 1 else 0)
    return crc ^ 0xFFFFFFFF


def legacy_request(command: int) -> bytes:
    packet = bytearray(LEGACY_SIZE)
    packet[0] = 0xFE
    packet[1:5] = b"FWUP"
    packet[5] = command
    packet[-1] = sum(packet[:-1]) & 0xFF
    return bytes(packet)


def write_legacy_slow(serial_port: serial.Serial, command: int) -> None:
    """通常アプリの1 byte UART割込みが取りこぼさない速度で要求を送る。"""
    packet = legacy_request(command)
    for _ in range(3):
        for offset in range(0, len(packet), 4):
            serial_port.write(packet[offset : offset + 4])
            serial_port.flush()
            time.sleep(0.001)
        time.sleep(0.05)


def wait_running(port, target, expected, pending):
    """再起動や周辺基板の立ち上がりを待ち、稼働側と同じ照会の帰還を検証する。"""
    deadline = time.monotonic() + 15
    reason = "FWVR timeout"
    while time.monotonic() < deadline:
        try:
            slot, masks, entries = vr.read_response(port, timeout=1)
        except TimeoutError:
            continue
        if slot != target or entries[target] != expected or not masks & (1 << target):
            raise RuntimeError(f"起動先またはFW不一致 slot={slot} expected={target}")
        if not masks & vr.EXTENDED:
            raise RuntimeError("周辺起動照合に未対応のMainです")
        required = vr.PENDING if pending else vr.CONFIRMED
        if masks & (vr.PENDING | vr.CONFIRMED) != required:
            raise RuntimeError(f"起動状態不一致 masks={masks:04x}")
        if not pending and not masks & (0x100 << target):
            raise RuntimeError("確定済みスロットの検証失敗")
        if masks & vr.READY and masks & 0x3c3c == 0x3c3c:
            return
        reason = f"周辺起動未完了 masks={masks:04x}"
        time.sleep(.2)
    raise TimeoutError(reason)


def confirm_running_slot(port, target, expected):
    """仮起動先が一致し、周辺4枚が応答した場合だけ確定し、再起動後も照合する。"""
    wait_running(port, target, expected, True)
    confirm = serial.Serial(port, UART_BAUD, timeout=0.05)
    try:
        confirm.reset_input_buffer()
        write_legacy_slow(confirm, 5)
    finally:
        confirm.close()
    time.sleep(2.0)
    wait_running(port, target, expected, False)


class MainBootloader:
    def __init__(self, port: str) -> None:
        self.serial = serial.Serial(port, UART_BAUD, timeout=0.05)
        self._init_protocol()

    @classmethod
    def from_serial(cls, port):
        """保守要求から同じUARTを引き継ぐ。ポートは呼び出し側で閉じる。"""
        boot = cls.__new__(cls)
        boot.serial = port
        boot._init_protocol()
        return boot

    def _init_protocol(self):
        self.rx = bytearray()
        self.sequence = secrets.randbelow(0x10000)

    def close(self) -> None:
        self.serial.close()

    @staticmethod
    def frame(message_type: int, sequence: int, payload: bytes) -> bytes:
        header = MAGIC + bytes((1, message_type)) + struct.pack("<HH", sequence, len(payload))
        header += struct.pack("<H", crc16_ccitt(header))
        packet = header + payload
        return packet + struct.pack("<I", crc32c(packet))

    def read_frame(self, deadline: float) -> tuple[int, int, bytes]:
        while time.monotonic() < deadline:
            self.rx.extend(self.serial.read(self.serial.in_waiting or 1))
            index = self.rx.find(MAGIC)
            if index < 0:
                del self.rx[:-3]
                continue
            if index:
                del self.rx[:index]
            if len(self.rx) < HEADER_SIZE:
                continue
            length = struct.unpack_from("<H", self.rx, 8)[0]
            if self.rx[4] != 1 or length > MAX_PAYLOAD or crc16_ccitt(self.rx[:10]) != struct.unpack_from("<H", self.rx, 10)[0]:
                del self.rx[0]
                continue
            total = HEADER_SIZE + length + 4
            if len(self.rx) < total:
                continue
            packet = bytes(self.rx[:total])
            del self.rx[:total]
            if crc32c(packet[:-4]) != struct.unpack_from("<I", packet, total - 4)[0]:
                continue
            return packet[5], struct.unpack_from("<H", packet, 6)[0], packet[HEADER_SIZE:-4]
        raise TimeoutError("Main bootloader UART response timeout")

    def request(self, message_type: int, payload: bytes = b"", timeout: float = 3.0) -> tuple[int, int, int, int, int]:
        sequence = self.sequence
        self.sequence = (self.sequence + 1) & 0xFFFF
        packet = self.frame(message_type, sequence, payload)
        for attempt in range(5):
            self.serial.write(packet)
            self.serial.flush()
            try:
                response_type, response_sequence, response = self.read_frame(time.monotonic() + timeout)
            except TimeoutError:
                print(f"uart_retry type={message_type} sequence={sequence} attempt={attempt + 1}", flush=True)
                continue
            if response_type != message_type | 0x80 or response_sequence != sequence or len(response) != 8:
                continue
            status, slot, state, flags, value = struct.unpack("<BBBBI", response)
            return status, slot, state, flags, value
        raise TimeoutError("Main bootloader retry exhausted")


def validate_image(image: bytes, slot: int) -> None:
    if not 8 <= len(image) <= 0x38000:
        raise ValueError("Main image size is outside the 224KB slot")
    stack, reset = struct.unpack_from("<II", image)
    base = 0x08008000 if slot == 0 else 0x08040000
    if stack & 7 or not (0x20000000 <= stack <= 0x20020000 or 0x10000000 <= stack <= 0x10008000):
        raise ValueError(f"invalid initial SP 0x{stack:08X}")
    if not reset & 1 or not base <= reset & ~1 < base + len(image):
        raise ValueError(f"image is not linked for slot {slot}: reset=0x{reset:08X}")


def update(port: str, slot_a: Path, slot_b: Path) -> None:
    update_images(port, (slot_a.read_bytes(), slot_b.read_bytes()))


def update_images(port, images):
    for slot, image in enumerate(images):
        validate_image(image, slot)
    identities = [vr.identity(image) for image in images]
    current, masks, entries = vr.read_response(port)
    if current not in (0, 1):
        raise RuntimeError("稼働スロット不明")
    if masks & vr.PENDING:
        confirm_running_slot(port, current, identities[current])
        return
    if not masks & (1 << current) or not masks & (0x100 << current):
        raise RuntimeError("確定済み起動元を照合できません")
    if masks & vr.EXTENDED and not masks & vr.CONFIRMED:
        raise RuntimeError("起動元が未確定です")
    if entries[current] == identities[current]:
        print("Main SAME")
        return
    if masks & 0x3c3c != 0x3c3c or (masks & vr.EXTENDED and not masks & vr.READY):
        raise RuntimeError("更新前に周辺4枚の版を照合できません")
    serial_port = serial.Serial(port, UART_BAUD, timeout=0.1)
    serial_port.reset_input_buffer()
    write_legacy_slow(serial_port, 4)
    serial_port.close()
    time.sleep(0.6)

    boot = MainBootloader(port)
    started = time.monotonic()
    try:
        status, target, _, valid_mask, generation = boot.request(MSG_INFO)
        if status != 0 or target != (current ^ 1) or not valid_mask & (1 << current):
            raise RuntimeError(f"INFO failed status={status} target={target}")
        image = images[target]
        image_crc = identities[target][1]
        print(f"stage=begin target={'AB'[target]} valid_mask=0x{valid_mask:02X} generation={generation}", flush=True)
        result = boot.request(MSG_BEGIN, bytes((target, 0, 0, 0)) + struct.pack("<II", len(image), image_crc), timeout=15.0)
        if result[0] != 0:
            raise RuntimeError(f"BEGIN failed {result}")
        for offset in range(0, len(image), CHUNK_SIZE):
            chunk = image[offset : offset + CHUNK_SIZE]
            payload = struct.pack("<IIH", offset, crc32c(chunk), len(chunk)) + chunk
            result = boot.request(MSG_CHUNK, payload)
            if result[0] == 3 and result[4] == offset + len(chunk):
                pass
            elif result[0] != 0 or result[4] != offset + len(chunk):
                raise RuntimeError(f"CHUNK failed offset={offset} result={result}")
            if result[4] % 7168 < CHUNK_SIZE or result[4] == len(image):
                print(f"progress={result[4]}/{len(image)}", flush=True)
        result = boot.request(MSG_FINALIZE, timeout=10.0)
        if result[0] != 0 or result[4] != len(image):
            raise RuntimeError(f"FINALIZE failed {result}")
        result = boot.request(MSG_REBOOT)
        if result[0] != 0:
            raise RuntimeError(f"REBOOT failed {result}")
    finally:
        boot.close()

    time.sleep(2.0)
    confirm_running_slot(port, target, identities[target])
    elapsed = time.monotonic() - started
    print(f"MAIN_AB_UPDATE_OK slot={'AB'[target]} size={len(image)} crc32c=0x{image_crc:08X} elapsed={elapsed:.3f}s", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--slot-a", type=Path)
    parser.add_argument("--slot-b", type=Path)
    parser.add_argument("--port", default="/dev/serial0")
    parser.add_argument("--confirm-only", action="store_true")
    args = parser.parse_args()
    if args.slot_a is None or args.slot_b is None:
        parser.error("--slot-a and --slot-b are required")
    if args.confirm_only:
        slot, _, _ = vr.read_response(args.port)
        if slot not in (0, 1):
            parser.error("稼働スロット不明")
        image = (args.slot_a, args.slot_b)[slot].read_bytes()
        validate_image(image, slot)
        confirm_running_slot(args.port, slot, vr.identity(image))
        print("MAIN_AB_CONFIRM_OK", flush=True)
        return
    update(args.port, args.slot_a, args.slot_b)


if __name__ == "__main__":
    main()
