#!/usr/bin/env python3
"""A7Zの専用SPIバスでMainの前回受信データに対する応答を検証する。駆動指令は送らない。"""
import argparse
import ctypes
import fcntl
import os
import struct
import time


def transfer(fd, data, hz):
    tx = ctypes.create_string_buffer(data, len(data))
    rx = ctypes.create_string_buffer(len(data))
    # Linux spidev の spi_ioc_transfer 1個でCS区間を固定する。
    msg = struct.pack("=QQIIHBBI", ctypes.addressof(tx), ctypes.addressof(rx),
                      len(data), hz, 0, 8, 0, 0)
    fcntl.ioctl(fd, 0x40206B00, msg)  # SPI_IOC_MESSAGE(1)
    return rx.raw


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="/dev/spidev2.0")
    parser.add_argument("--hz", type=int, default=1000000)
    parser.add_argument("--count", type=int, default=100)
    args = parser.parse_args()
    if args.count < 1 or not 500000 <= args.hz <= 5000000:
        parser.error("count >= 1, 500000 <= hz <= 5000000")
    errors = 0
    expected = None
    with open(args.device, "r+b", buffering=0) as spi:
        fcntl.flock(spi, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(spi, 0x40016B01, b"\x00")  # SPI_IOC_WR_MODE
        # 起動時に入った余分なクロックを破棄し、CS立ち上がりでDMAを同期する。
        transfer(spi, bytes(128), args.hz)
        time.sleep(0.005)
        for index in range(args.count + 1):
            payload = os.urandom(124)
            reply = transfer(spi, b"A7Z?" + payload, args.hz)
            if expected is not None and reply != expected:
                errors += 1
                if errors <= 3:
                    print(index, "rx", reply[:16].hex(), "expected", expected[:16].hex())
            expected = b"G474" + bytes(x ^ 0xA5 for x in payload)
            time.sleep(0.005)
    print(f"{args.device} {args.hz} Hz: {args.count - errors}/{args.count} OK")
    return int(errors != 0)


if __name__ == "__main__":
    raise SystemExit(main())
