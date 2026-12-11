#!/usr/bin/env python3
"""Flash upper-slot firmware (0x1C000..0x37FFF, up to 112 KiB) and optionally the
slot-0 chainloader (0xC000) to an ASUS ROG Omni receiver via bootloader 0b05:1acf.

Never touches the 0x3F000 pairing record page or the stock bootloader below 0xC000.
"""
import argparse
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import omniflash as of  # noqa: E402
from pack_slot import check as check_slot  # noqa: E402

UPPER_BASE = 0x1C000
UPPER_MAX = 0x1C000  # 112 KiB (0x1C000..0x37FFF)
PAGE = 0x1000


def flash_region(bl, base_addr, data):
    padded_len = ((len(data) + PAGE - 1) // PAGE) * PAGE
    padded = data.ljust(padded_len, b"\xff")
    npages = padded_len // PAGE
    t0 = time.monotonic()
    for off in range(0, padded_len, PAGE):
        addr = base_addr + off
        bl.set_address(addr)
        bl.send(b"\x1f\x01")
        time.sleep(0.05)
        bl.wait_idle(f"erase {addr:#x}")
    of.log(f"erased {npages} pages at {base_addr:#x} in {time.monotonic() - t0:.1f} s")
    t0 = time.monotonic()
    for off in range(0, padded_len, PAGE):
        addr = base_addr + off
        page = padded[off:off + PAGE]
        bl.set_address(addr)
        bl.send(b"\x21" + struct.pack("<H", PAGE))
        time.sleep(0.002)
        for chunk_off in range(0, PAGE, 60):
            chunk = page[chunk_off:chunk_off + 60]
            bl.send(b"\x22" + bytes([len(chunk)]) + struct.pack("<H", chunk_off) + chunk)
        bl.send(b"\x1f\x51")
        bl.wait_idle(f"write {addr:#x}")
    of.log(f"wrote {npages} pages ({padded_len} B) at {base_addr:#x} in {time.monotonic() - t0:.1f} s")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("upper_bin", help="Raw omni_unified.bin linked at 0x1C000 (<= 112 KiB)")
    ap.add_argument("--chainloader", help="64 KiB packed slot-0 chainloader (first-time install)")
    ap.add_argument("--port", default=None, help="Restrict to a specific sysfs USB port (e.g. 3-3)")
    ap.add_argument("--serial", default=None, help="Require a specific USB serial before entering bootloader")
    ap.add_argument("--no-leave", action="store_true")
    ap.add_argument("--watch", type=float, default=6.0)
    args = ap.parse_args()

    upper = Path(args.upper_bin).read_bytes()
    if len(upper) > UPPER_MAX or len(upper) < 8:
        raise SystemExit(f"upper image size {len(upper)} out of range (max {UPPER_MAX})")
    sp, rst = struct.unpack_from("<II", upper, 0)
    if not (0x20000000 <= sp <= 0x20008000) or not (UPPER_BASE <= rst < UPPER_BASE + UPPER_MAX) or not (rst & 1):
        raise SystemExit(f"bad upper vector table: SP={sp:#x} reset={rst:#x}")
    of.log(f"upper {args.upper_bin}: {len(upper)} B, SP={sp:#x}, reset={rst:#x}")

    slot0 = None
    if args.chainloader:
        slot0 = Path(args.chainloader).read_bytes()
        probs = check_slot(slot0)
        if probs:
            raise SystemExit("bad chainloader slot0: " + "; ".join(probs))

    dev, port = of.enter_bootloader(port=args.port, expected_serial=args.serial)
    bl = of.open_bootloader(dev)
    bl.send(b"\x10ASUSHIDFWU")
    time.sleep(0.01)
    flags, err, _ = bl.status()
    of.log(f"unlocked: flags={flags:#04x} err={err}")
    if not (flags & 0x80):
        bl.close()
        raise SystemExit("bootloader did not unlock")

    # Flash upper region first so slot-0 never jumps to half-written flash
    flash_region(bl, UPPER_BASE, upper)
    if slot0 is not None:
        flash_region(bl, 0xC000, slot0)

    r = bl.query(0x8E, timeout=3.0)
    of.log(f"slot0 checksum query: {r[1]:#04x} ({'valid' if r[1] == 0xFA else 'INVALID'})")
    if r[1] != 0xFA:
        bl.close()
        raise SystemExit("slot0 checksum invalid; staying in bootloader")

    if args.no_leave:
        bl.close()
        return
    of.leave_and_watch(bl, port, args.watch)


if __name__ == "__main__":
    main()
