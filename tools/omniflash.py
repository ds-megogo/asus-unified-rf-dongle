#!/usr/bin/env python3
"""Flash an ASUS ROG Omni receiver (nRF52820) from Linux via its stock USB HID bootloader.

Speaks the stock HID bootloader protocol (bootloader V02_00_06, 0b05:1acf):
  app mode (0b05:1ace, usage page FF02, report ID 1):
    7B AA 'A' 'S' 'U' 'S' AA          jump to bootloader
  bootloader (0b05:1acf, usage page FF00, no report IDs, 64-byte reports):
    82                                 query version   -> resp[1..3]
    8F                                 query status    -> resp[1]=flags, resp[2]=error
    8E                                 query checksum  -> resp[1]=FA ok / FE bad
    10 'ASUSHIDFWU'                    unlock writes (status bit 7)
    20 addr32                          set address
    1F 01                              erase 4 KiB page at address
    21 len16                           set write length
    22 n off16 data[n<=60]             fill page buffer
    1F 51                              write page buffer to flash
    11 FF                              reset (bootloader boots a valid slot-0 app)

The bootloader refuses erase/write below 0xC000, so it cannot overwrite itself.
"""
import argparse
import os
import select
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pack_slot import SLOT_BASE, SLOT_SIZE, check  # noqa: E402

VID, APP_PID, BOOT_PID = "0b05", "1ace", "1acf"
PAGE = 0x1000
EXPECTED_BOOTLOADER = (0x02, 0x00, 0x06)
USB = Path("/sys/bus/usb/devices")


def log(msg):
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


def attr(dev, name):
    try:
        return (dev / name).read_text().strip()
    except (FileNotFoundError, OSError):
        return ""


def find_omni_devices(port=None):
    found = []
    for dev in sorted(USB.iterdir()):
        if port and dev.name != port:
            continue
        if attr(dev, "idVendor") == VID and attr(dev, "idProduct") in (APP_PID, BOOT_PID):
            found.append(dev)
    return found


def port_state(port):
    dev = USB / port
    return attr(dev, "idVendor"), attr(dev, "idProduct"), attr(dev, "serial"), attr(dev, "devnum")


def hidraw_for(usb_dev, descriptor_prefix):
    """Return /dev/hidrawN on usb_dev whose report descriptor starts with prefix."""
    real = usb_dev.resolve()
    for h in sorted(Path("/sys/class/hidraw").iterdir()):
        node = (h / "device").resolve()
        if real not in node.parents:
            continue
        rd = (h / "device" / "report_descriptor").read_bytes()
        if rd.startswith(descriptor_prefix):
            return Path("/dev") / h.name
    return None


def wait_for(port, pid, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        vid, p, _, devnum = port_state(port)
        if vid == VID and p == pid and devnum:
            return USB / port
        time.sleep(0.05)
    return None


class Bootloader:
    def __init__(self, node):
        self.node = node
        self.fd = os.open(node, os.O_RDWR | os.O_NONBLOCK)

    def close(self):
        os.close(self.fd)

    def _drain(self):
        while select.select([self.fd], [], [], 0)[0]:
            try:
                os.read(self.fd, 64)
            except BlockingIOError:
                break

    def send(self, payload):
        if len(payload) > 64:
            raise ValueError("packet longer than 64 bytes")
        os.write(self.fd, b"\x00" + bytes(payload).ljust(64, b"\x00"))

    def query(self, cmd, timeout=1.0):
        self._drain()
        self.send([cmd])
        if not select.select([self.fd], [], [], timeout)[0]:
            raise TimeoutError(f"no response to query {cmd:#04x}")
        return os.read(self.fd, 64)

    def status(self):
        r = self.query(0x8F)
        return r[1], r[2], r

    def wait_idle(self, what, timeout=3.0):
        end = time.monotonic() + timeout
        while True:
            flags, error, _ = self.status()
            if not flags & 0x01:
                if error:
                    raise RuntimeError(f"{what}: bootloader error {error} (flags {flags:#04x})")
                return flags
            if time.monotonic() > end:
                raise TimeoutError(f"{what}: still busy, flags {flags:#04x}")
            time.sleep(0.005)

    def set_address(self, addr):
        self.send(b"\x20" + struct.pack("<I", addr))
        time.sleep(0.002)


def enter_bootloader(port=None, expected_serial=None):
    devs = find_omni_devices(port=port)
    if not devs:
        raise SystemExit("No ASUS Omni receiver (0b05:1ace or 0b05:1acf) found on USB. "
                         "If custom firmware (2fe3:0005) is running, send EP0 0xB0 or use tools/flash_omni.sh.")
    if len(devs) > 1:
        names = [f"{d.name} ({attr(d, 'serial')})" for d in devs]
        raise SystemExit(f"Multiple ASUS Omni receivers attached ({names}); unplug extras or pass --port.")
    dev = devs[0]
    port = dev.name
    vid, pid, serial, _ = port_state(port)
    if (vid, pid) == (VID, BOOT_PID):
        log(f"port {port} already in bootloader mode")
        return dev, port
    if expected_serial and serial != expected_serial:
        raise SystemExit(f"port {port} serial {serial!r} does not match --serial {expected_serial!r}")
    node = hidraw_for(dev, b"\x06\x02\xff")
    if node is None:
        raise SystemExit("FF02 vendor HID interface not found (run with sudo if permissions are denied)")
    log(f"Omni {serial} on {port} ({node}): sending jump-to-bootloader")
    fd = os.open(node, os.O_RDWR)
    try:
        os.write(fd, b"\x01" + bytes([0x7B, 0xAA, 0x41, 0x53, 0x55, 0x53, 0xAA]).ljust(63, b"\x00"))
    finally:
        os.close(fd)
    dev = wait_for(port, BOOT_PID, 10)
    if dev is None:
        raise SystemExit("receiver did not re-enumerate as 0b05:1acf")
    log("bootloader enumerated")
    time.sleep(0.5)
    return dev, port


def open_bootloader(dev):
    for _ in range(40):
        node = hidraw_for(dev, b"\x06\x00\xff")
        if node:
            break
        time.sleep(0.05)
    else:
        raise SystemExit("bootloader FF00 HID interface not found")
    bl = Bootloader(node)
    v = bl.query(0x82)
    version = (v[3], v[2], v[1])
    log(f"bootloader version V{version[0]:02X}_{version[1]:02X}_{version[2]:02X} (raw {v[:8].hex()})")
    if version != EXPECTED_BOOTLOADER:
        bl.close()
        raise SystemExit("unexpected bootloader version; refusing to write")
    return bl


def flash(bl, slot):
    bl.send(b"\x10ASUSHIDFWU")
    time.sleep(0.01)
    flags, error, _ = bl.status()
    log(f"status after unlock: flags {flags:#04x} error {error}")
    if not flags & 0x80:
        raise SystemExit("bootloader did not unlock")
    t0 = time.monotonic()
    for addr in range(SLOT_BASE, SLOT_BASE + SLOT_SIZE, PAGE):
        bl.set_address(addr)
        bl.send(b"\x1f\x01")
        time.sleep(0.05)
        bl.wait_idle(f"erase {addr:#x}")
    log(f"erased 16 pages in {time.monotonic() - t0:.1f} s")
    t0 = time.monotonic()
    for addr in range(SLOT_BASE, SLOT_BASE + SLOT_SIZE, PAGE):
        page = slot[addr - SLOT_BASE: addr - SLOT_BASE + PAGE]
        bl.set_address(addr)
        bl.send(b"\x21" + struct.pack("<H", PAGE))
        time.sleep(0.002)
        for off in range(0, PAGE, 60):
            chunk = page[off: off + 60]
            bl.send(b"\x22" + bytes([len(chunk)]) + struct.pack("<H", off) + chunk)
        bl.send(b"\x1f\x51")
        bl.wait_idle(f"write {addr:#x}")
    log(f"wrote 16 pages in {time.monotonic() - t0:.1f} s")
    r = bl.query(0x8E, timeout=3.0)
    log(f"checksum query: {r[1]:#04x} ({'valid' if r[1] == 0xFA else 'INVALID'})")
    return r[1] == 0xFA


def leave_and_watch(bl, port, watch_seconds):
    log(f"sending reset (11 FF); watching port {port}")
    t0 = time.monotonic()
    bl.send(b"\x11\xff")
    bl.close()
    last = None
    events = []
    while time.monotonic() - t0 < watch_seconds:
        state = port_state(port)
        if state != last:
            dt = time.monotonic() - t0
            label = f"{state[0]}:{state[1]}" if state[0] else "absent"
            events.append((dt, label))
            log(f"  +{dt:6.2f} s  {label} {state[2]}")
            last = state
        time.sleep(0.02)
    return events


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("slot", nargs="?", help="64 KiB slot image from pack_slot.py")
    ap.add_argument("--port", default=None, help="Restrict to a specific sysfs USB port (e.g. 3-3)")
    ap.add_argument("--serial", default=None, help="Require a specific USB serial before entering bootloader")
    ap.add_argument("--probe", action="store_true", help="Enter bootloader and read version/status only")
    ap.add_argument("--no-leave", action="store_true", help="Stay in bootloader after writing")
    ap.add_argument("--watch", type=float, default=10.0, help="Seconds to watch USB after reset")
    args = ap.parse_args()

    slot = None
    if not args.probe:
        if not args.slot:
            raise SystemExit("Provide a 64 KiB slot image path, or pass --probe.")
        slot = Path(args.slot).read_bytes()
        problems = check(slot)
        if problems:
            raise SystemExit("refusing image: " + "; ".join(problems))

    dev, port = enter_bootloader(port=args.port, expected_serial=args.serial)
    bl = open_bootloader(dev)
    flags, error, raw = bl.status()
    log(f"status: flags {flags:#04x} error {error} (raw {raw[:8].hex()})")
    if args.probe:
        r = bl.query(0x8E, timeout=3.0)
        log(f"checksum of current slot: {r[1]:#04x}")
        bl.close()
        return
    ok = flash(bl, slot)
    if not ok:
        bl.close()
        raise SystemExit("bootloader reports invalid checksum; staying in bootloader")
    if args.no_leave:
        bl.close()
        return
    leave_and_watch(bl, port, args.watch)


if __name__ == "__main__":
    main()
