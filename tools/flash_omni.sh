#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

echo "=== Building firmware/omni_unified.bin ==="
make -C "$ROOT/firmware" clean
make -C "$ROOT/firmware"

EXTRA_ARGS=()
if [[ "${1:-}" == "--first-install" ]]; then
    echo "=== Building chainloader/chainload-slot.bin ==="
    make -C "$ROOT/chainloader" clean
    make -C "$ROOT/chainloader"
    EXTRA_ARGS+=(--chainloader "$ROOT/chainloader/chainload-slot.bin")
    shift
fi

echo "=== Rebooting Omni Unified (2fe3:0005) into bootloader if running ==="
python3 - <<'PY'
import ctypes, fcntl, glob, os, time
class CtrlXfer(ctypes.Structure):
    _fields_ = [("bRequestType", ctypes.c_uint8), ("bRequest", ctypes.c_uint8),
                ("wValue", ctypes.c_uint16), ("wIndex", ctypes.c_uint16),
                ("wLength", ctypes.c_uint16), ("timeout", ctypes.c_uint32),
                ("data", ctypes.c_void_p)]
USBDEVFS_CONTROL = 0xC0185500
for p in glob.glob("/sys/bus/usb/devices/*/idVendor"):
    d = os.path.dirname(p)
    if open(p).read().strip() == "2fe3" and open(d + "/idProduct").read().strip() == "0005":
        b, n = int(open(d + "/busnum").read()), int(open(d + "/devnum").read())
        devpath = f"/dev/bus/usb/{b:03d}/{n:03d}"
        fd = os.open(devpath, os.O_RDWR)
        cx = CtrlXfer(0x40, 0xB0, 0, 0, 0, 500, 0)
        try:
            fcntl.ioctl(fd, USBDEVFS_CONTROL, cx)
        except OSError:
            pass
        os.close(fd)
        print(f"Sent EP0 0xB0 reboot to {devpath}; waiting for bootloader...")
        for _ in range(40):
            time.sleep(0.15)
            for p2 in glob.glob("/sys/bus/usb/devices/*/idVendor"):
                d2 = os.path.dirname(p2)
                if open(p2).read().strip() == "0b05" and open(d2 + "/idProduct").read().strip() == "1acf":
                    print("Bootloader 0b05:1acf detected!")
                    raise SystemExit(0)
        raise SystemExit("Bootloader 0b05:1acf not found after EP0 0xB0!")
PY

echo "=== Flashing upper slot (0x1C000) ==="
python3 "$ROOT/tools/flash_upper.py" "$ROOT/firmware/omni_unified.bin" "${EXTRA_ARGS[@]}" "$@"

echo "=== Waiting for 2fe3:0005 to enumerate ==="
for _ in $(seq 1 30); do
    sleep 0.15
    if lsusb -d 2fe3:0005 >/dev/null 2>&1; then
        lsusb -d 2fe3:0005
        exit 0
    fi
done
echo "ERROR: 2fe3:0005 did not enumerate!" >&2
exit 1
