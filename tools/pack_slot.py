"""Pack an image linked at 0xC000 into the Omni's 64 KiB app slot.

The stock bootloader (V02_00_06) boots the slot only when the last word
(0x1BFFC) equals the 32-bit sum of the 0x3FFF words before it; stock pads
with 0x00. Usage: pack_slot.py <in.bin linked at 0xC000> <out-slot.bin>
"""
import struct, sys

SLOT_BASE, SLOT_SIZE = 0xC000, 0x10000

def pack(code: bytes) -> bytes:
    if len(code) > SLOT_SIZE - 4:
        raise SystemExit(f"image is {len(code)} bytes; slot holds {SLOT_SIZE - 4}")
    body = code + b"\x00" * (SLOT_SIZE - 4 - len(code))
    total = sum(struct.unpack(f"<{(SLOT_SIZE - 4) // 4}I", body)) & 0xFFFFFFFF
    return body + struct.pack("<I", total)

def check(slot: bytes) -> list:
    problems = []
    if len(slot) != SLOT_SIZE:
        problems.append(f"slot size {len(slot):#x} != {SLOT_SIZE:#x}")
        return problems
    words = struct.unpack(f"<{SLOT_SIZE // 4}I", slot)
    if (sum(words[:-1]) & 0xFFFFFFFF) != words[-1]:
        problems.append("checksum word does not match")
    sp, reset = words[0], words[1]
    if not (0x20000000 < sp <= 0x20008000 and sp % 4 == 0):
        problems.append(f"initial SP {sp:#x} outside nRF52820 RAM")
    if not (reset & 1 and SLOT_BASE <= (reset & ~1) < SLOT_BASE + SLOT_SIZE - 4):
        problems.append(f"reset vector {reset:#x} outside slot or not Thumb")
    return problems

if __name__ == "__main__":
    slot = pack(open(sys.argv[1], "rb").read())
    bad = check(slot)
    if bad:
        raise SystemExit("; ".join(bad))
    open(sys.argv[2], "wb").write(slot)
    print(f"{sys.argv[2]}: code {len(open(sys.argv[1],'rb').read())} B, checksum {struct.unpack_from('<I', slot, SLOT_SIZE-4)[0]:#010x}")
