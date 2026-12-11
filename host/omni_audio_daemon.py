#!/usr/bin/env python3
"""Host daemon for ASUS Omni Unified 3-in-1 Firmware (VID 0x2FE3, PID 0x0005).
Talks directly over USB Vendor Bulk EP3 (Interface 2) — leaves laptop hci0 untouched!

Modes:
  --mode music        Live 96 kHz Hi-Res Stereo PipeWire sink ("ROG Cetra (Omni Unified)")
                      Connects both Bud B (Left) + Bud A (Right), falls back cleanly to 1 bud if only 1 is awake.
  --mode stereo-tone  Simultaneous 2-bud stereo verification sweep (Left-only / Right-only / Both)
  --mode tone         Single-bud (Bud B Left) 3.0s clean 523 Hz sine tone test
  --mode status       Print live Omni Unified status + ESB mouse/keyboard counters
  --mode pair-esb     Put Omni Unified ESB radio into ASUS Omni "HKPR" pairing mode (ch 80)
"""
import argparse
import ctypes
import fcntl
import glob
import json
import math
import os
import secrets
import signal
import struct
import subprocess
import sys
import threading
import time

# Earbud and bonded Central MAC addresses (loaded from config.json / env / CLI; little-endian wire order)
BUD_B_MAC = None  # Left earbud BLE public MAC
BUD_A_MAC = None  # Right earbud BLE public MAC
LOCAL_MAC = None  # Bonded Central BLE public MAC (e.g. from your stock Cetra dongle or bonded host)


def parse_mac_le(mac_str: str) -> bytes:
    """Parse 'AA:BB:CC:DD:EE:FF' (standard MSB-first) into 6-byte BLE little-endian wire order."""
    parts = mac_str.strip().replace("-", ":").split(":")
    if len(parts) != 6:
        raise ValueError(f"Invalid MAC address: {mac_str!r} (expected AA:BB:CC:DD:EE:FF)")
    return bytes(int(p, 16) for p in reversed(parts))


def load_mac_config(config_path=None):
    global BUD_B_MAC, BUD_A_MAC, LOCAL_MAC
    cfg = {}
    candidates = []
    if config_path:
        candidates.append(config_path)
    else:
        candidates.extend([
            os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.json"),
            os.path.expanduser("~/.config/asus-unified-rf-dongle/config.json"),
        ])
    for path in candidates:
        if path and os.path.exists(path):
            with open(path) as f:
                cfg = json.load(f)
            break
    left = os.environ.get("OMNI_BUD_LEFT_MAC") or cfg.get("bud_left_mac")
    right = os.environ.get("OMNI_BUD_RIGHT_MAC") or cfg.get("bud_right_mac")
    central = os.environ.get("OMNI_CENTRAL_MAC") or cfg.get("central_mac")
    if left:
        BUD_B_MAC = parse_mac_le(left)
    if right:
        BUD_A_MAC = parse_mac_le(right)
    if central:
        LOCAL_MAC = parse_mac_le(central)

DONGLE_0E01 = bytes([0x0E, 0x01]) + bytes(43)
DONGLE_1101_L = bytes.fromhex("11010000000100000001000000")
DONGLE_1101_R = bytes.fromhex("11020000000200000001000000")
_0f = bytearray(281)
_0f[0] = 0x0F
_0f[15] = _0f[16] = _0f[41] = _0f[42] = 0x64
DONGLE_0F00_L = bytes(_0f)
_0fr = bytearray(_0f)
_0fr[4] = 0x04
_0fr[26] = 0x01
DONGLE_0F00_R = bytes(_0fr)

def build_llcp_e4(sub_int=1660, slot1=962, slot2=1104, slot2_mic=1264, c_max_pdu=80):
    body = struct.pack(
        "<HHBBIIIIIIIII",
        c_max_pdu, 40, 3, 2,
        sub_int, slot1, slot2_mic, 0xFFFFFFFF, 0xFFFFFFFF,
        slot1, slot2, 0xFFFFFFFF, 0xFFFFFFFF,
    )
    return bytes.fromhex("e40004020101") + b"".join(struct.pack("<H", i) + body for i in range(4))

DONGLE_LLCP_E4 = build_llcp_e4(1660, 962, 1104, 1264)

# ---- Pure-Python NIST P-256 ECDH (zero external dependencies) ----
P256_P = 0xFFFFFFFF00000001000000000000000000000000FFFFFFFFFFFFFFFFFFFFFFFF
P256_A = P256_P - 3
P256_N = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551
P256_G = (
    0x6B17D1F2E12C4247F8BCE6E563A440F277037D812DEB33A0F4A13945D898C296,
    0x4FE342E2FE1A7F9B8EE7EB4A7C0F9E162BCE33576B315ECECBB6406837BF51F5,
)

def ec_add(p1, p2):
    if p1 is None: return p2
    if p2 is None: return p1
    x1, y1 = p1
    x2, y2 = p2
    if x1 == x2:
        if (y1 + y2) % P256_P == 0:
            return None
        lam = (3 * x1 * x1 + P256_A) * pow(2 * y1, P256_P - 2, P256_P) % P256_P
    else:
        lam = (y2 - y1) * pow(x2 - x1, P256_P - 2, P256_P) % P256_P
    x3 = (lam * lam - x1 - x2) % P256_P
    y3 = (lam * (x1 - x3) - y1) % P256_P
    return (x3, y3)

def ec_mul(k, pt):
    r = None
    a = pt
    while k:
        if k & 1:
            r = ec_add(r, a)
        a = ec_add(a, a)
        k >>= 1
    return r

# ---- OpenSSL libcrypto AES-128-ECB + BLE SMP AES-CMAC (f4, f5, f6) ----
_libcrypto = ctypes.CDLL("libcrypto.so.3")
_libcrypto.EVP_aes_128_ecb.restype = ctypes.c_void_p
_libcrypto.EVP_CIPHER_CTX_new.restype = ctypes.c_void_p
_libcrypto.EVP_EncryptInit_ex.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p]
_libcrypto.EVP_CIPHER_CTX_set_padding.argtypes = [ctypes.c_void_p, ctypes.c_int]
_libcrypto.EVP_EncryptUpdate.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.POINTER(ctypes.c_int), ctypes.c_char_p, ctypes.c_int]
_libcrypto.EVP_CIPHER_CTX_free.argtypes = [ctypes.c_void_p]

def aes_ecb(key_be: bytes, blk_be: bytes) -> bytes:
    ctx = _libcrypto.EVP_CIPHER_CTX_new()
    _libcrypto.EVP_EncryptInit_ex(ctx, _libcrypto.EVP_aes_128_ecb(), None, key_be, None)
    _libcrypto.EVP_CIPHER_CTX_set_padding(ctx, 0)
    out = ctypes.create_string_buffer(16)
    outl = ctypes.c_int(0)
    _libcrypto.EVP_EncryptUpdate(ctx, out, ctypes.byref(outl), blk_be, 16)
    _libcrypto.EVP_CIPHER_CTX_free(ctx)
    return out.raw

def _left_shift_1(b: bytes) -> bytes:
    v = int.from_bytes(b, "big")
    c = (v >> 127) & 1
    v = ((v << 1) & ((1 << 128) - 1)) ^ (0x87 if c else 0)
    return v.to_bytes(16, "big")

def aes_cmac(key_be: bytes, msg_be: bytes) -> bytes:
    L = aes_ecb(key_be, bytes(16))
    K1 = _left_shift_1(L)
    K2 = _left_shift_1(K1)
    n = (len(msg_be) + 15) // 16
    if n == 0:
        n = 1
        complete = False
    else:
        complete = (len(msg_be) % 16 == 0)
    last = msg_be[(n - 1) * 16:]
    if complete:
        m_last = bytes(a ^ b for a, b in zip(last, K1))
    else:
        padded = last + b"\x80" + bytes(15 - len(last))
        m_last = bytes(a ^ b for a, b in zip(padded, K2))
    X = bytes(16)
    for i in range(n - 1):
        Y = bytes(a ^ b for a, b in zip(X, msg_be[i * 16:(i + 1) * 16]))
        X = aes_ecb(key_be, Y)
    Y = bytes(a ^ b for a, b in zip(X, m_last))
    return aes_ecb(key_be, Y)

def smp_f4(u_be, v_be, x_be, z_u8):
    return aes_cmac(x_be, u_be + v_be + bytes([z_u8]))

def smp_f5(dhkey_be, n1_be, n2_be, a1_be, a2_be):
    salt = bytes.fromhex("6c888391aaf5a53860370bdb5a6083be")
    T = aes_cmac(salt, dhkey_be)
    mackey = aes_cmac(T, b"\x00btle" + n1_be + n2_be + a1_be + a2_be + b"\x01\x00")
    ltk    = aes_cmac(T, b"\x01btle" + n1_be + n2_be + a1_be + a2_be + b"\x01\x00")
    return mackey, ltk

def smp_f6(w_be, n1_be, n2_be, r_be, iocap_be, a1_be, a2_be):
    return aes_cmac(w_be, n1_be + n2_be + r_be + iocap_be + a1_be + a2_be)

# ---- Fast IEEE CRC-32 ULL 2.0 trailer ----
_CRC32_TAB = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = ((_c >> 1) ^ 0xEDB88320) if (_c & 1) else (_c >> 1)
    _CRC32_TAB.append(_c)

def crc16_ull2(data: bytes) -> int:
    c = 0x000000FE
    tab = _CRC32_TAB
    for b in data:
        c = tab[(c ^ b) & 0xFF] ^ (c >> 8)
    return (c ^ 0xFFFFFFFF) & 0xFFFF

# ---- LC3plus HR 96 kHz 5 ms Encoder Wrapper (standard liblc3.so.1) ----
class LC3PlusEncoder:
    def __init__(self, bitrate_bytes=80):
        self.bitrate_bytes = bitrate_bytes
        self.lc3 = ctypes.CDLL("liblc3.so.1")
        self.lc3.lc3_hr_encoder_size.argtypes = [ctypes.c_bool, ctypes.c_int, ctypes.c_int]
        self.lc3.lc3_hr_encoder_size.restype = ctypes.c_uint
        self.lc3.lc3_hr_setup_encoder.argtypes = [ctypes.c_bool, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_void_p]
        self.lc3.lc3_hr_setup_encoder.restype = ctypes.c_void_p
        self.lc3.lc3_encode.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_void_p]
        sz = self.lc3.lc3_hr_encoder_size(True, 5000, 96000)
        self.mem_l = ctypes.create_string_buffer(sz)
        self.mem_r = ctypes.create_string_buffer(sz)
        self.enc_l = self.lc3.lc3_hr_setup_encoder(True, 5000, 96000, 0, self.mem_l)
        self.enc_r = self.lc3.lc3_hr_setup_encoder(True, 5000, 96000, 0, self.mem_r)
        self.out_l = ctypes.create_string_buffer(bitrate_bytes)
        self.out_r = ctypes.create_string_buffer(bitrate_bytes)
        # Exact 46-sample (0.479 ms @ 96 kHz) Left delay line to cancel +0.475 ms Right Air-CIS pair offset -> 0.004 ms phase lock!
        self.l_delay = (ctypes.c_int16 * 46)()
        self.use_delay = True
        self.l_tmp = (ctypes.c_int16 * 480)()
        self.r_tmp = (ctypes.c_int16 * 480)()
        self.adj_buf = (ctypes.c_int16 * 960)()

    def _micro_resample_stereo(self, pcm_in, n_in):
        """Inaudible +-1 sample linear micro-resampler (479 or 481 stereo frames -> 480) for click-free clock-drift lock!"""
        if n_in == 480:
            return pcm_in
        out = self.adj_buf
        scale = (n_in - 1) / 479.0
        for i in range(480):
            pos = i * scale
            idx = int(pos)
            frac = pos - idx
            i0 = idx * 2
            i1 = min(idx + 1, n_in - 1) * 2
            out[2 * i]     = int(pcm_in[i0]     + (pcm_in[i1]     - pcm_in[i0])     * frac)
            out[2 * i + 1] = int(pcm_in[i0 + 1] + (pcm_in[i1 + 1] - pcm_in[i0 + 1]) * frac)
        return out

    def encode_mono_sf(self, pcm_i16_480, stride=1) -> bytes:
        self.lc3.lc3_encode(self.enc_l, 0, pcm_i16_480, stride, self.bitrate_bytes, self.out_l)
        raw = self.out_l.raw
        crc = crc16_ull2(raw + b"\x00\x00")
        return b"\x00\x00" + raw + struct.pack("<H", crc)

    def encode_stereo_frame(self, pcm_interleaved_s16_960, b0=0x41, shared=False) -> bytes:
        """Encode 480 stereo frames (960 int16 L,R...) -> 169B shared ([b0, sf_L(84B), sf_R(84B)]) or 170B Dual-AA bundle."""
        l_in = pcm_interleaved_s16_960[0::2]
        r_in = pcm_interleaved_s16_960[1::2]
        if self.use_delay and not shared:
            self.l_tmp[:46] = self.l_delay[:]
            self.l_tmp[46:] = l_in[:434]
            self.l_delay[:] = l_in[434:]
        else:
            self.l_tmp[:] = l_in
        self.r_tmp[:] = r_in
        self.lc3.lc3_encode(self.enc_l, 0, self.l_tmp, 1, self.bitrate_bytes, self.out_l)
        self.lc3.lc3_encode(self.enc_r, 0, self.r_tmp, 1, self.bitrate_bytes, self.out_r)
        raw_l = self.out_l.raw
        raw_r = self.out_r.raw
        crc_l = crc16_ull2(raw_l + b"\x00\x00")
        crc_r = crc16_ull2(raw_r + b"\x00\x00")
        sf_l = b"\x00\x00" + raw_l + struct.pack("<H", crc_l)
        sf_r = b"\x00\x00" + raw_r + struct.pack("<H", crc_r)
        if shared:
            return bytes([b0]) + sf_l + sf_r
        return bytes([b0]) + sf_l + bytes([b0]) + sf_r

    def encode_mono_frame(self, pcm_interleaved_s16_960, b0=0x41) -> bytes:
        ptr_l = ctypes.cast(pcm_interleaved_s16_960, ctypes.c_void_p).value
        self.lc3.lc3_encode(self.enc_l, 0, ptr_l, 2, self.bitrate_bytes, self.out_l)
        raw_l = self.out_l.raw
        crc_l = crc16_ull2(raw_l + b"\x00\x00")
        return bytes([b0, 0x00, 0x00]) + raw_l + struct.pack("<H", crc_l)

class LC3MicDecoder:
    """Real-time 32 kHz mono 5 ms (40 B, 64 kbps) standard LC3 uplink microphone decoder with PLC."""
    def __init__(self):
        self.lc3 = ctypes.CDLL("liblc3.so.1")
        self.lc3.lc3_hr_decoder_size.argtypes = [ctypes.c_bool, ctypes.c_int, ctypes.c_int]
        self.lc3.lc3_hr_decoder_size.restype = ctypes.c_uint
        self.lc3.lc3_hr_setup_decoder.argtypes = [ctypes.c_bool, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_void_p]
        self.lc3.lc3_hr_setup_decoder.restype = ctypes.c_void_p
        self.lc3.lc3_decode.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_void_p, ctypes.c_int]
        self.lc3.lc3_decode.restype = ctypes.c_int
        sz = self.lc3.lc3_hr_decoder_size(False, 5000, 32000)
        self.mem = ctypes.create_string_buffer(sz)
        self.dec = self.lc3.lc3_hr_setup_decoder(False, 5000, 32000, 32000, self.mem)
        self.pcm = (ctypes.c_int16 * 160)()

    def decode(self, ul_data: bytes | None) -> bytes:
        if ul_data is not None and len(ul_data) >= 43 and ul_data[0] == 0x01:
            self.lc3.lc3_decode(self.dec, ul_data[3:43], 40, 0, self.pcm, 1)
        else:
            self.lc3.lc3_decode(self.dec, None, 0, 0, self.pcm, 1)
        return bytes(self.pcm)

# ---- USB Bulk EP3 driver (zero external packages, pure usbdevfs) ----
class BulkXfer(ctypes.Structure):
    _fields_ = [("ep", ctypes.c_uint), ("len", ctypes.c_uint), ("timeout", ctypes.c_uint), ("data", ctypes.c_void_p)]

USBDEVFS_CLAIMINTERFACE   = 0x8004550F
USBDEVFS_RELEASEINTERFACE = 0x80045510
USBDEVFS_BULK             = 0xC0185502

class OmniUSB:
    def __init__(self):
        devpath = None
        for p in glob.glob("/sys/bus/usb/devices/*/idVendor"):
            d = os.path.dirname(p)
            if open(p).read().strip() == "2fe3" and open(d + "/idProduct").read().strip() == "0005":
                b, n = int(open(d + "/busnum").read()), int(open(d + "/devnum").read())
                devpath = f"/dev/bus/usb/{b:03d}/{n:03d}"
                break
        if not devpath:
            raise RuntimeError("Omni Unified (2fe3:0005) not found")
        self.fd = os.open(devpath, os.O_RDWR)
        fcntl.ioctl(self.fd, USBDEVFS_CLAIMINTERFACE, struct.pack("I", 2))
        self.rx_buf = ctypes.create_string_buffer(64)
        self.tx_buf = ctypes.create_string_buffer(64)

    def write(self, data: bytes, timeout_ms=500):
        ctypes.memmove(self.tx_buf, data, len(data))
        bx = BulkXfer(0x03, len(data), timeout_ms, ctypes.addressof(self.tx_buf))
        return fcntl.ioctl(self.fd, USBDEVFS_BULK, bx)

    def read(self, timeout_ms=20):
        bx = BulkXfer(0x83, 64, timeout_ms, ctypes.addressof(self.rx_buf))
        try:
            n = fcntl.ioctl(self.fd, USBDEVFS_BULK, bx)
            return self.rx_buf.raw[:n]
        except OSError:
            return None

    def close(self):
        try:
            fcntl.ioctl(self.fd, USBDEVFS_RELEASEINTERFACE, struct.pack("I", 2))
        except Exception:
            pass
        os.close(self.fd)

class OmniController:
    def __init__(self):
        self.usb = OmniUSB()
        # Clean reset of any prior BLE/Air-CIS state on the dongle
        self.usb.write(b"\x22")
        self.usb.write(bytes([0x15, 0]))
        self.usb.write(bytes([0x15, 1]))
        self.usb.write(bytes([0x19]) + LOCAL_MAC)
        # Drain any stale events from EP3
        for _ in range(16):
            if not self.usb.read(5):
                break
        self.conns = {0: self._new_conn_state(), 1: self._new_conn_state()}
        self.aircis_armed_ack = None
        self.audio_free_slots = 7
        self.audio_evt_cnt = 0
        self.audio_acks = (0, 0)
        self.acl_miss = (0, 0)
        self.stat_evts = 0
        self.stat_ack0 = 0
        self.stat_ack1 = 0
        self.stat_se2_l = 0
        self.stat_se2_r = 0
        self.stat_se3_l = 0
        self.stat_popped = 0
        self.ch_miss_l = {}
        self.ch_miss_r = {}
        self.ul_mic_cb = None
        self.stat_ul_mic = 0
        self._ul_got_evt = False
        self.diag_l_addr = 0
        self.diag_r_addr = 0
        self.diag_r_crc = 0
        self.diag_l_dt = []
        self.diag_r_dt = []
        self.diag_tx_max = [0, 0]
        self.s2_info = (0, 0, 0, 0)
        self.esb_stats = (0, 0, 0, 0, 0, 0, 0, 0)
        self.esb_xray = (0, 0, 0, 0, 0, 0, 0, 0)
        self.esb_ch_grp = 0

    def _new_conn_state(self):
        return {
            "connected": False, "aa": 0,
            "rx_asm": bytearray(), "rx_asm_tot": 0, "rx_asm_llid": 0,
            "l2_asm": bytearray(), "l2_len": 0, "l2_cid": 0,
            "llcp_rx": [], "smp_rx": [], "c0101_rx": [], "anchor": None,
        }

    def tx_ble_pdu(self, cid: int, llid: int, payload: bytes):
        tot = len(payload)
        if tot <= 58:
            self.usb.write(bytes([0x11, cid, llid, tot]) + payload)
        else:
            off = 0
            while off < tot:
                chunk = payload[off:off + 58]
                self.usb.write(bytes([0x16, cid, llid, tot, off]) + chunk)
                off += len(chunk)

    def tx_l2cap(self, cid: int, l2_cid: int, payload: bytes, max_pdu=27):
        full = struct.pack("<HH", len(payload), l2_cid) + payload
        off = 0
        while off < len(full):
            chunk = full[off:off + max_pdu]
            llid = 0x02 if off == 0 else 0x01
            self.tx_ble_pdu(cid, llid, chunk)
            off += len(chunk)
            if off < len(full):
                self.pump(0.035)

    def tx_audio_frame(self, frame: bytes):
        tot = len(frame)
        off = 0
        while off < tot:
            chunk = frame[off:off + 60]
            self.usb.write(bytes([0x21, off, tot]) + chunk)
            off += len(chunk)

    def get_anchor(self, cid: int):
        self.conns[cid]["anchor"] = None
        self.usb.write(bytes([0x17, cid]))
        t0 = time.monotonic()
        while self.conns[cid]["anchor"] is None and time.monotonic() - t0 < 0.5:
            self.pump(0.01)
        return self.conns[cid]["anchor"]

    def pump(self, duration=0.05):
        end = time.monotonic() + duration
        while True:
            rem_ms = int((end - time.monotonic()) * 1000)
            if rem_ms <= 0:
                break
            pkt = self.usb.read(min(rem_ms, 10))
            if not pkt:
                continue
            ev = pkt[0]
            if ev == 0x90 and len(pkt) >= 3:
                cid, st = pkt[1], pkt[2]
                if st == 0 and len(pkt) >= 8:
                    aa = struct.unpack_from("<I", pkt, 4)[0]
                    self.conns[cid]["connected"] = True
                    self.conns[cid]["aa"] = aa
                    print(f"[BLE] cid={cid} CONNECTED! AA=0x{aa:08x} phy2m={pkt[3]}", flush=True)
                elif len(pkt) >= 13:
                    rx, ext, aux, mt, rmiss = struct.unpack_from("<HHHHH", pkt, 3)
                    print(f"[BLE] cid={cid} connect timeout st={st} (rx={rx} ext={ext} aux={aux} match={mt} rsp_miss={rmiss})", flush=True)
                else:
                    print(f"[BLE] cid={cid} connect failed st={st}", flush=True)
            elif ev == 0x91 and len(pkt) >= 5:
                cid, llid, tot, off = pkt[1], pkt[2], pkt[3], pkt[4]
                chunk = pkt[5:]
                cs = self.conns[cid]
                if off == 0:
                    cs["rx_asm"] = bytearray(tot)
                    cs["rx_asm_tot"] = tot
                    cs["rx_asm_llid"] = llid
                cs["rx_asm"][off:off + len(chunk)] = chunk
                if off + len(chunk) >= tot:
                    pl = bytes(cs["rx_asm"][:tot])
                    if llid == 3:
                        print(f"[LLCP RX cid={cid} len={tot}] {pl[:24].hex()}", flush=True)
                        cs["llcp_rx"].append(pl)
                        if pl[0] == 0x0C:  # LL_VERSION_IND
                            self.tx_ble_pdu(cid, 3, struct.pack("<BBHH", 0x0C, 0x0B, 0x0059, 0x0001))
                        elif pl[0] in (0x08, 0x0E):  # LL_FEATURE_REQ / LL_PERIPHERAL_FEATURE_REQ
                            self.tx_ble_pdu(cid, 3, bytes([0x09, 0xFF, 0x71, 0x00, 0x73, 0x87, 0x00, 0x00, 0xC0]))
                        elif pl[0] == 0x12:  # LL_PING_REQ -> LL_PING_RSP
                            self.tx_ble_pdu(cid, 3, bytes([0x13]))
                        elif pl[0] == 0x14:  # LL_LENGTH_REQ -> LL_LENGTH_RSP
                            self.tx_ble_pdu(cid, 3, struct.pack("<BHHHH", 0x15, 251, 2120, 251, 2120))
                        elif pl[0] == 0x23:  # LL_POWER_CONTROL_REQ -> LL_UNKNOWN_RSP (cleanly ends proc, prevents 40s timeout!)
                            self.tx_ble_pdu(cid, 3, bytes([0x07, 0x23]))
                        elif pl[0] in (0x0F, 0x22, 0x27, 0x2B):  # Unhandled peer req -> LL_UNKNOWN_RSP
                            self.tx_ble_pdu(cid, 3, bytes([0x07, pl[0]]))
                    elif llid == 2 and tot >= 4:
                        l2_len, l2_cid = struct.unpack_from("<HH", pl, 0)
                        cs["l2_len"], cs["l2_cid"] = l2_len, l2_cid
                        cs["l2_asm"] = bytearray(pl[4:])
                        self._check_l2_complete(cid)
                    elif llid == 1:
                        cs["l2_asm"].extend(pl)
                        self._check_l2_complete(cid)
            elif ev == 0x97 and len(pkt) >= 12:
                cid = pkt[1]
                evt_cnt, next_us, int_us = struct.unpack_from("<HII", pkt, 2)
                self.conns[cid]["anchor"] = (evt_cnt, next_us, int_us)
            elif ev == 0x81 and len(pkt) >= 38:
                rx_ok, rx_err, rx_m, rx_k, tx_ack, hm, hk = struct.unpack_from("<IIIIIII", pkt, 18)
                self.esb_ch_grp = pkt[7]
                self.esb_stats = (pkt[6], pkt[8], pkt[9], rx_ok, rx_m, hm, rx_k, hk)
                if len(pkt) >= 58:
                    m_ch, k_ch, m_hops, k_hops, ep1_sk, m_nod, rxq_o = struct.unpack_from("<BBHHHHH", pkt, 46)
                    self.esb_xray = (rx_err, m_ch, k_ch, m_hops, k_hops, ep1_sk, m_nod, rxq_o)
            elif ev == 0xA0 and len(pkt) >= 7:
                self.audio_free_slots = pkt[1]
                self.audio_evt_cnt = pkt[2] | (pkt[3] << 8)
                self.audio_acks = (pkt[4], pkt[5])
                if len(pkt) >= 9:
                    self.acl_miss = (pkt[7], pkt[8])
                if len(pkt) >= 17:
                    d0, d1 = pkt[9], pkt[10]
                    dt0 = pkt[11] | (pkt[12] << 8)
                    dt1 = pkt[13] | (pkt[14] << 8)
                    tx0, tx1 = pkt[15] - 128, pkt[16] - 128
                    if d0 & 1: self.diag_l_addr += 1
                    if d1 & 1: self.diag_r_addr += 1
                    if d1 & 2: self.diag_r_crc += 1
                    if dt0: self.diag_l_dt.append(dt0)
                    if dt1: self.diag_r_dt.append(dt1)
                    if tx0 > self.diag_tx_max[0]: self.diag_tx_max[0] = tx0
                    if tx1 > self.diag_tx_max[1]: self.diag_tx_max[1] = tx1
                elif len(pkt) >= 14 and pkt[11]:
                    self.s2_info = (pkt[9] | (pkt[10] << 8), pkt[11], pkt[12], pkt[13])
                self.stat_evts += 1
                if pkt[4]: self.stat_ack0 += 1
                if pkt[5]: self.stat_ack1 += 1
                if self.ul_mic_cb is not None and not self._ul_got_evt:
                    self.ul_mic_cb(self.audio_evt_cnt, None)
                self._ul_got_evt = False
                if pkt[6] & 1: self.stat_popped += 1
                if pkt[6] & 2: self.stat_se2_l += 1
                if pkt[6] & 4: self.stat_se2_r += 1
                if pkt[6] & 8: self.stat_se3_l += 1
                if len(pkt) >= 19:
                    if pkt[6] & 2:
                        self.ch_miss_l[pkt[17]] = self.ch_miss_l.get(pkt[17], 0) + 1
                    if pkt[6] & 4:
                        self.ch_miss_r[pkt[18]] = self.ch_miss_r.get(pkt[18], 0) + 1
                if getattr(self, "trace_t0", None) is not None and (pkt[4] == 0 or pkt[5] == 0 or (pkt[6] & 2)):
                    dt_s = time.monotonic() - self.trace_t0
                    tx0 = (pkt[15] - 128) if len(pkt) >= 17 else 0
                    tx1 = (pkt[16] - 128) if len(pkt) >= 17 else 0
                    ch0 = pkt[17] if len(pkt) >= 19 else 0
                    ch1 = pkt[18] if len(pkt) >= 19 else 0
                    self.trace_events.append((dt_s, pkt[4], pkt[5], pkt[6], tx0, tx1, ch0, ch1))
            elif ev == 0xA1 and len(pkt) >= 6:
                self.aircis_armed_ack = struct.unpack_from("<I", pkt, 2)[0]
                print(f"[AIRCIS] LOCKED EXACT ANCHOR @ {self.aircis_armed_ack} us!", flush=True)
            elif ev == 0xA2 and len(pkt) >= 5:
                ul_len = pkt[3]
                ul_data = bytes(pkt[4:4 + ul_len])
                self.stat_ul_mic += 1
                self._ul_got_evt = True
                if self.ul_mic_cb is not None:
                    self.ul_mic_cb(pkt[1] | (pkt[2] << 8), ul_data)

    def _check_l2_complete(self, cid):
        cs = self.conns[cid]
        if cs["l2_len"] > 0 and len(cs["l2_asm"]) >= cs["l2_len"]:
            body = bytes(cs["l2_asm"][:cs["l2_len"]])
            l2_cid = cs["l2_cid"]
            cs["l2_len"] = 0
            if l2_cid == 0x0006:
                print(f"[SMP RX cid={cid} len={len(body)}] {body[:20].hex()}", flush=True)
                cs["smp_rx"].append(body)
            elif l2_cid == 0x0101:
                print(f"[0x0101 RX cid={cid} len={len(body)}] {body[:24].hex()}", flush=True)
                cs["c0101_rx"].append(body)

    def wait_smp(self, cid, opcode, timeout=3.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            for i, p in enumerate(self.conns[cid]["smp_rx"]):
                if p and p[0] == opcode:
                    return self.conns[cid]["smp_rx"].pop(i)
            self.pump(0.02)
        return None

    def wait_llcp(self, cid, opcode, timeout=3.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            for i, p in enumerate(self.conns[cid]["llcp_rx"]):
                if p and p[0] == opcode:
                    return self.conns[cid]["llcp_rx"].pop(i)
            self.pump(0.02)
        return None

    def connect_and_pair_sc(self, cid: int, target_mac_le: bytes, scan_timeout=11.0, e4_pdu=None, solo_bud=False, enable_mic=False) -> bool:
        cs = self.conns[cid]
        cs["connected"] = False
        print(f"[CONN] Scanning & connecting cid={cid} to {target_mac_le[::-1].hex(':')}...", flush=True)
        self.usb.write(bytes([0x10, cid]) + target_mac_le)
        t0 = time.monotonic()
        while not cs["connected"] and time.monotonic() - t0 < scan_timeout:
            self.pump(0.03)
        if not cs["connected"]:
            self.usb.write(bytes([0x15, cid])) # immediately stop firmware scan so ESB gets 100% radio!
            return False

        # Send LL_FEATURE_REQ + SMP Pairing Request (SC, NoInputNoOutput, Bonding, EncKey|Sign)
        self.tx_ble_pdu(cid, 3, bytes([0x08, 0xFF, 0x71, 0x00, 0x73, 0x87, 0x00, 0x00, 0xC0]))
        self.pump(0.08)

        preq = bytes([0x01, 0x03, 0x00, 0x09, 0x10, 0x05, 0x05])
        self.tx_l2cap(cid, 0x0006, preq)
        prsp = self.wait_smp(cid, 0x02, 3.0)
        if not prsp:
            print(f"[ERR] cid={cid} no SMP Pairing Response", flush=True)
            return False

        sk_int = secrets.randbelow(P256_N - 2) + 1
        pk_x, pk_y = ec_mul(sk_int, P256_G)
        self.tx_l2cap(cid, 0x0006, b"\x0c" + pk_x.to_bytes(32, "little") + pk_y.to_bytes(32, "little"))

        peer_pk = self.wait_smp(cid, 0x0C, 3.0)
        if not peer_pk or len(peer_pk) < 65:
            print(f"[ERR] cid={cid} no peer Public Key", flush=True)
            return False
        bx = int.from_bytes(peer_pk[1:33], "little")
        by = int.from_bytes(peer_pk[33:65], "little")
        dh_x, _ = ec_mul(sk_int, (bx, by))
        dhkey_be = dh_x.to_bytes(32, "big")

        peer_cb = self.wait_smp(cid, 0x03, 3.0)
        if not peer_cb:
            print(f"[ERR] cid={cid} no Peer Confirm", flush=True)
            return False

        na_le = secrets.token_bytes(16)
        self.tx_l2cap(cid, 0x0006, b"\x04" + na_le)
        peer_nb = self.wait_smp(cid, 0x04, 3.0)
        if not peer_nb or len(peer_nb) < 17:
            print(f"[ERR] cid={cid} no Peer Random", flush=True)
            return False
        nb_le = peer_nb[1:17]

        na_be = na_le[::-1]
        nb_be = nb_le[::-1]
        a1_be = b"\x00" + LOCAL_MAC[::-1]
        a2_be = b"\x00" + target_mac_le[::-1]
        mackey_be, ltk_be = smp_f5(dhkey_be, na_be, nb_be, a1_be, a2_be)

        iocap_a = bytes([preq[3], preq[2], preq[1]])
        ea_be = smp_f6(mackey_be, na_be, nb_be, bytes(16), iocap_a, a1_be, a2_be)
        self.tx_l2cap(cid, 0x0006, b"\x0d" + ea_be[::-1])

        peer_eb = self.wait_smp(cid, 0x0D, 3.0)
        if not peer_eb:
            print(f"[ERR] cid={cid} no Peer DHKey Check", flush=True)
            return False

        # Start Link-Layer Encryption
        skdm_le = secrets.token_bytes(8)
        ivm_le = secrets.token_bytes(4)
        self.tx_ble_pdu(cid, 3, b"\x03" + bytes(10) + skdm_le + ivm_le)

        enc_rsp = self.wait_llcp(cid, 0x04, 3.0)
        if not enc_rsp or len(enc_rsp) < 13:
            print(f"[ERR] cid={cid} no LL_ENC_RSP", flush=True)
            return False
        skds_le = enc_rsp[1:9]
        ivs_le = enc_rsp[9:13]

        skd_le = skdm_le + skds_le
        sk_be = aes_ecb(ltk_be, skd_le[::-1])
        sk_le = sk_be[::-1]
        iv_le = ivm_le + ivs_le

        st_req = self.wait_llcp(cid, 0x05, 3.0)
        if not st_req:
            print(f"[ERR] cid={cid} no LL_START_ENC_REQ", flush=True)
            return False

        self.usb.write(bytes([0x12, cid]) + sk_le + iv_le)
        self.tx_ble_pdu(cid, 3, b"\x06")
        st_rsp = self.wait_llcp(cid, 0x06, 3.0)
        if not st_rsp:
            print(f"[ERR] cid={cid} no LL_START_ENC_RSP (encryption failed!)", flush=True)
            return False
        print(f"[ENC] cid={cid} ENCRYPTED OK!!", flush=True)

        peer_csrk = self.wait_smp(cid, 0x0A, 0.5)
        if peer_csrk:
            self.tx_l2cap(cid, 0x0006, b"\x0a" + secrets.token_bytes(16))
            self.pump(0.08)

        # DLE 251 + 2M PHY
        self.tx_ble_pdu(cid, 3, struct.pack("<BHHHH", 0x14, 251, 2120, 251, 2120))
        self.pump(0.10)
        self.tx_ble_pdu(cid, 3, bytes([0x16, 0x02, 0x02]))
        phy_rsp = self.wait_llcp(cid, 0x17, 1.5)
        if phy_rsp:
            anc = self.get_anchor(cid)
            evt_now = anc[0] if anc else 20
            inst = (evt_now + 6) & 0xFFFF
            self.tx_ble_pdu(cid, 3, struct.pack("<BBBH", 0x18, 0x02, 0x02, inst))
            self.pump(0.25)
            print(f"[PHY] cid={cid} switched to 2M PHY @ instant={inst}!", flush=True)

        # Complete Airoha ULL 2.0 CID=0x0101 + LLCP 0xE4 handshake (retry 0E01 up to 3x if needed)
        for _ in range(3):
            self.tx_l2cap(cid, 0x0101, DONGLE_0E01, max_pdu=240)
            self.pump(0.18)
            if self.conns[cid]["c0101_rx"]:
                break
        if not self.conns[cid]["c0101_rx"]:
            print(f"[ERR] cid={cid} no 0x0101 0E02 response", flush=True)
            return False
        self.tx_l2cap(cid, 0x0004, struct.pack("<BH", 0x0A, 0x0058), max_pdu=240)
        self.tx_l2cap(cid, 0x0004, struct.pack("<BHH", 0x12, 0x0056, 0x0001), max_pdu=240)
        self.tx_l2cap(cid, 0x0004, struct.pack("<BHH", 0x12, 0x0059, 0x0001), max_pdu=240)
        self.pump(0.10)
        is_right = (target_mac_le == BUD_A_MAC) and not solo_bud
        self.tx_l2cap(cid, 0x0101, DONGLE_1101_R if is_right else DONGLE_1101_L, max_pdu=240)
        self.pump(0.10)
        self.tx_l2cap(cid, 0x0101, DONGLE_0F00_R if is_right else DONGLE_0F00_L, max_pdu=240)
        self.pump(0.30)
        self.tx_ble_pdu(cid, 3, e4_pdu if e4_pdu is not None else DONGLE_LLCP_E4)
        self.pump(0.20)
        self.tx_l2cap(cid, 0x0101, bytes([0x16, 0x64, 0x64]), max_pdu=240)
        self.tx_l2cap(cid, 0x0101, bytes([0x0C, 0x02, 0x00, 0x5F, 0x00]), max_pdu=240)
        self.tx_l2cap(cid, 0x0101, bytes([0x02, 0x01, 0x01]), max_pdu=240)
        self.tx_l2cap(cid, 0x0101, bytes([0x02, 0x01, 0x01]), max_pdu=240)
        self.pump(0.20)
        if enable_mic:
            self.tx_l2cap(cid, 0x0101, bytes([0x0C, 0x02, 0x00, 0xFF, 0x00]), max_pdu=240)
            self.tx_l2cap(cid, 0x0101, bytes([0x02, 0x02, 0x01]), max_pdu=240)
            self.pump(0.25)
        return True

    def build_e0(self, inst, cis_off_min, cis_off_max=25000, cis_id=1, sdu_c2p=0x1050, sub_int=1660):
        e0 = bytearray(39)
        e0[0] = 0xE0; e0[1] = 1; e0[2] = cis_id; e0[3] = 2; e0[4] = 2
        e0[5] = 2; e0[6] = 2
        struct.pack_into("<HH", e0, 7, sdu_c2p, 40)
        e0[11:14] = (5000).to_bytes(3, "little")
        e0[14:17] = (5000).to_bytes(3, "little")
        struct.pack_into("<HH", e0, 17, 169 if sdu_c2p > 0x1050 else 80, 40)
        e0[21] = 3; e0[22] = 2
        e0[23:26] = sub_int.to_bytes(3, "little")
        e0[26] = 0x11; e0[27] = 5; e0[28] = 5
        struct.pack_into("<H", e0, 29, 4)
        e0[31:34] = cis_off_min.to_bytes(3, "little")
        e0[34:37] = cis_off_max.to_bytes(3, "little")
        struct.pack_into("<H", e0, 37, inst)
        return bytes(e0)

    def build_e2(self, aa, iv, sk, inst, cis_off, cis_id=1, slots=(0, 962, 1264, 0xFFFFFFFF, 0xFFFFFFFF), ch_map=b"\xff\xff\xff\xff\x1f", sync_delay=4980):
        e2 = bytearray(68)
        e2[0] = 0xE2
        struct.pack_into("<I", e2, 1, aa)
        e2[5:8] = cis_off.to_bytes(3, "little")
        e2[8:11] = sync_delay.to_bytes(3, "little")
        e2[11:14] = sync_delay.to_bytes(3, "little")
        e2[14] = 3
        struct.pack_into("<H", e2, 15, inst)
        e2[17] = 1; e2[18] = cis_id
        e2[19:24] = ch_map
        e2[24:44] = struct.pack("<IIIII", *slots)
        e2[44:52] = iv
        e2[52:68] = sk
        return bytes(e2)

    def _compute_esb_clean_chmap(self) -> bytes:
        """Mask ESB freqs (+-1 MHz) AND any strong local 2.4 GHz Wi-Fi AP (signal>=75, +-10 MHz) keeping >=18 clean BLE channels."""
        self.usb.write(b"\x01")
        self.pump(0.05)
        ch_grp = self.esb_ch_grp
        esb_freqs = [3, 5 + 2 * ch_grp, 41 + 2 * ch_grp, 80]
        mask = 0x1FFFFFFFFF
        for ble_ch in range(37):
            f = (4 + 2 * ble_ch) if ble_ch <= 10 else (6 + 2 * ble_ch)
            # Mask +-2 MHz around all ESB freqs (including ch36=2478 next to ESB ch80=2480!) + ch1 sandwiched between 3 & 9
            if ble_ch == 1 or any(abs(f - ef) <= 2 for ef in esb_freqs):
                mask &= ~(1 << ble_ch)
        # Auto-detect strong local 2.4 GHz Wi-Fi APs (signal >= 65) via nmcli with guaranteed cache fallback!
        wifi_dodged = []
        cache_path = "/tmp/omni_wifi_dodge.cache"
        aps = []
        for nm_args in (["--rescan", "no"], []):
            try:
                r = subprocess.run(["nmcli", "-t", "-f", "CHAN,FREQ,SIGNAL", "dev", "wifi", "list"] + nm_args,
                                   capture_output=True, text=True, timeout=2.5)
                if r.returncode == 0:
                    for line in r.stdout.splitlines():
                        parts = line.split(":")
                        if len(parts) >= 3:
                            try:
                                ch_n = int(parts[0])
                                freq_mhz = int(parts[1].split()[0])
                                sig = int(parts[2])
                                if 2400 <= freq_mhz <= 2484 and sig >= 65:
                                    aps.append((sig, ch_n, freq_mhz - 2400))
                            except ValueError:
                                pass
            except Exception:
                pass
            if aps:
                try:
                    with open(cache_path, "w") as cf:
                        for sig, ch_n, woff in aps:
                            cf.write(f"{sig},{ch_n},{woff}\n")
                except Exception:
                    pass
                break
        if not aps and os.path.exists(cache_path):
            try:
                for line in open(cache_path):
                    p = line.strip().split(",")
                    if len(p) == 3:
                        aps.append((int(p[0]), int(p[1]), int(p[2])))
            except Exception:
                pass
        for sig, ch_n, woff in sorted(aps, reverse=True):
            for span in (13, 11, 9):
                cand = mask
                for ble_ch in range(37):
                    f = (4 + 2 * ble_ch) if ble_ch <= 10 else (6 + 2 * ble_ch)
                    if abs(f - woff) <= span:
                        cand &= ~(1 << ble_ch)
                if bin(cand).count("1") >= 19 and cand != mask:
                    mask = cand
                    wifi_dodged.append(f"WiFi_ch{ch_n}({2400+woff}MHz±{span},sig={sig})")
                    break
        cmap = mask.to_bytes(5, "little")
        n_clean = bin(mask).count("1")
        d_min = max(1, min(11, (n_clean - 10) // 2))
        wstr = f" + dodged {','.join(wifi_dodged)}" if wifi_dodged else ""
        print(f"[RF] ESB ch_grp={ch_grp} freqs={esb_freqs} MHz{wstr} -> Air-CIS clean BLE map={cmap.hex()} ({n_clean}/37 chs, d_min={d_min})", flush=True)
        return cmap

    def establish_shared_aircis(self, active_cids, cis_id_a=2, sdu_c2p=0x1050, e2_b17_a=1, force_n_buds=None, cis_off0=1400, shared=False, slot1=962, slot2=1104, sub_int=1660) -> bool:
        """Establish Stereo Air-CIS:
        - shared=True:  Exact 0.000 ms Shared 169B Single-Packet Stereo (AA_L == AA_R, T_R == T_L, Left @ slot1, Right @ slot2)
        - shared=False: Dual-AA Pair Stereo (AA_L @ T_L, AA_R @ T_L + 475 us)"""
        aa_l = 0x3A5C7E91
        aa_r = aa_l if shared else 0x5E7A3C95
        iv = bytes([0x38, 0x1A, 0xA0, 0xDF, 0x52, 0x87, 0xF0, 0xD4])
        sk = bytes([0xD8, 0xAF, 0xCA, 0x1A, 0x6A, 0xD8, 0x7D, 0x99,
                    0x77, 0x26, 0xE5, 0x5B, 0x45, 0x6C, 0x92, 0xB9])
        sync_delay = sub_int * 3
        # Compute ESB+WiFi-clean Air-CIS channel map BEFORE querying anchor / sending 0xE0 so nmcli never delays 0xE2!
        ch_map = self._compute_esb_clean_chmap()

        n_buds = len(active_cids)
        c0 = active_cids[0]
        anc0 = self.get_anchor(c0)
        if not anc0:
            print(f"[ERR] Could not query anchor for cid={c0}", flush=True)
            return False
        evt0, next0_us, int0_us = anc0
        lead = 28 if n_buds >= 2 else 12
        inst0 = (evt0 + lead) & 0xFFFF
        print(f"[CIS] cid={c0} (Left): TX 0xE0 (instant={inst0}, offset={cis_off0} us, AA=0x{aa_l:08x}, shared={shared}, sub={sub_int})...", flush=True)
        self.tx_ble_pdu(c0, 3, self.build_e0(inst0, cis_off0, 25000, cis_id=1, sdu_c2p=sdu_c2p, sub_int=sub_int))
        e1_0 = self.wait_llcp(c0, 0xE1, 2.0)
        if not e1_0 or len(e1_0) < 9:
            print(f"[ERR] cid={c0}: no 0xE1 response!", flush=True)
            return False
        cis_off0 = int.from_bytes(e1_0[1:4], "little")
        t_acl0_at_inst0 = (next0_us + lead * int0_us) & 0xFFFFFFFF
        t_cis_l = (t_acl0_at_inst0 + cis_off0) & 0xFFFFFFFF
        t_cis_r = t_cis_l if shared else ((t_cis_l + 475) & 0xFFFFFFFF)
        print(f"[CIS] cid={c0} (Left): 0xE1 OK -> cis_off={cis_off0} us, T_L={t_cis_l} us", flush=True)

        c1_plan = None
        if n_buds >= 2:
            c1 = active_cids[1]
            anc1 = self.get_anchor(c1)
            if anc1:
                evt1, next1_us, int1_us = anc1
                dt = ((t_cis_r - next1_us + 0x80000000) % 0x100000000) - 0x80000000
                k1 = (dt - 1500) // int1_us
                inst1 = (evt1 + k1) & 0xFFFF
                cis_off1 = dt - k1 * int1_us
                e0_cid_r = cis_id_a if shared else 1
                print(f"[CIS] cid={c1} (Right): syncing to T_R=T_L+{0 if shared else 475}us -> instant={inst1}, cis_off={cis_off1} us, AA=0x{aa_r:08x}, cis_id={e0_cid_r}...", flush=True)
                self.tx_ble_pdu(c1, 3, self.build_e0(inst1, cis_off1, cis_off1 + 500, cis_id=e0_cid_r, sdu_c2p=sdu_c2p, sub_int=sub_int))
                e1_1 = self.wait_llcp(c1, 0xE1, 0.55)
                if e1_1 and len(e1_1) >= 9:
                    got_off1 = int.from_bytes(e1_1[1:4], "little")
                    print(f"[CIS] cid={c1} (Right): 0xE1 OK -> cis_off={got_off1} us (delta={got_off1 - cis_off1} us)!", flush=True)
                    c1_plan = (c1, inst1, got_off1)
                else:
                    print(f"[WARN] cid={c1}: no 0xE1, continuing with cid={c0} only", flush=True)

        # Arm dongle hardware anchor on cid=c0 BEFORE sending 0xE2!
        self.aircis_armed_ack = None
        self.usb.write(struct.pack("<BI8s16sBHIBI5sHHH", 0x20, aa_l, iv, sk, c0, inst0, cis_off0, force_n_buds or (2 if c1_plan else 1), aa_r, ch_map, slot1, slot2, sub_int))
        s2_e2 = slot2 if slot2 > 0 else (slot1 + 302)
        slots_l = (0, slot1, s2_e2, 0xFFFFFFFF, 0xFFFFFFFF) if shared else (0, slot1, slot1 + 302, 0xFFFFFFFF, 0xFFFFFFFF)
        slots_r = (0, slot1, s2_e2, 0xFFFFFFFF, 0xFFFFFFFF) if shared else (0, slot1, slot1 + 302, 0xFFFFFFFF, 0xFFFFFFFF)
        self.tx_ble_pdu(c0, 3, self.build_e2(aa_l, iv, sk, inst0, cis_off0, cis_id=1, slots=slots_l, ch_map=ch_map, sync_delay=sync_delay))
        if c1_plan:
            c1, inst1, off1 = c1_plan
            self.tx_ble_pdu(c1, 3, self.build_e2(aa_r, iv, sk, inst1, off1, cis_id=1, slots=slots_r, ch_map=ch_map, sync_delay=sync_delay))

        t0 = time.monotonic()
        while self.aircis_armed_ack is None and time.monotonic() - t0 < 2.0:
            self.pump(0.02)
        return self.aircis_armed_ack is not None

def _cetra_state_path():
    uid = int(os.environ.get("SUDO_UID", os.getuid()))
    rdir = os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{uid}"
    return os.path.join(rdir, "omni_cetra_state.json")

def write_cetra_state(buds: int, cids=()):
    path = _cetra_state_path()
    tmp = path + ".tmp"
    payload = {
        "buds": int(buds),
        "cids": list(cids),
        "pid": os.getpid(),
        "ts": time.time(),
    }
    try:
        with open(tmp, "w") as f:
            json.dump(payload, f)
        os.replace(tmp, path)
    except Exception:
        pass

# ---- PipeWire 96 kHz Virtual Sink Helper ----
class PipeWireSink:
    def __init__(self, name="omni_unified_cetra", desc="ROG Cetra (Omni Unified)", managed_routing=False):
        self.name = name
        self.desc = desc
        self.managed_routing = managed_routing
        self.mod_id = None
        self.parec = None
        self.prev_sink = None

    def _run_user(self, cmd):
        uid = int(os.environ.get("SUDO_UID", os.getuid()))
        env = os.environ.copy()
        env["XDG_RUNTIME_DIR"] = f"/run/user/{uid}"
        if os.geteuid() == 0 and uid != 0:
            user = subprocess.check_output(["id", "-nu", str(uid)], text=True).strip()
            cmd = ["sudo", "-u", user, f"XDG_RUNTIME_DIR=/run/user/{uid}"] + cmd
        return subprocess.run(cmd, env=env, capture_output=True, text=True)

    def start(self):
        # Clean up any stale null-sink module from an earlier crash
        ms = self._run_user(["pactl", "list", "short", "modules"])
        if ms.returncode == 0:
            for line in ms.stdout.splitlines():
                if f"sink_name={self.name}" in line:
                    mid = line.split()[0]
                    if mid.isdigit():
                        self._run_user(["pactl", "unload-module", mid])
        r = self._run_user(["pactl", "get-default-sink"])
        if r.returncode == 0:
            prev = r.stdout.strip()
            if prev and prev != self.name:
                self.prev_sink = prev
        r = self._run_user([
            "pactl", "load-module", "module-null-sink",
            f"sink_name={self.name}",
            f"sink_properties=device.description={self.desc.replace(' ', '_')}",
            "rate=96000", "channels=2", "format=s16le",
        ])
        if r.returncode != 0:
            raise RuntimeError(f"pactl load-module failed: {r.stderr}")
        self.mod_id = r.stdout.strip()
        if not self.managed_routing:
            self._run_user(["pactl", "set-default-sink", self.name])
            # Automatically move any already-playing audio streams onto the Cetra Omni Unified sink!
            si = self._run_user(["pactl", "list", "short", "sink-inputs"])
            if si.returncode == 0:
                for line in si.stdout.splitlines():
                    parts = line.split()
                    if parts and parts[0].isdigit():
                        self._run_user(["pactl", "move-sink-input", parts[0], self.name])
        print(f"[PW] Virtual sink '{self.desc}' active (module={self.mod_id}, 96 kHz stereo)!", flush=True)

        uid = int(os.environ.get("SUDO_UID", os.getuid()))
        env = os.environ.copy()
        env["XDG_RUNTIME_DIR"] = f"/run/user/{uid}"
        cmd = ["parec", f"--device={self.name}.monitor", "--rate=96000", "--channels=2",
               "--format=s16le", "--latency-msec=15"]
        if os.geteuid() == 0 and uid != 0:
            user = subprocess.check_output(["id", "-nu", str(uid)], text=True).strip()
            cmd = ["sudo", "-u", user, f"XDG_RUNTIME_DIR=/run/user/{uid}"] + cmd
        self.parec = subprocess.Popen(cmd, stdout=subprocess.PIPE, env=env, bufsize=0)
        return self.parec.stdout

    def stop(self):
        if self.parec:
            try: self.parec.terminate()
            except Exception: pass
        if self.prev_sink and not self.managed_routing:
            self._run_user(["pactl", "set-default-sink", self.prev_sink])
        if self.mod_id:
            self._run_user(["pactl", "unload-module", self.mod_id])
            print("[PW] Cleaned up virtual sink & restored previous default sink.", flush=True)

class PipeWireMicSource:
    """PipeWire 32 kHz mono virtual microphone ('ROG Cetra Mic (Omni Unified)') via module-pipe-source."""
    def __init__(self, name="omni_unified_cetra_mic", desc="ROG Cetra Mic (Omni Unified)", fifo="/tmp/omni_cetra_mic.fifo"):
        self.name = name
        self.desc = desc
        self.fifo = fifo
        self.mod_id = None
        self.fd = None
        self._t0 = None
        self._samps = 0

    def _run_user(self, cmd):
        uid = int(os.environ.get("SUDO_UID", os.getuid()))
        env = os.environ.copy()
        env["XDG_RUNTIME_DIR"] = f"/run/user/{uid}"
        if os.geteuid() == 0 and uid != 0:
            user = subprocess.check_output(["id", "-nu", str(uid)], text=True).strip()
            cmd = ["sudo", "-u", user, f"XDG_RUNTIME_DIR=/run/user/{uid}"] + cmd
        return subprocess.run(cmd, env=env, capture_output=True, text=True)

    def start(self):
        try:
            if os.path.exists(self.fifo):
                os.unlink(self.fifo)
        except Exception:
            pass
        # Clean up any stale mic pipe-source module from an earlier crash
        ms = self._run_user(["pactl", "list", "short", "modules"])
        if ms.returncode == 0:
            for line in ms.stdout.splitlines():
                if self.name in line:
                    mid = line.split()[0]
                    if mid.isdigit():
                        self._run_user(["pactl", "unload-module", mid])
        r = self._run_user([
            "pactl", "load-module", "module-pipe-source",
            f"source_name={self.name}",
            f"file={self.fifo}",
            f"source_properties=device.description={self.desc.replace(' ', '_')}",
            "rate=32000", "channels=1", "format=s16le",
        ])
        if r.returncode != 0:
            print(f"[PW-MIC] Warning: failed to load module-pipe-source: {r.stderr.strip()}", flush=True)
            return False
        self.mod_id = r.stdout.strip()
        try:
            self.fd = os.open(self.fifo, os.O_WRONLY | os.O_NONBLOCK)
        except Exception as e:
            print(f"[PW-MIC] Warning: cannot open {self.fifo}: {e}", flush=True)
            return False
        print(f"[PW-MIC] Virtual mic '{self.desc}' active (module={self.mod_id}, 32 kHz mono LC3)!", flush=True)
        return True

    def write_pcm(self, pcm_bytes: bytes):
        if self.fd is None or not pcm_bytes:
            return
        now = time.monotonic()
        if self._t0 is None:
            self._t0 = now
            self._samps = 0
        # Match wall-clock 32 kHz rate with +-48 sample (1.5 ms) hysteresis so normal USB jitter NEVER triggers
        # sample duplication (only ~1 single inaudible +-1 sample adjustment per ~1.5 s for crystal drift)!
        expected = int((now - self._t0) * 32000.0)
        n_in = len(pcm_bytes) // 2
        lag = expected - (self._samps + n_in)
        if lag >= 48:
            pcm_bytes = pcm_bytes + pcm_bytes[-2:]
        elif lag <= -64:
            pcm_bytes = pcm_bytes[:-2]
        try:
            n = os.write(self.fd, pcm_bytes)
            self._samps += n // 2
        except BlockingIOError:
            # No app recording (FIFO full): reset clock tracker cleanly for when a recorder opens
            self._t0 = None
            self._samps = 0
        except OSError:
            pass

    def stop(self):
        if self.fd is not None:
            try: os.close(self.fd)
            except Exception: pass
            self.fd = None
        if self.mod_id:
            self._run_user(["pactl", "unload-module", self.mod_id])
            self.mod_id = None
            print("[PW-MIC] Cleaned up virtual microphone.", flush=True)
        try:
            if os.path.exists(self.fifo):
                os.unlink(self.fifo)
        except Exception:
            pass

def _drain_usb(u):
    for _ in range(32):
        if not u.read(5):
            break

def cmd_status():
    u = OmniUSB()
    try:
        _drain_usb(u)
        u.write(b"\x01")
        t_end = time.monotonic() + 0.8
        p = u.read(200)
        while p and p[0] != 0x81 and time.monotonic() < t_end:
            p = u.read(100)
        if p and p[0] == 0x81 and len(p) >= 38:
            magic = p[1:5].decode(errors="replace")
            stage = p[5]
            paired, ch_grp, cur_ch, pmode = p[6], p[7], p[8], p[9]
            b1, pfx = p[10:14], p[14:18]
            rx_ok, rx_err, rx_m, rx_k, tx_ack, hm, hk = struct.unpack_from("<IIIIIII", p, 18)
            print(f"[OMNI] {magic} stage={stage} paired={paired} ch_grp={ch_grp} cur_ch={cur_ch} pair_mode={pmode}")
            print(f"       BASE1={b1.hex()} PREFIX={pfx.hex()}")
            print(f"       ESB rx_ok={rx_ok} crc_err={rx_err} tx_ack={tx_ack} mouse={rx_m}(hid={hm}) kbd={rx_k}(hid={hk})")
        u.write(b"\x02")
        t_end = time.monotonic() + 0.8
        p2 = u.read(200)
        while p2 and p2[0] != 0x82 and time.monotonic() < t_end:
            p2 = u.read(100)
        if p2 and p2[0] == 0x82 and len(p2) >= 49:
            rec = p2[1:49]
            kpid, mpid = struct.unpack_from("<HH", rec, 38)
            print(f"[FLASH 0x3F000] valid={rec[0]} grp={rec[1]} base1={rec[4:8].hex()} pfx={rec[8:12].hex()} kbd_pid=0x{kpid:04x} mouse_pid=0x{mpid:04x}")
        u.write(b"\x06")
        t_end = time.monotonic() + 0.8
        p3 = u.read(200)
        while p3 and p3[0] != 0x86 and time.monotonic() < t_end:
            p3 = u.read(100)
        if p3 and p3[0] == 0x86 and len(p3) >= 38:
            mlen, mpkt = p3[1], p3[2:18]
            klen, kpkt = p3[18], p3[19:35]
            print(f"[ESB LAST] mouse(len={mlen}): {mpkt[:min(mlen,16)].hex()} | kbd(len={klen}): {kpkt[:min(klen,16)].hex()} | ep1_busy={p3[35]} ep2_busy={p3[36]} mode={p3[37]}")
    finally:
        u.close()

def cmd_pair_esb():
    u = OmniUSB()
    try:
        _drain_usb(u)
        u.write(b"\x03")
        p = u.read(500)
        print("[ESB] Entered ASUS Omni HKPR pairing mode (ch 80, BASE0='KBMS', PREFIX0=0xA1):", p.hex() if p else "none")
    finally:
        u.close()

def main():
    ap = argparse.ArgumentParser(description="ASUS Omni Unified 3-in-1 Audio & Control Daemon")
    ap.add_argument("--mode", choices=["music", "stereo-tone", "b0-sweep", "tone", "status", "pair-esb"], default="tone")
    ap.add_argument("--b0", type=lambda x: int(x, 0), default=0x41, help="Air-CIS b0 header byte (default 0x41)")
    ap.add_argument("--cis-a", type=int, default=2, help="cis_id for Bud A Right (default 2 -> slot2=1264us)")
    ap.add_argument("--b17-a", type=int, default=1, help="e2[17] for Bud A Right (default 1)")
    ap.add_argument("--only-right", action="store_true", help="Connect ONLY Bud A Right (diagnostic)")
    ap.add_argument("--sdu", type=lambda x: int(x, 0), default=0x1050, help="0xE0 sdu_c2p (default 0x1050)")
    ap.add_argument("--duration", type=float, default=0.0, help="Duration seconds (0=forever for music)")
    ap.add_argument("--mono", action="store_true", help="Connect Bud B Left only (85B mono)")
    ap.add_argument("--no-reconnect", action="store_true", help="Disable auto-reconnect loop in music mode")
    ap.add_argument("--tone-hz", type=float, default=0.0, help="Override stereo-tone Left & Right test freq (e.g. 1000)")
    ap.add_argument("--trace-miss", action="store_true", help="Print exact timestamps of every Lmiss/Rmiss in stereo-tone")
    ap.add_argument("--swap-buds", action="store_true", help="Connect Right (Bud A) as cid=0/+0us and Left (Bud B) as cid=1/+3000us (diagnostic)")
    ap.add_argument("--no-delay", action="store_true", help="Disable 288-sample Left delay line (diagnostic)")
    ap.add_argument("--cis-off0", type=int, default=1400, help="Override cid=0 Air-CIS offset in us (default 1400)")
    ap.add_argument("--esb-mode", type=int, default=-1, help="Set dongle ESB mode (0=off, 1=split, 2=nosplit)")
    ap.add_argument("--dup-mono", action="store_true", help="In 2-bud stereo-tone, send 85B mono payload to both buds (diagnostic)")
    ap.add_argument("--force-2bud", action="store_true", help="With --mono, force full 2-bud firmware + 170B stereo path on 1 physical earbud")
    ap.add_argument("--shared", action="store_true", default=True, help="Use Exact 0.000ms Shared 169B Single-Packet Stereo (default)")
    ap.add_argument("--dual-aa", action="store_true", help="Fallback to legacy Dual-AA +475us pair mode")
    ap.add_argument("--slot1", type=int, default=0, help="Shared mode Left ACK slot us (0=auto: 962 exact stock Cetra with mic, 1140 with --no-mic)")
    ap.add_argument("--slot2", type=int, default=0, help="Shared mode Right ACK slot us (default 0 = skip empty R slot -> 76-79%% ESB radio!)")
    ap.add_argument("--sub-int", type=int, default=0, help="Air-CIS subevent interval us (0=auto: 1660)")
    ap.add_argument("--no-mic", action="store_true", help="Disable 32 kHz earbud uplink microphone")
    ap.add_argument("--managed-routing", action="store_true", help="Let external omni_audio_router.py manage PipeWire default sink/source")
    ap.add_argument("--config", default=None, help="Path to config.json containing bud_left_mac, bud_right_mac, central_mac")
    args = ap.parse_args()
    load_mac_config(args.config)
    if args.slot1 == 0:
        args.slot1 = 1140 if args.no_mic else 962
    if args.dual_aa:
        args.shared = False
    sub_int = args.sub_int if args.sub_int > 0 else 1660
    if args.shared and args.b0 == 0x41 and args.no_mic:
        args.b0 = 0x51
    c_max_pdu = 169 if args.sdu > 0x1050 else 80
    s2_e4 = args.slot2 if args.slot2 > 0 else (args.slot1 + 142)
    s2_mic_e4 = args.slot2 if args.slot2 > 0 else (args.slot1 + 302)
    e4_pdu = build_llcp_e4(sub_int=sub_int, slot1=args.slot1, slot2=s2_e4, slot2_mic=s2_mic_e4, c_max_pdu=c_max_pdu)

    if args.mode == "status":
        return cmd_status()
    if args.mode == "pair-esb":
        return cmd_pair_esb()
    if not (BUD_B_MAC and BUD_A_MAC and LOCAL_MAC):
        raise SystemExit(
            "Missing MAC configuration! Copy host/config.example.json to host/config.json "
            "(or ~/.config/asus-unified-rf-dongle/config.json) and fill in bud_left_mac, bud_right_mac, and central_mac, "
            "or set OMNI_BUD_LEFT_MAC, OMNI_BUD_RIGHT_MAC, OMNI_CENTRAL_MAC."
        )

    stop_flag = False
    def _sig(*_):
        nonlocal stop_flag
        stop_flag = True
    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    # In music mode, keep the PipeWire sink & virtual mic alive across earbud sleep/case/reconnect cycles!
    pw = None
    pw_mic = None
    mic_dec = None
    pcm_buf = bytearray()
    buf_lock = threading.Lock()
    if args.mode == "music":
        write_cetra_state(0, [])
        pw = PipeWireSink(managed_routing=args.managed_routing)
        stream = pw.start()
        if not args.no_mic:
            mic_dec = LC3MicDecoder()
            pw_mic = PipeWireMicSource()
            pw_mic.start()
        def reader():
            while not stop_flag:
                chunk = stream.read(1920)
                if not chunk:
                    break
                with buf_lock:
                    pcm_buf.extend(chunk)
                    if len(pcm_buf) > 76800:
                        del pcm_buf[:len(pcm_buf) - 28800]
        threading.Thread(target=reader, daemon=True).start()

    try:
      while not stop_flag:
        try:
            ctl = OmniController()
        except Exception as e:
            if args.mode != "music" or args.no_reconnect:
                raise
            print(f"[WAIT] Waiting for Omni Unified dongle (2fe3:0005): {e}", flush=True)
            time.sleep(2.0)
            continue
        try:
            if LOCAL_MAC:
                ctl.usb.write(bytes([0x19]) + LOCAL_MAC)
                ctl.pump(0.02)
            if args.esb_mode in (0, 1, 2):
                ctl.usb.write(bytes([0x05, args.esb_mode]))
                ctl.pump(0.05)
            active_cids = []
            if args.only_right:
                ok_a = ctl.connect_and_pair_sc(0, BUD_A_MAC, scan_timeout=8.0, e4_pdu=e4_pdu)
                if ok_a:
                    active_cids.append(0)
            else:
                mac0 = BUD_A_MAC if args.swap_buds else BUD_B_MAC
                mac1 = BUD_B_MAC if args.swap_buds else BUD_A_MAC
                # Quick 4s cooperative scan on Left first; if awake it locks in <0.5s!
                # Only retry if Left actually connected & hit a transient SMP/ENC glitch (never waste time if asleep in case).
                want_mic = (args.mode == "music") and (not args.no_mic)
                for attempt in range(2):
                    ok_b = ctl.connect_and_pair_sc(0, mac0, scan_timeout=4.0, e4_pdu=e4_pdu, enable_mic=want_mic)
                    if ok_b:
                        active_cids.append(0)
                        break
                    saw_b = ctl.conns[0]["connected"]
                    ctl.usb.write(bytes([0x15, 0]))
                    ctl.pump(0.25)
                    if not saw_b and args.mode == "music":
                        break
                if not args.mono and args.mode in ("music", "stereo-tone", "b0-sweep"):
                    solo_r = (len(active_cids) == 0)
                    for attempt in range(2):
                        ok_a = ctl.connect_and_pair_sc(1, mac1, scan_timeout=4.0, e4_pdu=DONGLE_LLCP_E4 if solo_r else e4_pdu, solo_bud=solo_r, enable_mic=(want_mic and solo_r))
                        if ok_a:
                            active_cids.append(1)
                            break
                        saw_a = ctl.conns[1]["connected"]
                        ctl.usb.write(bytes([0x15, 1]))
                        ctl.pump(0.25)
                        if solo_r and not saw_a and args.mode == "music":
                            break
            print(f"=== Connected earbuds: {active_cids} (0=Left, 1=Right) ===", flush=True)
            if not active_cids:
                if args.mode == "music":
                    write_cetra_state(0, [])
                if args.mode == "music" and not args.no_reconnect and not stop_flag:
                    print("[WAIT] No earbuds awake yet; retrying in 2s...", flush=True)
                    time.sleep(2.0)
                    continue
                break

            if args.only_right:
                orig_build_e0 = ctl.build_e0
                orig_build_e2 = ctl.build_e2
                ctl.build_e0 = lambda inst, mn, mx=25000, cis_id=1, sdu_c2p=0x1050, sub_int=1660: orig_build_e0(inst, mn, mx, cis_id=args.cis_a, sdu_c2p=sdu_c2p, sub_int=sub_int)
                def _e2_override(aa, iv, sk, inst, off, cis_id=1, slots=(0, 962, 1264, 0xFFFFFFFF, 0xFFFFFFFF), ch_map=b"\xff\xff\xff\xff\x1f", sync_delay=4980):
                    b = bytearray(orig_build_e2(aa, iv, sk, inst, off, cis_id=args.b17_a, slots=(0, args.slot1, args.slot2, 0xFFFFFFFF, 0xFFFFFFFF), ch_map=ch_map, sync_delay=sync_delay))
                    return bytes(b)
                ctl.build_e2 = _e2_override

            use_shared = args.shared and (len(active_cids) >= 2 or args.only_right or args.force_2bud)
            # Match 1-bud slot1 to what that bud actually received in 0xE4 (cid=0 got args.slot1, solo cid=1 got 962)
            eff_slot1 = args.slot1 if (use_shared or active_cids == [0]) else 962
            if not ctl.establish_shared_aircis(active_cids, cis_id_a=args.cis_a, sdu_c2p=args.sdu, e2_b17_a=args.b17_a, force_n_buds=2 if (args.only_right or args.force_2bud) else None, cis_off0=args.cis_off0, shared=use_shared, slot1=eff_slot1, slot2=args.slot2 if use_shared else 1264, sub_int=sub_int if use_shared else 1660):
                print("[ERR] Failed to lock Air-CIS anchor!", flush=True)
                if args.mode == "music" and not args.no_reconnect and not stop_flag:
                    time.sleep(1.5)
                    continue
                break

            stereo = (len(active_cids) >= 2) or args.force_2bud or (args.only_right and args.shared)
            enc = LC3PlusEncoder(80)
            enc.use_delay = not args.no_delay

            if args.mode in ("tone", "stereo-tone"):
                frames = [bytes.fromhex("40010502f6")] * 5
                ph_l, ph_r = 0.0, 0.0
                dur_s = args.duration if args.duration > 0 else (6.0 if stereo else 3.0)
                n_frames = int(dur_s * 200)
                third = n_frames // 3
                for idx in range(n_frames):
                    pcm = (ctypes.c_int16 * 960)()
                    if stereo:
                        if args.tone_hz > 0:
                            fl = args.tone_hz if idx < third else (0.0 if idx < 2 * third else args.tone_hz)
                            fr = 0.0          if idx < third else (args.tone_hz if idx < 2 * third else args.tone_hz * 1.5)
                        else:
                            fl = 330.0 if idx < third else (0.0 if idx < 2 * third else 440.0)
                            fr = 0.0   if idx < third else (880.0 if idx < 2 * third else 659.25)
                    else:
                        fl, fr = (args.tone_hz if args.tone_hz > 0 else 523.25), 0.0
                    for i in range(480):
                        pcm[2 * i] = int(20000 * math.sin(ph_l)) if fl else 0
                        pcm[2 * i + 1] = int(20000 * math.sin(ph_r)) if fr else 0
                        ph_l += 2 * math.pi * fl / 96000
                        ph_r += 2 * math.pi * fr / 96000
                    if stereo and not args.dup_mono:
                        frames.append(enc.encode_stereo_frame(pcm, b0=args.b0, shared=args.shared))
                    else:
                        frames.append(enc.encode_mono_frame(pcm, b0=args.b0))

                print(f"[AUDIO] Streaming {len(frames)/200:.1f}s {'2-BUD STEREO (' + str(round(dur_s/3,1)) + 's Left -> Right -> Both)' if stereo else 'MONO'} @ 96 kHz LC3plus HR!", flush=True)
                i = 0
                while i < 8 and i < len(frames):
                    ctl.tx_audio_frame(frames[i])
                    i += 1
                last_evt = ctl.audio_evt_cnt
                t1 = time.monotonic()
                t_log = t1
                if args.trace_miss:
                    ctl.trace_t0 = t1
                    ctl.trace_events = []
                ctl.stat_evts = ctl.stat_ack0 = ctl.stat_ack1 = ctl.stat_se2_l = ctl.stat_se2_r = ctl.stat_popped = 0
                while i < len(frames) and not stop_flag and time.monotonic() - t1 < (len(frames) / 200.0 + 3.0):
                    ctl.pump(0.002)
                    evt_adv = (ctl.audio_evt_cnt - last_evt) & 0xFFFF
                    if evt_adv > 0:
                        last_evt = ctl.audio_evt_cnt
                        to_send = min(max(0, ctl.audio_free_slots - 7), 6, len(frames) - i)
                        for _ in range(to_send):
                            ctl.tx_audio_frame(frames[i])
                            ctl.audio_free_slots = max(0, ctl.audio_free_slots - 1)
                            i += 1
                    now = time.monotonic()
                    if now - t_log >= 2.0:
                        evn = max(ctl.stat_evts, 1)
                        ldt = f"{min(ctl.diag_l_dt)}..{max(ctl.diag_l_dt)}" if ctl.diag_l_dt else "-"
                        rdt = f"{min(ctl.diag_r_dt)}..{max(ctl.diag_r_dt)}" if ctl.diag_r_dt else "-"
                        print(f"  t={now-t1:.1f}s sent={i}/{len(frames)} Lmiss={evn-ctl.stat_ack0}/{evn} Rmiss={evn-ctl.stat_ack1}/{evn} hwUnd={evn-ctl.stat_popped} se2L={100*ctl.stat_se2_l/evn:.0f}% se2R={100*ctl.stat_se2_r/evn:.0f}% addr={ctl.diag_l_addr},{ctl.diag_r_addr} Ldt={ldt} Rdt={rdt} txLate={ctl.diag_tx_max[0]},{ctl.diag_tx_max[1]}", flush=True)
                        ctl.stat_evts = ctl.stat_ack0 = ctl.stat_ack1 = ctl.stat_se2_l = ctl.stat_se2_r = ctl.stat_popped = 0
                        ctl.diag_l_addr = ctl.diag_r_addr = ctl.diag_r_crc = 0
                        ctl.diag_l_dt.clear(); ctl.diag_r_dt.clear(); ctl.diag_tx_max = [0, 0]
                        t_log = now
                evn = max(ctl.stat_evts, 1)
                ldt = f"{min(ctl.diag_l_dt)}..{max(ctl.diag_l_dt)}" if ctl.diag_l_dt else "-"
                rdt = f"{min(ctl.diag_r_dt)}..{max(ctl.diag_r_dt)}" if ctl.diag_r_dt else "-"
                print(f"[AUDIO] Done! Sent {i}/{len(frames)} frames in {time.monotonic()-t1:.2f}s! final Lmiss={evn-ctl.stat_ack0}/{evn} Rmiss={evn-ctl.stat_ack1}/{evn} addr={ctl.diag_l_addr},{ctl.diag_r_addr} Ldt={ldt} Rdt={rdt}", flush=True)
                if args.trace_miss and getattr(ctl, "trace_events", None):
                    se2l_ev = [e for e in ctl.trace_events if (e[3] & 2)]
                    l_ev = [e for e in ctl.trace_events if e[1] == 0]
                    r_ev = [e for e in ctl.trace_events if e[2] == 0]
                    print(f"[TRACE] Total se2L={len(se2l_ev)}, Lmiss={len(l_ev)}, Rmiss={len(r_ev)}", flush=True)
                    for e in se2l_ev[:40]:
                        print(f"  [SE2L]  t={e[0]:6.3f}s ackL={e[1]} flags=0x{e[3]:02x} ch={e[6]}", flush=True)
                    for e in l_ev[:20]:
                        print(f"  [LMISS] t={e[0]:6.3f}s flags=0x{e[3]:02x} ch={e[6]}", flush=True)
                break

            elif args.mode == "b0-sweep":
                candidates = [
                    (0x41, 330.0), (0x43, 392.0), (0x45, 440.0), (0x42, 494.0),
                    (0x51, 523.25), (0x55, 587.33), (0x61, 659.25), (0xC1, 783.99),
                    (0xC3, 880.0), (0xC5, 987.77),
                ]
                frames = [bytes.fromhex("40010502f6")] * 5
                step_labels = []
                ph_r = 0.0
                for b0_cand, freq_r in candidates:
                    step_labels.append((len(frames), b0_cand, freq_r))
                    for _ in range(160):
                        pcm = (ctypes.c_int16 * 960)()
                        for j in range(480):
                            pcm[2 * j] = 0
                            pcm[2 * j + 1] = int(20000 * math.sin(ph_r))
                            ph_r += 2 * math.pi * freq_r / 96000
                        frames.append(enc.encode_stereo_frame(pcm, b0=b0_cand, shared=args.shared))
                print(f"[SWEEP] Streaming {len(frames)/200:.1f}s b0 stereo sweep (Left=SILENT, Right=ascending tone)!", flush=True)
                i = 0
                while i < 4 and i < len(frames):
                    ctl.tx_audio_frame(frames[i]); i += 1
                last_evt = ctl.audio_evt_cnt
                t1 = time.monotonic()
                next_lbl = 0
                while i < len(frames) and not stop_flag and time.monotonic() - t1 < (len(frames) / 200.0 + 2.0):
                    ctl.pump(0.002)
                    delta = (ctl.audio_evt_cnt - last_evt) & 0xFFFF
                    if delta > 0:
                        last_evt = ctl.audio_evt_cnt
                        for _ in range(min(delta, 4, len(frames) - i)):
                            if next_lbl < len(step_labels) and i >= step_labels[next_lbl][0]:
                                _, b0c, frq = step_labels[next_lbl]
                                evn = max(ctl.stat_evts, 1)
                                print(f"  >>> STEP {next_lbl}: b0=0x{b0c:02X} Right={frq:.0f}Hz (L_ack={100*ctl.stat_ack0/evn:.0f}% R_ack={100*ctl.stat_ack1/evn:.0f}% se2L={100*ctl.stat_se2_l/evn:.0f}% s2={ctl.s2_info})", flush=True)
                                ctl.stat_evts = ctl.stat_ack0 = ctl.stat_ack1 = ctl.stat_se2_l = ctl.stat_se2_r = 0
                                next_lbl += 1
                            ctl.tx_audio_frame(frames[i]); i += 1
                print(f"[SWEEP] Done! Sent {i}/{len(frames)} frames.", flush=True)
                break

            elif args.mode == "music":
                with buf_lock:
                    pcm_buf.clear()
                if pw_mic and mic_dec:
                    ctl.ul_mic_cb = lambda _evt, ul: pw_mic.write_pcm(mic_dec.decode(ul))
                for _ in range(8):
                    ctl.tx_audio_frame(bytes.fromhex("40010502f6"))

                print(f"[MUSIC] LIVE 96 kHz {'STEREO (2-BUD)' if stereo else 'MONO (1-BUD)'} PipeWire streaming! Ctrl-C to stop.", flush=True)
                eff_buds = len(active_cids)
                write_cetra_state(eff_buds, active_cids)
                sent = 0
                underruns = 0
                drifts_up = 0
                drifts_dn = 0
                zero_ack_windows = 0
                t_start = time.monotonic()
                t_log = t_start
                silence = (ctypes.c_int16 * 960)()
                last_evt = ctl.audio_evt_cnt
                primed = False
                while not stop_flag:
                    if args.duration > 0 and (time.monotonic() - t_start) >= args.duration:
                        stop_flag = True
                        break
                    ctl.pump(0.002)
                    evt_adv = (ctl.audio_evt_cnt - last_evt) & 0xFFFF
                    if evt_adv > 0:
                        last_evt = ctl.audio_evt_cnt
                        need = min(max(0, ctl.audio_free_slots - 7), 6)
                        for _ in range(need):
                            n_want = 480
                            raw = None
                            with buf_lock:
                                avail_frames = len(pcm_buf) // 4
                                if not primed and avail_frames >= 2880:
                                    primed = True
                                if primed:
                                    if avail_frames > 6720:
                                        n_want = 481
                                        drifts_up += 1
                                    elif avail_frames < 960 and avail_frames >= 479:
                                        n_want = 479
                                        drifts_dn += 1
                                    nb = n_want * 4
                                    if len(pcm_buf) >= nb:
                                        raw = bytes(pcm_buf[:nb])
                                        del pcm_buf[:nb]
                                    else:
                                        primed = False
                            if raw is not None:
                                pcm_raw = (ctypes.c_int16 * (n_want * 2)).from_buffer_copy(raw)
                                pcm = enc._micro_resample_stereo(pcm_raw, n_want)
                            else:
                                pcm = silence
                                if sent > 40:
                                    underruns += 1
                            frame = enc.encode_stereo_frame(pcm, b0=args.b0, shared=use_shared) if stereo else enc.encode_mono_frame(pcm, b0=0x41)
                            ctl.tx_audio_frame(frame)
                            ctl.audio_free_slots = max(0, ctl.audio_free_slots - 1)
                            sent += 1
                    now = time.monotonic()
                    if now - t_log >= 2.0:
                        # Optional live ESB mode A/B override via /tmp/omni_esb_mode ('0'=off, '1'=split, '2'=nosplit)
                        try:
                            if os.path.exists("/tmp/omni_esb_mode"):
                                m_str = open("/tmp/omni_esb_mode").read().strip()
                                if m_str in ("0", "1", "2") and getattr(ctl, "_esb_mode", 1) != int(m_str):
                                    ctl._esb_mode = int(m_str)
                                    ctl.usb.write(bytes([0x05, ctl._esb_mode]))
                                    print(f"[A/B] Live ESB mode -> {ctl._esb_mode} (0=OFF, 1=SPLIT, 2=NOSPLIT)", flush=True)
                        except Exception:
                            pass
                        ctl.usb.write(b"\x01")
                        ctl.pump(0.005)
                        fps = sent / (now - t_start)
                        evn = max(ctl.stat_evts, 1)
                        l_pct = 100 * ctl.stat_ack0 / evn
                        r_pct = 100 * ctl.stat_ack1 / evn
                        _, _, _, rx_ok, rx_m, hm, rx_k, hk = ctl.esb_stats
                        rx_err, m_ch, k_ch, m_hops, k_hops, ep1_sk, m_nod, rxq_o = ctl.esb_xray
                        with buf_lock:
                            q_ms = len(pcm_buf) / (96.0 * 4.0)
                        ldt = f"{min(ctl.diag_l_dt)}..{max(ctl.diag_l_dt)}" if ctl.diag_l_dt else "-"
                        rdt = f"{min(ctl.diag_r_dt)}..{max(ctl.diag_r_dt)}" if ctl.diag_r_dt else "-"
                        l_miss = evn - ctl.stat_ack0
                        r_miss = evn - ctl.stat_ack1
                        hw_und = evn - ctl.stat_popped
                        top_l = sorted(ctl.ch_miss_l.items(), key=lambda kv: -kv[1])[:4]
                        top_r = sorted(ctl.ch_miss_r.items(), key=lambda kv: -kv[1])[:4]
                        print(f"[MUSIC] t={now-t_start:.1f}s sent={sent} ({fps:.1f} fps) Lmiss={l_miss}/{evn}(se3={ctl.stat_se3_l}) Rmiss={r_miss}/{evn} mic={ctl.stat_ul_mic}/{evn} hwUnd={hw_und} se2L={100*ctl.stat_se2_l/evn:.0f}% se2R={100*ctl.stat_se2_r/evn:.0f}% free={ctl.audio_free_slots} q={q_ms:.0f}ms und={underruns} adj=+{drifts_up}/-{drifts_dn} | XRAY Ldt={ldt} Rdt={rdt} txLate={ctl.diag_tx_max[0]},{ctl.diag_tx_max[1]} acl={ctl.acl_miss[0]},{ctl.acl_miss[1]} chL={top_l} chR={top_r} | ESB m={rx_m}({hm}) k={rx_k}({hk}) crc={rx_err} ch={m_ch}/{k_ch} hop={m_hops}/{k_hops}", flush=True)
                        ctl.stat_evts = ctl.stat_ack0 = ctl.stat_ack1 = ctl.stat_se2_l = ctl.stat_se2_r = ctl.stat_se3_l = ctl.stat_popped = ctl.stat_ul_mic = 0
                        ctl.diag_l_addr = ctl.diag_r_addr = ctl.diag_r_crc = 0
                        ctl.diag_l_dt.clear(); ctl.diag_r_dt.clear(); ctl.diag_tx_max = [0, 0]
                        t_log = now
                        # Detect 2-bud -> 1-bud (Right bud put back in case while Left stays out) via cid=1 ACL misses!
                        if len(active_cids) >= 2:
                            new_eff = 1 if ctl.acl_miss[1] >= 35 else (2 if ctl.acl_miss[1] < 15 else eff_buds)
                            if new_eff != eff_buds:
                                eff_buds = new_eff
                                write_cetra_state(eff_buds, [0] if eff_buds == 1 else active_cids)
                                print(f"[STATE] Active earbuds changed -> {eff_buds} (acl_miss={ctl.acl_miss})", flush=True)
                        # Auto-reconnect if BOTH earbuds disconnected/slept (0% ACK for 4 consecutive seconds)
                        if not args.no_reconnect and l_pct == 0 and r_pct == 0:
                            zero_ack_windows += 1
                            if zero_ack_windows >= 2:
                                print("[RECONNECT] Both earbuds inactive (0% ACK) — re-scanning...", flush=True)
                                write_cetra_state(0, [])
                                break
                        else:
                            zero_ack_windows = 0
        except OSError as e:
            if args.mode != "music" or args.no_reconnect or stop_flag:
                raise
            print(f"[RECONNECT] USB error ({e}) — waiting 2s to reconnect...", flush=True)
            time.sleep(2.0)
        finally:
            if args.mode == "music":
                write_cetra_state(0, [])
            try:
                if args.esb_mode == 0:
                    ctl.usb.write(bytes([0x05, 1]))
                ctl.usb.write(b"\x22")
                for cid in (0, 1):
                    ctl.usb.write(bytes([0x15, cid]))
            except Exception:
                pass
            try:
                ctl.usb.close()
            except Exception:
                pass
        if args.mode != "music" or args.no_reconnect:
            break
    finally:
        if args.mode == "music":
            write_cetra_state(0, [])
        if pw_mic:
            pw_mic.stop()
        if pw:
            pw.stop()

if __name__ == "__main__":
    main()
