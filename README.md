# asus-unified-rf-dongle

Experimental bare-metal `nRF52820` firmware and Linux PipeWire host daemon that consolidates **four wireless functions across three ASUS ROG peripherals onto a single ASUS ROG Omni Receiver**:

1. **ASUS ROG Cetra True Wireless SpeedNova (Audio)**: 96 kHz stereo playback (LC3plus HR, 5 ms frames) over Airoha ULL 2.0 2.4 GHz Air-CIS.
2. **ASUS ROG Cetra True Wireless SpeedNova (Microphone)**: 32 kHz mono wideband uplink (LC3, 5 ms / 64 kbps) exposed as a PipeWire source.
3. **ASUS ROG Harpe Ace Aim Lab (Mouse)**: 1000 Hz USB HID over ASUS Omni ESB (`UNIFY_C` TDM), including onboard `0xD0` side-button keyboard remaps.
4. **ASUS ROG Falchion RX Low Profile (Keyboard)**: 1000 Hz NKRO USB HID + solid RGB lighting keepalive.

All three peripherals operate independently: putting the earbuds back in their case keeps the mouse and keyboard working with no freeze, and mouse + keyboard continue to work standalone as standard USB HID devices even when the host audio daemon is stopped.

> **Disclaimer — Experimental Project**
>
> This started as a reverse-engineering experiment to avoid carrying two separate 2.4 GHz dongles (the Omni receiver and the Cetra USB-C dongle). It works reliably as a daily driver on the author's setup, but installing it requires comfort with ARM toolchains, USB HID flashing, and extracting your own earbuds' BLE addresses. You flash your dongle at your own risk.

---

## Tested Hardware & Scope

This firmware has **only** been tested on the following exact combination:

| Component | Tested Model | Notes |
|---|---|---|
| **Dongle** | ASUS ROG Omni Receiver (`nRF52820`, bootloader `V02_00_06`) | Tested on both Black (mouse-bundled) and White (keyboard-bundled) units |
| **Earbuds** | ASUS ROG Cetra True Wireless SpeedNova | 2.4 GHz ULL 2.0 mode |
| **Mouse** | ASUS ROG Harpe Ace Aim Lab (`PID 0x1A94`) | 2.4 GHz RF mode |
| **Keyboard** | ASUS ROG Falchion RX Low Profile (`PID 0x1B06`) | 2.4 GHz RF mode |
| **Host OS** | Linux (Fedora) with PipeWire & `liblc3` | Host daemon uses Linux `usbdevfs` + `pactl` / `parec` |

### What Is NOT Supported

- **No ASUS Armoury Crate / Aura Sync / wireless configuration protocol.** The custom firmware does not implement ASUS's vendor HID configuration channel. You cannot change DPI steps, polling rates, lighting animations, or keyboard/mouse macros wirelessly through this dongle.
- **Workaround for custom keybinds and DPI:** Connect the mouse or keyboard over USB cable, save your DPI / lighting / button remaps to the device's **onboard memory** (via Armoury Crate or OpenRGB/supported tools), then switch back to 2.4 GHz. Onboard mouse-to-keyboard bindings (for example, side buttons mapped to `Enter` and `Backspace`) work wirelessly because the firmware decodes ASUS's trailing `0xD0` keyboard sub-reports inside mouse packets.
- **Other ROG models / Windows / macOS:** Untested. Other ASUS Omni ESB mice/keyboards may share the `UNIFY_C` packet format, and other Airoha ULL 2.0 earbuds may share parts of the Air-CIS handshake, but expect to adapt PIDs, report decoders, or LLCP parameters if you fork this for different hardware.

---

## Repository Layout

```text
firmware/        Bare-metal C firmware for nRF52820 (linked at 0x1C000, ~19.5 KiB)
chainloader/     Brick-proof 0xC000 -> 0x1C000 slot-0 chainloader (chainload.S)
tools/           Stock ASUS HID bootloader flasher (0b05:1acf), slot packer, build+flash script
host/            Linux PipeWire 96 kHz stereo + 32 kHz mic daemon & optional auto-router
packaging/       Linux udev rule and systemd --user service templates
docs/            Detailed reverse-engineering & debugging writeup (ENGINEERING_NOTES.md)
```

---

## Safety & Brick-Proof Design

The stock ASUS Omni bootloader lives below `0x0C000` and refuses to erase or write itself. This project never touches the bootloader or the `0x3F000` pairing page during firmware updates:

- **Two-slot chainloader (`chainloader/chainload.S`)**: Installed once into slot 0 (`0x0C000`), while the main firmware is flashed to the upper region (`0x1C000..0x37FFF`). Before jumping to `0x1C000`, the chainloader checks `NRF_POWER->RESETREAS` (`DOG` / `LOCKUP`) and validates the upper vector table; on any fault it writes `0xDEADBEEF` to `0x20000000` and resets straight back into the stock USB HID bootloader (`0b05:1acf`).
- **Multiple recovery hatches in firmware**:
  - Vendor USB control request `EP0 0xB0` (`bmRequestType=0x40, bRequest=0xB0`) reboots to bootloader.
  - USB CDC ACM 1200-baud touch reboots to bootloader.
  - Sending `'B'` on CDC data OUT reboots to bootloader.
  - 15-second unconfigured USB guard: if USB never configures after boot, firmware drops back to bootloader automatically.
  - 60-second hardware watchdog (`WDT`) + HardFault handler both force a clean reboot back into bootloader.
- **Preserves `0x3F000`**: Your dongle's factory/existing ASUS Omni ESB pairing record at `0x3F000` is untouched across flashes.

---

## Prerequisites

1. **ARM bare-metal toolchain**: `arm-none-eabi-gcc`, `arm-none-eabi-objcopy`, `arm-none-eabi-size` (on Fedora: `sudo dnf install arm-none-eabi-gcc-cs arm-none-eabi-newlib`; on Debian/Ubuntu: `sudo apt install gcc-arm-none-eabi`).
2. **Linux audio & crypto runtime**:
   - Python 3.10+
   - PipeWire with `pipewire-pulse` (`pactl`, `parec`)
   - OpenSSL `libcrypto.so.3`
   - Google's open-source `liblc3` (`liblc3.so.1`, on Fedora: `sudo dnf install liblc3`; on Debian/Ubuntu: `sudo apt install liblc3-1`)
3. **Your earbuds' BLE MAC addresses and bonded Central MAC**:
   - The Cetra SpeedNova earbuds pair to a specific Central public BLE MAC address (either your laptop's Bluetooth adapter if you previously paired them, or the stock Cetra 2.4 GHz dongle's BLE MAC).
   - You need three MAC addresses for `host/config.json`:
     - `bud_left_mac` (Left earbud BLE public MAC)
     - `bud_right_mac` (Right earbud BLE public MAC)
     - `central_mac` (the Central BLE MAC your earbuds accept for SMP Secure Connections)
   - How to find them on Linux: capture a quick BLE scan (`btmon` + `bluetoothctl scan on`) with the earbuds out of their case in 2.4 GHz mode, or inspect the stock Cetra dongle / existing BlueZ bond info under `/var/lib/bluetooth/`.

---

## Step-by-Step Installation

### 1. Back up your setup and pair mouse + keyboard first (recommended)

If your mouse and keyboard are **already paired** to the ASUS Omni receiver you plan to flash, **do not reset them** — flashing preserves `0x3F000`, so both will continue working immediately after flashing.

*(Note: `omni_audio_daemon.py --mode pair-esb` implements ASUS's `HKPR` pairing handshake, which worked directly on a mouse-bundled Black Omni, though a keyboard-bundled White Omni required copying an existing valid `0x3F000` record via bulk command `0x08`. Pairing on stock firmware first avoids any pairing quirks.)*

### 2. Build and flash the chainloader + firmware

Unplug any extra ASUS Omni receivers so only the target dongle is attached, then run:

```bash
sudo bash tools/flash_omni.sh --first-install
```

This builds `firmware/omni_unified.bin` and `chainloader/chainload-slot.bin`, jumps the stock Omni (`0b05:1ace`) into its HID bootloader (`0b05:1acf`), verifies bootloader version `V02_00_06`, flashes the upper slot (`0x1C000`) first and slot 0 (`0x0C000`) second, checks the slot-0 checksum (`0xFA`), and reboots into `2fe3:0005` (`Omni Unified 3-in-1`).

For subsequent firmware rebuilds (after the chainloader is already installed):

```bash
sudo bash tools/flash_omni.sh
```

At this point your mouse and keyboard should already work as standard 1000 Hz USB HID devices, with zero host daemon running.

### 3. Configure your earbud MAC addresses

Copy the example config and fill in your three MAC addresses:

```bash
cp host/config.example.json host/config.json
$EDITOR host/config.json
```

```json
{
  "bud_left_mac": "10:7C:61:XX:XX:XX",
  "bud_right_mac": "10:7C:61:YY:YY:YY",
  "central_mac": "AA:BB:CC:DD:EE:FF"
}
```

*(Alternatively, place the file at `~/.config/asus-unified-rf-dongle/config.json`, pass `--config /path/to/config.json`, or export `OMNI_BUD_LEFT_MAC`, `OMNI_BUD_RIGHT_MAC`, and `OMNI_CENTRAL_MAC`.)*

### 4. Install the rootless udev rule

```bash
sudo cp packaging/99-omni-unified.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=2fe3 --attr-match=idProduct=0005
```

Verify rootless access and ESB radio status without `sudo`:

```bash
python3 host/omni_audio_daemon.py --mode status
```

### 5. Test live 96 kHz audio + 32 kHz mic

Take both Cetra earbuds out of their case in 2.4 GHz mode and run:

```bash
python3 host/omni_audio_daemon.py --mode music --duration 0
```

This creates:
- PipeWire sink **`ROG Cetra (Omni Unified)`** (`96 kHz`, 2-ch `s16le`)
- PipeWire source **`ROG Cetra Mic (Omni Unified)`** (`32 kHz`, 1-ch `s16le`)

### 6. Optional: Auto-start with `systemd --user`

Edit the path in `packaging/omni-unified-audio.service` if you cloned outside `~/asus-unified-rf-dongle`, then install and enable it:

```bash
mkdir -p ~/.config/systemd/user
cp packaging/omni-unified-audio.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now omni-unified-audio.service
```

Check logs anytime with:

```bash
journalctl --user -u omni-unified-audio.service -f
```

*(An example PipeWire auto-router that switches defaults based on 0 / 1 / 2 active earbuds and USB hub dock state is also included in `host/omni_audio_router.py` and `packaging/omni-audio-router.service` — edit the sink/source names at the top of `host/omni_audio_router.py` to match your own machine before enabling it.)*

---

## How It Was Built

See [docs/ENGINEERING_NOTES.md](docs/ENGINEERING_NOTES.md) for the full technical breakdown: how the ASUS Omni bootloader and `UNIFY_C` ESB protocol were disassembled, how Airoha's ULL 2.0 Air-CIS stereo + mic timing works, every major failure mode we ran into (audio crackling, mouse-while-typing jitter, keyboard RGB dropouts, duplicate ACK storms, earbud case-close hangs), and the exact fixes behind each one.

---

## License

MIT — see [LICENSE](LICENSE).
