# Engineering Notes: Building a 4-in-1 Firmware for the ASUS ROG Omni Receiver

This document records how `asus-unified-rf-dongle` was reverse-engineered, the hardware constraints we hit on the single-radio `nRF52820`, every major bug encountered during bring-up, and the exact fixes that resolved them.

---

## 1. Hardware Architecture & Constraints

The ASUS ROG Omni receiver is built around a **Nordic nRF52820** (64 MHz Cortex-M4, 32 KiB RAM, 256 KiB Flash, Full-Speed USB, single 2.4 GHz multiprotocol radio supporting BLE 1M/2M and Nordic ESB).

The core engineering challenge is sharing **one physical 2.4 GHz radio** across four real-time streams with strict sub-millisecond timing:

| Function | Radio Protocol | Cadence / Timing Budget |
|---|---|---|
| **ROG Cetra Playback** | Airoha ULL 2.0 Air-CIS (BLE 2M, AES-CCM encrypted) | 96 kHz LC3plus HR, 5 ms interval (`200 fps`), shared 169-byte stereo packet |
| **ROG Cetra Microphone** | Airoha ULL 2.0 Air-CIS uplink | 32 kHz wideband mono LC3 (40 B / 64 kbps), 5 ms interval |
| **ROG Harpe Ace Mouse** | ASUS Omni ESB (`UNIFY_C`, 2 Mbps) | 1000 Hz (1 ms USB HID + 500 µs TDM slot) |
| **ROG Falchion RX Keyboard** | ASUS Omni ESB (`UNIFY_C`, 2 Mbps) | 1000 Hz NKRO + 300 ms `0xD5` RGB keepalive |

To leave enough RAM, CPU, and microsecond-level radio determinism without RTOS jitter, the firmware is written completely bare-metal (`~19.5 KiB` flash, zero SoftDevice/Zephyr overhead), with a custom USB composite stack (`usbd.c`: HID Mouse, HID NKRO Keyboard, Vendor Bulk EP3 for audio/BLE control, and CDC ACM recovery port).

---

## 2. Bootloader & Brick-Proof Chainloader

Disassembling ASUS's Windows updater (`peripheral_fwu_pro.exe`) and the receiver's `V02_00_06` HID bootloader (`0b05:1acf`) revealed:

- Flash below `0x0C000` is bootloader-protected; the bootloader refuses to erase or write it.
- Slot 0 (`0x0C000..0x1BFFF`, 64 KiB) is booted only when the last 32-bit word (`0x1BFFC`) matches the 32-bit sum of all preceding words in the slot.
- The bootloader also permits erasing and writing the upper flash region (`0x1C000..0x37FFF`, 112 KiB) while leaving the factory/user ESB pairing page at `0x3F000` untouched.

To avoid ever bricking a dongle during rapid firmware iteration, we placed a 320-byte assembly chainloader (`chainloader/chainload.S`) in slot 0 (`0x0C000`) and linked the actual firmware at `0x1C000`. The chainloader inspects `NRF_POWER->RESETREAS` for watchdog or lockup resets and checks the upper vector table before relocating `VTOR` to `0x1C000`. Any crash, watchdog timeout, or failed USB enumeration within 15 seconds writes `0xDEADBEEF` to `0x20000000` and drops straight back into `0b05:1acf`.

---

## 3. Reverse-Engineering Airoha ULL 2.0 Air-CIS Audio & Mic

The ROG Cetra True Wireless SpeedNova earbuds do not use standard Bluetooth Classic A2DP or standard LE Audio ISO CIS in 2.4 GHz mode. Capturing `btmon` traces between the earbuds and the stock Cetra dongle uncovered Airoha's proprietary **ULL 2.0 Air-CIS** protocol over BLE 2M:

1. **Connection & Pairing**: Standard BLE extended advertising scan → `CONNECT_IND` using the earbuds' bonded Central MAC → BLE Secure Connections (P-256 ECDH + AES-CMAC `f4`/`f5`/`f6`, implemented in pure Python + OpenSSL `libcrypto` on the host) → AES-CCM link encryption → switch to 2M PHY.
2. **Airoha L2CAP Channel `0x0101`**: Exchanges control frames (`0x0E01`, `0x1101`, `0x0F00`) and negotiates the Air-CIS timing profile via vendor LLCP `0xE4`, `0xE0` (request), `0xE1` (earbud anchor response), and `0xE2` (start with shared Access Address, IV, Session Key, channel map, and microsecond slot offsets).
3. **Shared 169-Byte Single-Packet Stereo (`ΔT = 0.000 ms`)**:
   - Early prototypes sent two separate 85-byte mono packets offset by `475 µs` (dual-AA mode). That consumed too much radio airtime and caused left/right drift and ESB interference.
   - Switching to Airoha's exact shared-packet stereo format (`b0 = 0x41`, single 169-byte AES-CCM Air-CIS packet carrying both 80-byte LC3plus HR stereo channels + ULL 2.0 IEEE CRC-16 trailers at `ΔT = 0.000 ms`) cut Air-CIS radio occupancy down to `~21–24%`, leaving **`~76–79%` of total 2.4 GHz radio airtime free for the mouse and keyboard**.
4. **Adaptive BLE Channel Map**: The host reads the Omni ESB channel group and local Wi-Fi channel, masking out overlapping BLE data channels before issuing `0xE2` so Air-CIS never collides with the mouse/keyboard ESB channels or nearby Wi-Fi APs.

---

## 4. Major Problems Encountered & How We Solved Them

### Problem A: Right-Earbud Low-Pitched Crackling When Uplink Mic Was Enabled
- **Symptom**: Enabling the 32 kHz earbud microphone (`40 B` LC3 uplink) made the left earbud sound clean while the right earbud developed subtle low-pitched crackling.
- **Root cause**: We had tightened the Air-CIS slot timing (`slot1`) to squeeze extra ESB airtime, shrinking the turnaround margin between the Left bud's uplink slot and the Right bud's internal DSP/radio window.
- **Fix**: Restored the exact stock Cetra timing (`slot1 = 962 µs`, `slot2_mic = 1264 µs`, preserving the exact `396 µs` turnaround margin) while skipping listening to the unused empty Right ACK slot (`slot2 = 0` on the dongle side). Right-ear audio became completely spotless alongside live 32 kHz mic capture.

### Problem B: Severe Mouse Lag & Jitter Specifically While Typing
This was the hardest problem in the entire project. Mouse movement alone felt crisp, and typing alone worked, but moving the mouse while typing produced heavy cursor stuttering and occasional stalls.

We went through four iterations before finding the exact root causes by disassembling ASUS's stock Omni firmware (`stock-7.00.02`):

1. **Failed attempt 1 — Single-channel dual-pipe (`ch 80`)**: Both mouse and keyboard transmitted on channel 80, causing `~567` on-air collisions/sec (`+1,134` CRC errors every 2 seconds).
2. **Failed attempt 2 — Dual-channel without `UNIFY_C` slot-sync (`r1 = 0xFF`)**: Sending `r1 = 0xFF` kept both peripherals in single-device mode; whenever Air-CIS briefly paused ESB, the keyboard swept all 4 channels onto the mouse's channel 80, causing `+1,143` CRC errors in 3 seconds even with Air-CIS disabled.
3. **Failed attempt 3 — Crystal `TIMER1` (`500 µs`) vs USB SOF `TIMER3` (`1000 µs`)**: Implementing ASUS's `0x55 0xD5 0x02` `UNIFY_C` slot-sync payload stopped channel collisions, but the `~25 ppm` drift between the `500 µs` crystal timer and the `1000 µs` USB SOF clock caused the mouse's transmission phase to drift across the `500 µs` slot boundary every ~10–15 seconds, creating periodic cursor freezes.
4. **Final fix — Exact USB-SOF-locked `UNIFY_C` TDM + Hardware `TIFS = 150 µs`**:
   - Wired `PPI CH[15]` (`USBD->EVENTS_SOF → TIMER3->TASKS_CLEAR`) and `PPI CH[14]` (`RADIO->EVENTS_CRCOK → TIMER3->TASKS_CAPTURE[3]`), driving both `500 µs` TDM slots directly from USB SOF (`0.000 ppm` drift, zero phase reset across Air-CIS bursts):
     - `0..499 µs`: Keyboard slot (`Pipe 2`, locked to `ch 3` via `r1 = 0`)
     - `500..999 µs`: Mouse slot (`Pipe 3`, locked to `ch 80` via `r1 = 3`)
   - Removed aggressive backup channel hopping once connected (only sweep all 4 channels during initial discovery when disconnected; once connected, lock cleanly to `ch 80` / `ch 3`, yielding `hop = 0/0`).
   - **Critical last fix — Hardware `TIFS = 150 µs`**: Previously, software triggered `RADIO_TASKS_TXEN` with 40 µs fast ramp-up (`~44 µs` total turnaround), finishing empty ACKs *before* the mouse's `150 µs` RX turnaround window even opened, which triggered 72–98% duplicate retransmission storms! Switching to exact stock hardware `TIFS = 150 µs` (`RADIO_SHORTS_READY_START | RADIO_SHORTS_END_DISABLE | RADIO_SHORTS_DISABLED_TXEN`) eliminated the duplicate storm completely.
   - **Result**: Verified in a 21.6-minute soak test (`507,146` ESB packets, `0.048%` CRC error rate, `hop = 0/0`, mouse locked at `197 ± 3 µs / 500 µs`, keyboard locked at `266 ± 5 µs / 500 µs`, `258,708` audio frames at `200.0 fps` with `0/400` misses).

### Problem C: Keyboard RGB Lighting Cutting Out
- **Symptom**: Keyboard typing worked, but the Falchion RX RGB backlight repeatedly turned off after a few seconds.
- **Root cause**: Stock ASUS Omni PRX firmware sends periodic `'IN'` protocol replies (`0xC1` awake, `0xD2` host running, `0xFD` echo) plus a 300 ms `0xD5` keyboard LED/keepawake packet inside ESB ACK payloads. Without `0xD5`, the keyboard assumes the host is idle/suspended and powers down its RGB controller.
- **Fix**: Implemented a per-pipe ESB ACK payload FIFO in `esb_omni.c` reproducing the exact `'IN'` replies and 300 ms `0xD5` LED sync (only sent when `(rx_buf[2] & 0x04) == 0` so it never collides with `UNIFY_C` sync requests).

### Problem D: Putting Earbuds in Case Froze Mouse & Keyboard
- **Symptom**: Closing the Cetra charging case while streaming caused the mouse and keyboard to lose connection until the daemon was restarted.
- **Root cause**: When both earbuds vanished, the host daemon re-entered continuous BLE scanning (`CMD 0x10`) without yielding enough clean windows to ESB, or left `ble_aircis_owns_radio()` blocking ESB during reconnect attempts.
- **Fix**: Enforced strict cooperative time-slicing during BLE scanning/reconnecting, clean `0x22`/`0x15` teardown on 4 seconds of `0%` earbud ACKs, and automatic `2 s` background retry so mouse and keyboard remain completely unaffected when earbuds power off or wake back up.

### Problem E: Earbud Microphone Quality ("Crispy" White Noise)
- **Symptom**: Early 32 kHz LC3 uplink recordings sounded harsh/white-noisy whenever speaking.
- **Root cause**: Two subtle issues — PipeWire FIFO rate matching was duplicating/dropping samples on normal USB jitter, and missed uplink frames were fed as zeroed buffers instead of invoking LC3 Packet Loss Concealment (PLC).
- **Fix**: Passed `None` into `liblc3` `lc3_decode()` on missed slots so genuine LC3 PLC runs, and added `±48` sample (`1.5 ms`) hysteresis to the wall-clock drift tracker in `PipeWireMicSource.write_pcm()` so normal USB jitter never duplicates samples.

### Problem F: Onboard Mouse Side-Button Keyboard Bindings (`Enter` / `Backspace`)
- **Symptom**: Side buttons mapped in onboard mouse memory to keyboard keys (`Enter` and `Backspace`) did nothing wirelessly.
- **Root cause**: Disassembling stock Omni (`0x15982`, `0xe952`) showed that when a mouse button is bound to a keyboard key, the mouse appends a trailing `0xD0` keyboard sub-report (`[0xD0, mod, keycodes...]` or 20-byte NKRO bitmap) inside the mouse ESB packet when `(b0 & 0x83) == 0x81`.
- **Fix**: Decoded trailing `0xD0` sub-reports inside `decode_mouse_pkt()` into a separate `mouse_kbd_bmp[19]` bitmap and bitwise-OR'd it with the physical keyboard bitmap in `esb_omni_poll()`. Both side buttons work simultaneously with keyboard typing without overwriting each other's held keys.

### Problem G: Black Omni vs White Omni Pairing (`0x3F000`)
- **Finding**: Both Black (mouse-bundled) and White (keyboard-bundled) ASUS Omni receivers share identical `nRF52820` silicon and `V02_00_06` bootloaders. However, the keyboard-bundled White Omni shipped with all-zero bytes in `0x3F000[12..23]` (where the mouse-bundled Black Omni stored its 12-byte ASCII serial) and resisted fresh `HKPR` mouse pairing even after echoing the pairing record.
- **Fix / Workaround**: Added checksum-validated `CMD 0x08` (`esb_omni_write_flash_rec`) so an already-paired `0x3F000` record can be backed up or migrated cleanly between Omni dongles (and pairing peripherals on stock firmware before flashing avoids re-pairing altogether).

---

## 5. Reverse-Engineering Toolkit (If You Fork This for Other Hardware)

End users installing this baseline on the supported hardware do **not** need any RF test gear. If you fork this project to support a different 2.4 GHz headset, mouse, keyboard, or USB receiver, these are the tools that actually made the reverse-engineering work:

- **Wideband 2.4 GHz SDR (HackRF One, 20 Msps)**:
  - Used at the start of the project to capture raw 20 Msps IQ over the air from the stock Cetra 2.4 GHz dongle and confirm its physical layer was standard BLE 1M/2M GFSK — proving the `nRF52820` radio inside the ASUS Omni could physically speak to the earbuds before writing any firmware.
  - Used again during bring-up when our bare-metal BLE central failed to complete extended-advertising connections: measuring exact over-the-air packet edges (`AUX_ADV_IND` duration `417.50 µs`, `AUX_CONN_REQ` duration `368.50 µs`, edge-to-edge gap `136.25 µs`, and carrier frequency offset) pinpointed the turnaround timing bug that unblocked the connection.
- **Linux Bluetooth & USB tracing (`btmon`, `usbmon`, Wireshark)**:
  - `btmon` captures between the stock Cetra dongle and earbuds exposed the Airoha L2CAP `0x0101` control channel and vendor LLCP `0xE0`/`0xE1`/`0xE2`/`0xE4` Air-CIS negotiation.
  - USB HID/control captures of ASUS's updater (`peripheral_fwu_pro.exe`) documented the `0b05:1acf` bootloader command set.
- **ARM Thumb-2 disassembly (`arm-none-eabi-objdump` / Ghidra)**:
  - Disassembling the stock Omni receiver firmware (`stock-7.00.02`) was essential for recovering the exact `UNIFY_C` `0x55 0xD5 0x02` TDM slot-sync formula, the 18-group ESB channel table, the `300 ms` `0xD5` keyboard RGB keepalive, the `HKPR` pairing record layout at `0x3F000`, and the trailing `0xD0` mouse-to-keyboard sub-report format.
- **A spare donor dongle**:
  - Having a second ASUS Omni receiver on hand meant we could keep a known-good backup dongle untouched while developing and testing on the first unit.
