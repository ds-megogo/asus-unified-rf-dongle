#!/usr/bin/env python3
"""Automatic PipeWire Audio Router for ROG Cetra (Omni Unified) + USB Hub + Laptop.

Routing policy (evaluated on every earbud or USB/HDMI hardware change):
  1. 1 earbud active:
       Output -> ROG Cetra (Omni Unified)
       Input  -> ROG Cetra Mic (Omni Unified)  (even when Earthworks is plugged in)
  2. 2 earbuds active:
       Output -> ROG Cetra (Omni Unified)
       Input  -> Earthworks (if connected), otherwise ROG Cetra Mic (Omni Unified)
  3. 0 earbuds active + Hub connected (Earthworks or Monitor HDMI Speaker available):
       Output -> Monitor/Hub HDMI Speaker (alsa_output.pci-0000_00_1f.3.hdmi-stereo)
       Input  -> Earthworks (if connected), otherwise Laptop Internal Mic
  4. 0 earbuds active + Hub disconnected (laptop undocked):
       Output -> Laptop Built-in Speakers (alsa_output.pci-0000_00_1f.3.analog-stereo)
       Input  -> Laptop Internal Microphone (alsa_input.pci-0000_00_1f.3.analog-stereo)
"""
import json
import os
import re
import signal
import subprocess
import threading
import time

CETRA_SINK = "omni_unified_cetra"
CETRA_MIC = "omni_unified_cetra_mic"
INTERNAL_CARD = "alsa_card.pci-0000_00_1f.3"
HUB_PROFILE = "output:hdmi-stereo+input:analog-stereo"
HUB_SINK = "alsa_output.pci-0000_00_1f.3.hdmi-stereo"
LAPTOP_PROFILE = "output:analog-stereo+input:analog-stereo"
LAPTOP_SINK = "alsa_output.pci-0000_00_1f.3.analog-stereo"
LAPTOP_MIC = "alsa_input.pci-0000_00_1f.3.analog-stereo"
EARTHWORKS_HINTS = ("Burr-Brown_from_TI_USB_audio_CODEC", "Earthworks")


def state_path() -> str:
    rdir = os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}"
    return os.path.join(rdir, "omni_cetra_state.json")


def run_pactl(*args) -> tuple[int, str]:
    r = subprocess.run(["pactl", *args], capture_output=True, text=True)
    return r.returncode, r.stdout


def read_earbud_count() -> int:
    path = state_path()
    try:
        with open(path) as f:
            d = json.load(f)
        pid = int(d.get("pid", 0))
        if pid > 0:
            os.kill(pid, 0)
        return max(0, min(2, int(d.get("buds", 0))))
    except Exception:
        return 0


def inspect_pipewire() -> dict:
    _, sinks_out = run_pactl("list", "short", "sinks")
    sinks = [ln.split("\t")[1] for ln in sinks_out.splitlines() if len(ln.split("\t")) >= 2]

    _, sources_out = run_pactl("list", "short", "sources")
    sources = {}
    for ln in sources_out.splitlines():
        parts = ln.split("\t")
        if len(parts) >= 2:
            sources[parts[0]] = parts[1]
    source_names = list(sources.values())

    earthworks = None
    for s in source_names:
        if s.endswith(".monitor"):
            continue
        if any(h.lower() in s.lower() for h in EARTHWORKS_HINTS):
            earthworks = s
            break
    if earthworks is None:
        _, full_src = run_pactl("list", "sources")
        cur_name = None
        for ln in full_src.splitlines():
            s = ln.strip()
            if s.startswith("Name:"):
                cur_name = s.split(":", 1)[1].strip()
            elif s.startswith("Description:") and cur_name and not cur_name.endswith(".monitor"):
                desc = s.split(":", 1)[1].strip()
                if any(h.lower() in desc.lower() for h in EARTHWORKS_HINTS):
                    earthworks = cur_name
                    break

    hdmi_available = False
    active_profile = ""
    _, cards_out = run_pactl("list", "cards")
    in_card = False
    for ln in cards_out.splitlines():
        if ln.startswith("Card #"):
            in_card = False
        elif ln.strip().startswith("Name:"):
            in_card = (ln.split(":", 1)[1].strip() == INTERNAL_CARD)
        elif in_card:
            st = ln.strip()
            if st.startswith("Active Profile:"):
                active_profile = st.split(":", 1)[1].strip()
            elif st.startswith("hdmi-output-0:"):
                hdmi_available = (", available)" in st) and (", not available)" not in st)

    return {
        "sinks": set(sinks),
        "sources": set(source_names),
        "source_id_map": sources,
        "earthworks": earthworks,
        "hdmi_available": hdmi_available,
        "active_profile": active_profile,
    }


def move_active_sink_inputs(target_sink: str):
    _, out = run_pactl("list", "short", "sink-inputs")
    for ln in out.splitlines():
        parts = ln.split("\t")
        if parts and parts[0].isdigit():
            run_pactl("move-sink-input", parts[0], target_sink)


def move_active_mic_outputs(target_source: str, source_id_map: dict):
    _, out = run_pactl("list", "source-outputs")
    cur_id = None
    cur_src_id = None
    skip = False

    def flush():
        if cur_id is None or skip:
            return
        cur_src_name = source_id_map.get(cur_src_id or "", "")
        if cur_src_name.endswith(".monitor"):
            return
        run_pactl("move-source-output", cur_id, target_source)

    for ln in out.splitlines():
        m = re.match(r"^Source Output #(\d+)", ln)
        if m:
            flush()
            cur_id = m.group(1)
            cur_src_id = None
            skip = False
            continue
        if cur_id is None:
            continue
        st = ln.strip()
        if st.startswith("Source:"):
            cur_src_id = st.split(":", 1)[1].strip()
        elif any(k in st for k in ('"parec"', '"Peak detect"', '"PulseAudio Volume Control"')):
            skip = True
    flush()


def apply_routing(buds: int, pw: dict):
    has_cetra_sink = CETRA_SINK in pw["sinks"]
    has_cetra_mic = CETRA_MIC in pw["sources"]
    earthworks = pw["earthworks"]
    hub_connected = bool(earthworks) or pw["hdmi_available"]

    target_sink = None
    target_source = None
    reason = ""

    if buds == 1 and has_cetra_sink:
        target_sink = CETRA_SINK
        target_source = CETRA_MIC if has_cetra_mic else (earthworks or LAPTOP_MIC)
        reason = "1 earbud active -> Cetra audio + Cetra mic"
    elif buds >= 2 and has_cetra_sink:
        target_sink = CETRA_SINK
        target_source = earthworks if earthworks else (CETRA_MIC if has_cetra_mic else LAPTOP_MIC)
        reason = f"2 earbuds active -> Cetra audio + {'Earthworks' if earthworks else 'Cetra mic'}"
    elif hub_connected:
        if pw["hdmi_available"] and pw["active_profile"] != HUB_PROFILE:
            run_pactl("set-card-profile", INTERNAL_CARD, HUB_PROFILE)
            time.sleep(0.25)
            pw = inspect_pipewire()
        target_sink = HUB_SINK if HUB_SINK in pw["sinks"] else (LAPTOP_SINK if LAPTOP_SINK in pw["sinks"] else None)
        target_source = earthworks if earthworks else (LAPTOP_MIC if LAPTOP_MIC in pw["sources"] else None)
        reason = f"0 earbuds + Hub docked -> {'Monitor Speaker' if target_sink == HUB_SINK else target_sink} + {'Earthworks' if earthworks else 'Laptop mic'}"
    else:
        if pw["active_profile"] != LAPTOP_PROFILE:
            run_pactl("set-card-profile", INTERNAL_CARD, LAPTOP_PROFILE)
            time.sleep(0.25)
            pw = inspect_pipewire()
        target_sink = LAPTOP_SINK if LAPTOP_SINK in pw["sinks"] else None
        target_source = LAPTOP_MIC if LAPTOP_MIC in pw["sources"] else None
        reason = "0 earbuds + Undocked -> Laptop speakers + Laptop mic"

    if target_sink and target_sink in pw["sinks"]:
        run_pactl("set-default-sink", target_sink)
        move_active_sink_inputs(target_sink)
    if target_source and target_source in pw["sources"]:
        run_pactl("set-default-source", target_source)
        move_active_mic_outputs(target_source, pw["source_id_map"])

    print(f"[ROUTER] {reason} | sink={target_sink} source={target_source}", flush=True)


def main():
    stop_flag = False
    dirty = threading.Event()
    dirty.set()

    def _sig(*_):
        nonlocal stop_flag
        stop_flag = True
        dirty.set()

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    def _subscribe_loop():
        while not stop_flag:
            proc = None
            try:
                proc = subprocess.Popen(
                    ["pactl", "subscribe"],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                )
                for line in proc.stdout:
                    if stop_flag:
                        break
                    # React only to hardware/device changes (never loop on our own sink-input moves)
                    if any(k in line for k in (" on card ", " on sink ", " on source ")):
                        if "Event 'new'" in line or "Event 'remove'" in line or "Event 'change' on card " in line:
                            dirty.set()
            except Exception:
                pass
            finally:
                if proc:
                    try:
                        proc.terminate()
                    except Exception:
                        pass
            if not stop_flag:
                time.sleep(1.0)

    threading.Thread(target=_subscribe_loop, daemon=True).start()

    last_mtime = -1.0
    last_key = None
    sp = state_path()

    print("[ROUTER] Automatic Fedora PipeWire audio router started.", flush=True)
    while not stop_flag:
        try:
            mt = os.path.getmtime(sp) if os.path.exists(sp) else 0.0
        except OSError:
            mt = 0.0
        if mt != last_mtime:
            last_mtime = mt
            dirty.set()

        if dirty.is_set():
            dirty.clear()
            time.sleep(0.30)  # Brief debounce for PipeWire hotplug settling
            if stop_flag:
                break
            buds = read_earbud_count()
            pw = inspect_pipewire()
            hub_connected = bool(pw["earthworks"]) or pw["hdmi_available"]
            key = (buds, hub_connected, pw["earthworks"], CETRA_SINK in pw["sinks"], CETRA_MIC in pw["sources"])
            if key != last_key:
                last_key = key
                apply_routing(buds, pw)
        else:
            dirty.wait(timeout=0.35)


if __name__ == "__main__":
    main()
