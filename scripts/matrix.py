#!/usr/bin/env python3
"""Expand devices.yaml (passed as JSON on stdin) into the CI build matrix.

    yq -o=json devices.yaml | python3 scripts/matrix.py          # matrix JSON
    yq -o=json devices.yaml | python3 scripts/matrix.py --check  # validate only

Every firmware = shield/board defaults + mode files (config/modes) + the
device's own files (config/devices/<id>). Paths in the output are relative to
the repo root; the workflow makes them absolute.
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = {"ble": "config", "bleright": "config", "bledongle": "config", "bledongle-debounce": "config", "usb": "config",
            "esb": "config-esb", "esb-tdma": "config-esb-tdma",
            "esb-tdma-fix": "config-esb-tdma-fix", "esb-tdma-sync": "config-esb-tdma-fix",
            "esb-tdma-sync-noquiet": "config-esb-tdma-fix", "esb-tdma-sync-1k": "config-esb-tdma-fix",
            "esb-tdma-sync-synth": "config-esb-tdma-fix"}
NO_BLE = {"esb", "esb-tdma", "esb-tdma-fix", "esb-tdma-sync", "esb-tdma-sync-noquiet", "esb-tdma-sync-1k", "esb-tdma-sync-synth", "usb"}  # builds without the &bt behavior
# Local Zephyr modules (extra-modules/<name>) each mode builds with. Their
# Kconfig options stay off unless a .conf enables them.
MODULES = {"esb": ["zmk-feature-split-esb"], "esb-tdma": ["hfxo-always-on"],
           "esb-tdma-fix": ["hfxo-always-on", "zmk-split-esb"],
           **{m: ["hfxo-always-on", "zmk-split-esb-sync"]
              for m in ("esb-tdma-sync", "esb-tdma-sync-noquiet", "esb-tdma-sync-1k", "esb-tdma-sync-synth")}}


def mode(*names):
    return [f"config/modes/{n}.conf" for n in names]


def optional(*paths):
    return [p for p in paths if (ROOT / p).exists()]


def targets(dev_id, dev, dongle_board):
    d = f"config/devices/{dev_id}"
    board, shield = dev["board"], dev["shield"]
    half = optional(f"{d}/half.conf")
    dongle = optional(f"{d}/dongle.conf")
    for m in dev["modes"]:
        if m == "ble":
            yield m, "left", board, f"{shield}_left", mode("half", "ble", "ble_central") + half, []
            yield m, "right", board, f"{shield}_right", mode("half", "ble") + half, []
        elif m == "bleright":
            yield m, "left", board, f"{shield}_left", mode("half", "ble", "peripheral") + half, []
            yield (m, "right", board, f"{shield}_right",
                   mode("half", "ble", "central", "ble_central") + half, [])
        elif m in ("bledongle", "bledongle-debounce"):
            fast = mode("debounce") if m == "bledongle-debounce" else []
            yield m, "left", board, f"{shield}_left", mode("half", "ble", "peripheral") + half + fast, []
            yield m, "right", board, f"{shield}_right", mode("half", "ble") + half + fast, []
            yield (m, "dongle", dongle_board, "kb_dongle",
                   mode("ble", "ble_central", "ble_dongle") + dongle, [f"{d}/dongle.overlay"])
        elif m == "esb":
            esb = [f"{d}/esb.overlay"]
            yield m, "left", board, f"{shield}_left", mode("half", "esb", "esb_left", "peripheral") + half, esb
            yield m, "right", board, f"{shield}_right", mode("half", "esb", "esb_right") + half, esb
            yield (m, "dongle", dongle_board, "kb_dongle",
                   mode("esb", "esb_dongle") + dongle, [f"{d}/dongle.overlay"] + esb)
        elif m in ("esb-tdma", "esb-tdma-fix"):
            esb = [f"{d}/esb.overlay"]
            tdma = ["esb_tdma", "esb_tdma_half"]
            yield m, "left", board, f"{shield}_left", mode("half", *tdma, "esb_tdma_left", "peripheral") + half, esb
            yield m, "right", board, f"{shield}_right", mode("half", *tdma, "esb_tdma_right") + half, esb
            yield (m, "dongle", dongle_board, "kb_dongle",
                   mode("esb_tdma", "esb_tdma_dongle") + dongle, [f"{d}/dongle.overlay"] + esb)
        elif m in ("esb-tdma-sync", "esb-tdma-sync-noquiet", "esb-tdma-sync-1k", "esb-tdma-sync-synth"):
            esb = [f"{d}/esb.overlay"]
            # Variants add one conf after esb_sync.conf.
            variant = {"esb-tdma-sync-noquiet": ["esb_sync_noquiet"], "esb-tdma-sync-1k": ["esb_sync_1k"],
                       "esb-tdma-sync-synth": ["esb_sync_synth"]}.get(m, [])
            sync = ["esb_sync", *variant, "esb_tdma_half"]
            yield m, "left", board, f"{shield}_left", mode("half", *sync, "esb_tdma_left", "peripheral") + half, esb
            yield m, "right", board, f"{shield}_right", mode("half", *sync, "esb_tdma_right") + half, esb
            yield (m, "dongle", dongle_board, "kb_dongle",
                   mode("esb_sync", *variant, "esb_sync_dongle") + dongle, [f"{d}/dongle.overlay"] + esb)
            # The same dongle with per-half link statistics on a USB serial port.
            yield (m, "dongle-log", dongle_board, "kb_dongle",
                   mode("esb_sync", *variant, "esb_sync_dongle", "esb_sync_log") + dongle, [f"{d}/dongle.overlay"] + esb,
                   "zmk-usb-logging")
        elif m == "usb":
            yield m, None, board, shield, optional(f"{d}/usb.conf"), []
        else:
            raise SystemExit(f"{dev_id}: unknown mode {m!r}")


def main():
    cfg = json.load(sys.stdin)
    include, missing = [], []
    for dev_id, dev in cfg["keyboards"].items():
        keymap = f"config/devices/{dev_id}/{dev_id}.keymap"
        for m, part, board, shield, confs, overlays, *snippet in targets(dev_id, dev, cfg["dongle_board"]):
            missing += [p for p in [keymap, *confs, *overlays] if not (ROOT / p).exists()]
            include.append({
                "name": "-".join(x for x in (dev_id, m, part) if x),
                "device": dev_id,
                "mode": m,
                "board": board,
                "shield": shield,
                "manifest": MANIFEST[m],
                "keymap": keymap,
                "confs": ";".join(confs),
                "overlays": ";".join(overlays),
                "cppflags": "-DKB_NO_BLE" if m in NO_BLE else "",
                "modules": ";".join(f"extra-modules/{x}" for x in MODULES.get(m, [])),
                "snippet": snippet[0] if snippet else "",
            })
    for board in cfg.get("settings_reset", []):
        include.append({
            "name": f"reset-{board.split('/')[0]}", "device": "reset",
            "mode": "reset", "board": board, "shield": "settings_reset", "manifest": "config",
            "keymap": "", "confs": "", "overlays": "", "cppflags": "", "modules": "", "snippet": "",
        })
    names = [t["name"] for t in include]
    dupes = {n for n in names if names.count(n) > 1}
    if missing or dupes:
        for p in sorted(set(missing)):
            print(f"missing file: {p}", file=sys.stderr)
        for n in sorted(dupes):
            print(f"duplicate artifact name: {n}", file=sys.stderr)
        raise SystemExit(1)
    jobs = group(include)
    if "--check" in sys.argv:
        print(f"{len(include)} firmware targets OK, {len(jobs)} CI jobs", file=sys.stderr)
        for t in include:
            print(f"  {t['name']:28} {t['manifest']:10} {t['board']:16} {t['shield']}", file=sys.stderr)
        return
    print(json.dumps({"include": jobs}))


# GitHub runs at most 20 jobs at once on a personal account; the cache job
# takes 4 (one per manifest). Each job also pays ~45s of container start + cache restore, so pack
# targets of the same manifest together until everything fits in one wave.
MAX_JOBS = 16


def group(targets):
    by_manifest = {}
    for t in targets:
        by_manifest.setdefault(t["manifest"], []).append(t)
    per_job = 1
    while sum(-(-len(ts) // per_job) for ts in by_manifest.values()) > MAX_JOBS:
        per_job += 1
    jobs = []
    for manifest, ts in by_manifest.items():
        for i in range(0, len(ts), per_job):
            chunk = ts[i:i + per_job]
            jobs.append({
                "name": " + ".join(t["name"] for t in chunk),
                "id": chunk[0]["name"],
                "manifest": manifest,
                "targets": json.dumps(chunk),
            })
    return jobs


if __name__ == "__main__":
    main()
