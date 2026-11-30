#!/usr/bin/env python3
"""Prepare a release: versioned file names in dist/ and notes.md with download links.

    yq -o=json devices.yaml | python3 scripts/release.py firmware/ <tag> <suffix> "<message>"
    yq -o=json devices.yaml | python3 scripts/release.py --nightly firmware/ nightly <suffix> "<message>"

firmware/klotz-esb-left.uf2 -> dist/klotz-esb-left-<suffix>.uf2
The suffix keeps downloads from different releases apart.
"""
import json
import os
import shutil
import sys
from pathlib import Path

nightly = "--nightly" in sys.argv
args = [a for a in sys.argv[1:] if a != "--nightly"]
fw_dir, tag, suffix, message = Path(args[0]), args[1], args[2], args[3].strip()
cfg = json.load(sys.stdin)
if nightly:
    # Only the nightly modes, for the keyboards that have the mode they replace
    # (see NIGHTLY in scripts/matrix.py).
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(Path(__file__).parent))
    from matrix import NIGHTLY
    for kb in cfg["keyboards"].values():
        kb["modes"] = [n for n, base in NIGHTLY.items() if base in kb["modes"]]
    cfg["keyboards"] = {k: kb for k, kb in cfg["keyboards"].items() if kb["modes"]}
repo = os.environ.get("GITHUB_REPOSITORY", "jadewisemann/zmk-config")
base = f"https://github.com/{repo}/releases/download/{tag}"

MODES = {"ble": "BLE", "bleright": "BLE (right central)", "bledongle": "BLE dongle", "esb": "ESB dongle",
         "esb2": "ESB2 dongle (redesigned, nightly)", "usb": "Wired"}
PARTS = ["left", "right", "dongle"]

dist = Path("dist")
dist.mkdir(exist_ok=True)
built = {}  # stem -> link
for f in sorted(fw_dir.glob("*.uf2")):
    name = f"{f.stem}-{suffix}.uf2"
    shutil.copy(f, dist / name)
    built[f.stem] = f"{base}/{name}"


def link(stem, label):
    return f"[{label}]({built[stem]})" if stem in built else ""


subject, _, body = message.partition("\n")
out = [f"**{subject}**", ""]
if body.strip():
    out += [body.strip(), ""]

for kb_id, kb in cfg["keyboards"].items():
    rows = []
    for m in kb["modes"]:
        if m == "usb":
            rows.append(f"| {MODES[m]} | {link(f'{kb_id}-usb', 'firmware')} | | |")
        else:
            rows.append(f"| {MODES[m]} | " + " | ".join(link(f"{kb_id}-{m}-{p}", p) for p in PARTS) + " |")
    out += [f"### {kb_id}", "", "| mode | left | right | dongle |", "|---|---|---|---|", *rows]
    resets = [link(f"reset-{kb['board'].split('/')[0]}", "reset")]
    if kb["board"] != cfg["dongle_board"] and {"bledongle", "esb", "esb2"} & set(kb["modes"]):
        resets.append(link(f"reset-{cfg['dongle_board'].split('/')[0]}", "reset (dongle)"))
    resets = [r for r in resets if r]
    if resets:
        out += ["", "Settings reset: " + " · ".join(resets)]
    out.append("")

out += ["Flash every part of a mode from the same release. Flash the reset on every part "
        "before switching a keyboard between modes."]
if nightly:
    out += ["", "ESB2 is not compatible with ESB: flash the halves and the dongle together. "
            "Settings resets are on the `latest` release."]
Path("notes.md").write_text("\n".join(out) + "\n")
