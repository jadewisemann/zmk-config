# zmk-config

ZMK firmware for KLOTZ, Urchin, TOTEM and TC36K: one layout for English and Korean.

## Keyboards and firmware

One shared 34-key keymap (`config/keymap/base.keymap`) builds for every keyboard
in `devices.yaml`:

| keyboard | controller | modes |
|---|---|---|
| KLOTZ | nice!nano | `ble`, `bleright`, `bledongle`, `esb`, `esb-tdma`, `esb-tdma-fix`, `esb-tdma-sync`, `esb-tdma-sync-noquiet`, `esb-tdma-sync-1k`, `esb-tdma-sync-synth` |
| Urchin | nice!nano | `ble`, `bledongle`, `esb` |
| TOTEM | XIAO BLE | `ble`, `bledongle`, `esb` |
| TC36K | Raspberry Pi Pico | `usb` (wired) |

- `ble`: the left half is the central and pairs with the host over Bluetooth.
- `bleright`: like `ble` with the roles swapped: the right half is the central and pairs with the host.
- `bledongle`: both halves connect to a nice!nano dongle over Bluetooth; the dongle plugs in over USB.
- `bledongle-debounce`: `bledongle` with the halves registering a press after 1 ms of contact instead of ZMK's default 5 ms (release stays at 5 ms).
- `esb`: both halves connect to a nice!nano dongle over ESB (lower latency, [badjeff/zmk-feature-split-esb](https://github.com/badjeff/zmk-feature-split-esb)); the dongle plugs in over USB.
- `esb-tdma` (KLOTZ only, trial): the same topology on the TDMA ESB stack `esb` used before (kumbung01's module and nRF SDK fork), polling at 2 kHz. It does not talk to `esb`; flash all three parts of the same mode.
- `esb-tdma-fix` (KLOTZ only, trial): `esb-tdma` built from a copy of that stack in `extra-modules/zmk-split-esb`, with two fixes for halves that lose sync or drop a report. Same radio settings as `esb-tdma`, but flash all three parts of the same mode.
- `esb-tdma-sync` (KLOTZ only, trial): the TDMA stack from an earlier branch that fixed why the halves lose sync (`extra-modules/zmk-split-esb-sync`), at 2 kHz. Not tried on hardware; its dongle refuses halves from another build, so flash all three parts from the same release. `esb-tdma-sync-noquiet` leaves out the rule this repository added for quiet halves at 2 kHz, `esb-tdma-sync-1k` runs at 1 kHz as that branch did, `esb-tdma-sync-synth` is `noquiet` with the 32 kHz clock made from the 32 MHz crystal (the right half's 32 kHz crystal runs about -58 ppm). Each has a `dongle-log` build: the same dongle printing per-half link statistics on a USB serial port.

Each release attaches every `.uf2` with the release in its name, e.g.
`klotz-esb-left-v1.2.0.uf2` (or `klotz-esb-left-20261114-2ad5930.uf2` on `latest`), and
its notes link them in one table per keyboard. Flash every part of a mode from the same
release, and flash the keyboard's settings reset on every part first when switching modes.

Positions 0-33 are the same on every keyboard; TOTEM's and TC36K's extra keys come after them and are unbound for now.

Every push to `main` builds all firmware in parallel and updates the single `latest`
release, so the newest build is always on the Releases page.

Pushing a tag such as
`v1.2.0` (`git tag v1.2.0 && git push origin v1.2.0`) publishes a permanent release under
that name. A push to any other branch updates the `nightly` pre-release with only the KLOTZ
ESB firmware (every `esb*` mode) and the settings reset; every `.uf2` is in the run's `firmware` artifact.

### Adding a keyboard

1. Shield: `config/boards/shields/<shield>/`, or a west module added to both
   `config/west.yml` and `config-esb/west.yml`.
2. `config/devices/<id>/<id>.keymap` including `../../keymap/base.keymap`
   (define `KB_EXTRA_KEYS` if it has more than 34 keys, and order its matrix
   transform so the shared 34 come first).
3. For dongle modes, `config/devices/<id>/dongle.overlay`; for `esb`, also
   `config/devices/<id>/esb.overlay` with addresses no other keyboard uses.
4. An entry in `devices.yaml`. `yq -o=json devices.yaml | python3 scripts/matrix.py --check`
   lists every firmware it will build.

Shared settings live in `config/modes/` (see its README); per-keyboard settings in
`config/devices/<id>/`.

## English and Korean

There is one base layout, arranged for Korean 2-set, and the same keys type English.
The language key (right outer thumb) only switches the host's input language; the
firmware layout never changes. Compared with QWERTY, the right hand differs:
`P` (ㅔ) sits on the home-row pinky, `/` takes the top-right corner, `B` (ㅠ) is on
both hands, and `N` `M` `,` `.` move one key right. `;` is on the Nav layer.

macOS is the default and the language key sends F18. Toggle Windows mode from Settings
(right home row, second key) to swap the modifiers and send LANG1 instead; the toggle
is not saved, so the keyboard returns to macOS after a restart.
