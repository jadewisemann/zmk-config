# Build modes

Each firmware is `shield/board defaults` + the mode files below (applied in the
order listed in `scripts/matrix.py`) + the device's own files in
`config/devices/<device>/`. Later files win.

| file | used by |
|---|---|
| `half.conf` | every battery-powered half, all modes |
| `ble.conf` | everything that talks Bluetooth (BLE halves, BLE dongle) |
| `ble_central.conf` | whatever is the BLE split central (left half in `ble`, right half in `bleright`, dongle in `bledongle`) |
| `central.conf` | right half when it is the central (`bleright`) |
| `peripheral.conf` | left half when something else is the central (`bleright`, `bledongle`, `esb`) |
| `ble_dongle.conf` | BLE dongle |
| `debounce.conf` | both halves in `bledongle-debounce`: 1 ms press debounce |
| `esb.conf` | every ESB build (halves and dongle) - radio settings must match |
| `esb_half.conf` | both ESB halves: no idle before deep sleep, and the 32 MHz crystal kept running (`extra-modules/hfxo-always-on`) |
| `esb_left.conf` / `esb_right.conf` | ESB peripheral IDs |
| `esb_dongle.conf` | ESB dongle |

## esb2

`esb2` is the redesigned ESB link in `extra-modules/kb-esb`, built like every
other mode for the keyboards that list it in `devices.yaml`. It is not
compatible with `esb`: flash the halves and the dongle of the same mode.

| file | used by |
|---|---|
| `esb2.conf` | every esb2 build (halves and dongle) |
| `esb2_left.conf` / `esb2_right.conf` | esb2 peripheral IDs |
| `esb2_dongle.conf` | esb2 dongle |

The esb2 dongle puts the two halves' keys back in the order they were pressed
before ZMK sees them (layer keys, hold-taps, sticky keys and combos depend on
it), which costs up to `CONFIG_KB_ESB_REORDER_WINDOW_US` (3 ms) per key; see
`extra-modules/kb-esb/README.md`.
