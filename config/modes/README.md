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
| `esb.conf` | every ESB build (halves and dongle), on `extra-modules/zmk-feature-split-esb` - radio settings must match |
| `esb_left.conf` / `esb_right.conf` | ESB peripheral IDs (1 and 2) |
| `esb_dongle.conf` | ESB dongle |
| `esb_tdma.conf` | every `esb-tdma` and `esb-tdma-fix` build (TDMA stack, 2 kHz) - radio settings must match |
| `esb_tdma_half.conf` | both `esb-tdma` halves: idle and crystal settings the TDMA stack needs |
| `esb_tdma_left.conf` / `esb_tdma_right.conf` | `esb-tdma` peripheral IDs (0 and 1) |
| `esb_tdma_dongle.conf` | `esb-tdma` dongle |
| `esb_sync.conf` | every `esb-tdma-sync` build (its own radio options, 2 kHz); its halves also use `esb_tdma_half`, `esb_tdma_left`, `esb_tdma_right` |
| `esb_sync_dongle.conf` | `esb-tdma-sync` dongle |
| `esb_sync_noquiet.conf` | `esb-tdma-sync-noquiet`: without the quiet-pipe rule |
| `esb_sync_synth.conf` | `esb-tdma-sync-synth`: no quiet-pipe rule, 32 kHz clock from the 32 MHz crystal |
| `esb_sync_1k.conf` | `esb-tdma-sync-1k`: 1 kHz |
| `esb_sync_log.conf` | `esb-tdma-sync` dongle-log: link statistics over USB serial |

