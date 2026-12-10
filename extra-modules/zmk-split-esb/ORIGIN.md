# Origin

Unmodified copies, so every later change in this directory is a reviewable diff.

| path | source | revision |
|---|---|---|
| everything except `esb/` | https://github.com/kumbung01/zmk-feature-split-esb | `f7b1bd15bfc5e96f3301f328efb2a0df16918b98` (main, 2026-07-21) |
| `esb/subsys/esb/`, `esb/include/esb.h` | https://github.com/kumbung01/sdk-nrf branch `v3.1-branch-tdma-fhss` | `07b7e70` (2026-07-21) |

These are the two revisions the `esb` mode built before this copy existed:
`config-esb/west.yml` pinned the jadewisemann fork of the module (upstream
`f7b1bd1` plus two commits) and followed the `v3.1-branch-tdma-fhss` branch of
sdk-nrf, whose head has been `07b7e70` since 2026-07-21.

The TDMA/FHSS link itself (slot timing, sync, retransmission, the TX ring) lives
in `esb/subsys/esb/esb.c`, not in the ZMK module.

`tests/esb-harness/` compiles these files unchanged on a PC against a simulated
nRF52840 radio, RTC, TIMER and PPI.
