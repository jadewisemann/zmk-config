# kb-esb: dongle split link over the nRF radio (mode `esb2`)

A from-scratch replacement for the `esb` mode's stack
(`jadewisemann/zmk-feature-split-esb` on top of the `kumbung01/sdk-nrf`
TDMA/FHSS fork of Nordic's ESB library). It drives the nRF52 RADIO
registers itself, so it builds on the plain ZMK manifest (`config/west.yml`)
with nothing from the nRF Connect SDK.

Status: **builds and passes the host testbed; not yet tried on hardware.**
It is built only by the nightly workflow and is not compatible with `esb`.

## Design

**Topology.** The dongle (split central, USB) listens all the time; it has
power to spare. Each half is a transmitter that only switches its radio on
to send: when a key changes, when it has an event, and for a keep-alive
(100 ms while active, 1 s while ZMK is idle). The dongle's acknowledgement
carries commands back. There is no slot schedule to keep in sync, so there
is no desync state, no drift estimate and no need to keep the 32 MHz
crystal running between packets.

**State, not events.** Every packet from a half carries its whole key
bitmap, so a duplicate is harmless and any packet that gets through repairs
the dongle's view. Each key change still gets its own snapshot in a queue
(16 deep), sent in order, so a quick tap is never merged away while the link
works. Events (battery, encoder, pointing) and commands (behaviors, HID
indicators, physical layout) carry sequence numbers scoped to a per-boot
session byte, so retransmissions are dropped and a reboot of either side
starts the numbering over instead of being mistaken for a duplicate.

**Failure handling.**

| what happens | what the link does |
|---|---|
| packet or ack lost | retry after a random 150-650 us gap (first retry staggered by half id, so two halves that collided rarely collide again) |
| several misses | keep to the home channel, peeking one channel ahead every 4th try; after 12, sweep all channels |
| a whole burst unanswered | back off 20 ms, doubling to 1 s (5 s while idle); a key press starts a new burst at once |
| a half goes silent | the dongle releases every key it held for that half after 500 ms (3.5 s if the half said it was idle) |
| a half or the dongle reboots | new session: event and command numbering restart, the next bitmap re-presses whatever is still held |
| the dongle's channel is jammed | an active half silent for 250 ms makes the dongle move on; the halves find it within one burst |
| one half is off for good | the dongle walks the channel list every second (the missing half may not hear this channel), announcing each move in its acks first so the half that is up follows without a miss |
| HID indicators / physical layout while a half is away | remembered and re-sent when it reconnects |

**On air.** Nordic proprietary 2 Mbit mode, 16-bit preamble, 5-byte address
(per half: the base address and prefix byte from `esb.overlay`), 8-bit
length, whitening seeded by channel, CRC-16 over address and payload, 40 us
fast ramp-up. The TX-to-RX turnaround on the half and the ack on the dongle
are hardware shortcuts and an interrupt respectively, so thread scheduling
is never on the time-critical path. Channels default to 24, 49, 77, 10, 63
(MHz above 2400) and can be set per keyboard with a `channels` property.

## Files

| file | |
|---|---|
| `include/kb_esb/proto.h`, `src/proto.c` | wire format |
| `include/kb_esb/core.h`, `src/periph_core.c`, `src/central_core.c` | protocol state machines; portable C, no RTOS |
| `src/radio.h`, `src/radio_nrf.c` | nRF52 RADIO driver |
| `src/peripheral.c`, `src/central.c` | ZMK split transport glue |
| `tests/host/` | testbed |
| `Kconfig` | `CONFIG_KB_ESB_*` |

## Testbed

`tests/host` compiles the same protocol sources for the host with
AddressSanitizer and UBSan:

- `test_proto`: wire format round trips, rejects, 200k-input fuzz
- `test_link`: the two state machines wired to each other: ordering,
  dedupe, retries and channel choice, backoff, timeouts, reboots, commands,
  announced hops
- `sim`: both halves and the dongle over a simulated channel (loss each
  way, collisions between the halves, jamming, power loss) with scripted
  typing. Each scenario checks that every transition arrives once and in
  order, that no key stays stuck, that events and commands arrive once, and
  bounds latency, reconnect time and radio duty.

```sh
cmake -S extra-modules/kb-esb/tests/host -B build/kb-esb-tests
cmake --build build/kb-esb-tests
ctest --test-dir build/kb-esb-tests --output-on-failure
build/kb-esb-tests/sim --seeds 64 --summary
```

The collision model is pessimistic (two packets starting within 250 us
always destroy each other) and the exchange time is an upper bound (400 us),
so the latencies it reports should be worse than on hardware. Typical
results at 64 seeds per scenario: p50 0.4 ms and p99 1.5 ms at 100 wpm on a
clean channel; p99 3 ms with 10% loss each way; back within 350 ms of the
dongle's channel being jammed.

## Known limits

- Untested on hardware. The first things to check are the radio timing
  constants in `src/radio_nrf.c` and that both halves pair (`LOG_INF`
  "dongle connected" with logging on).
- ZMK sizes some split-central arrays by the BLE / wired peripheral count,
  which is 0 here. So global-locality behaviors are not forwarded to the
  halves, `CONFIG_ZMK_SPLIT_PERIPHERAL_HID_INDICATORS` is refused at build
  time, and the dongle raises half battery levels itself (as events, no BAS
  proxy). The old module had the same limits, and its battery path wrote
  past the end of ZMK's zero-length battery array.
- nRF52 only (`SOC_SERIES_NRF52X`); the nRF5340 network-core split is not
  ported.
