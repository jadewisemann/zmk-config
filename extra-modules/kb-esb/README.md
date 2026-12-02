# kb-esb: dongle split link over the nRF radio (mode `esb2`)

A from-scratch replacement for the stack the `esb` mode used until
December 2026 (`jadewisemann/zmk-feature-split-esb` on top of the
`kumbung01/sdk-nrf` TDMA/FHSS fork of Nordic's ESB library; `esb` now builds
on `badjeff/zmk-feature-split-esb`). It drives the nRF52 RADIO
registers itself, so it builds on the plain ZMK manifest (`config/west.yml`)
with nothing from the nRF Connect SDK.

Status: **builds and passes the host testbed; not yet tried on hardware.**
It is built with the other modes (`esb2` in `devices.yaml`), and every push
runs the testbed below. It is not compatible with `esb`.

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

**Order across the halves.** The two halves transmit independently, so a
press that needed a retry can reach the dongle after a later press on the
other half, and the keymap depends on that order: a layer key (`&lt`,
`&lang_num`) seen after the key it should shift, a sticky key after the
letter, a home-row mod after the other-hand key that triggers it. Each
packet therefore says how long ago its key state came about (measured on
the half's own clock, 32 us steps, so no clock sync is needed), and the
dongle keeps transitions in a small queue sorted by when they happened. A
transition goes to ZMK once every other half is known to have nothing older
in flight (a packet from it with nothing queued behind covers everything up
to when it was built), or at the latest `CONFIG_KB_ESB_REORDER_WINDOW_US`
(3 ms) after it happened. While a half that should be active misses its
keep-alive, the other half's keys wait for it beyond the window, until it is
heard or times out. Key events reach ZMK stamped with when the key changed
on the half (`CONFIG_KB_ESB_PRESS_TIMESTAMPS`), not when the radio
delivered them, so tapping terms, combo timeouts and `require-prior-idle-ms`
see the real timing.

**Failure handling.**

| what happens | what the link does |
|---|---|
| packet or ack lost | retry after a random 150-650 us gap (first retry staggered by half id, so two halves that collided rarely collide again); the dongle holds the other half's later keys for up to 3 ms so the order survives |
| several misses | keep to the home channel, peeking one channel ahead every 4th try; after 12, sweep all channels |
| a whole burst unanswered | back off 20 ms, doubling to 1 s (5 s while idle); a key press starts a new burst at once |
| a half goes silent | the other half's keys wait while it may still deliver older ones; it is dropped after 500 ms (3.5 s if it said it was idle), every key it held is released, and the other half's keys flow again |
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
  typing. Each half has its own clock (offset, 50 ppm drift, 32768 Hz
  ticks). Each scenario checks that every transition arrives once and in
  order, that no key stays stuck, that events and commands arrive once, and
  bounds latency, reconnect time and radio duty.
- `sim` keymap scenarios (`keymap`, `keymap-lossy`, `keymap-hostile`,
  `keymap-jam`) type what `config/keymap` does across the halves: `&lt NAV`
  held on the left thumb with arrows on the right, `&lang_num NUM` held on
  the right thumb with digits on the left, sticky shift/GUI then a letter on
  the other side (sometimes before the sticky key is up), fast alternating
  rolls, the `outer_thumb` combo, and a home-row mod held on NAV with a
  right-hand key inside it. They report how many left/right pairs came out
  swapped (pairs under 1 ms apart are simultaneous: the halves debounce in
  1 ms steps), the largest gap that was swapped, how many episodes had a
  swap, and how far the timestamps ZMK gets are from the real key times.
  `--window US` overrides the reorder window to compare.

```sh
cmake -S extra-modules/kb-esb/tests/host -B build/kb-esb-tests
cmake --build build/kb-esb-tests
ctest --test-dir build/kb-esb-tests --output-on-failure
build/kb-esb-tests/sim --seeds 64 --summary
```

The collision model is pessimistic (two packets starting within 250 us
always destroy each other) and the exchange time is an upper bound (400 us),
so the latencies it reports should be worse than on hardware. Results at 64
seeds per scenario: every key is handed to ZMK 3.0 ms after it happened
(p99 3.1 ms with 10% loss each way, 6.6 ms with 30%); ZMK's timestamps are
within 50 us of the real key time at p99; back within 350 ms of the
dongle's channel being jammed.

Left/right order in the keymap scenarios, 64 seeds each (`--window 0` is
arrival order, as before the reorder queue):

| | episodes | swapped, arrival order | swapped, 3 ms window |
|---|---|---|---|
| clean | 8494 | 2 (rolls) | 0 |
| 10% loss each way | 8494 | 30, pairs up to 3.9 ms apart | 12 |
| 30% loss each way | 8494 | 120, up to 14.8 ms apart | 60 |
| channel jammed 1 s | 4033 | 19, up to 273 ms apart | 17 |

The layer, NUM and home-row-mod episodes never came out swapped except
across the 1 s jam; what remains under loss is mostly rolls with keys a
few milliseconds apart. ZMK used to stamp each key with its arrival, 0.4 to
15 ms late; its timestamps are now within 50 us of the real key time at p99.

## Known limits

- Order across the halves is kept only within the reorder window: a
  transition that takes longer than 3 ms plus its gap to the other half's
  key to get through (several lost packets in a row) can still come out
  swapped. It is then raised as soon as it arrives, with its timestamp
  pulled up to the last one ZMK got (`late` in the testbed). A half that is
  out of reach for longer than the link timeout (0.5 s) is dropped, and what
  it typed meanwhile arrives after the other half's keys. A larger
  `CONFIG_KB_ESB_REORDER_WINDOW_US` buys more order for more latency.
- Presses on the two halves less than about 1 ms apart have no meaningful
  order: each half debounces in 1 ms scan steps.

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
