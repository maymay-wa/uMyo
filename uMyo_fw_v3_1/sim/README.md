# uMyo BLE simulator

A host program that runs the real firmware BLE path against a model of the nRF52832 and a
spec-based BLE central (an iPhone, an Android phone or a BLE 4.0 central), and checks every
packet and every EMG sample. It exists because there is no device on the desk: it is how the
iOS work was tested, and it should be run before every flash.

**It does not replace hardware testing.** Everything below is checked against a model; see
[Limitations](#limitations).

## Quick start

```bash
cd uMyo_fw_v3_1/sim
make                                   # clang (Xcode CLT) + git; ASan + UBSan builds
./build/umyo_sim_strict -list          # scenarios
./build/umyo_sim_strict -s all -n 5    # every scenario, seeds 1..5
./build/umyo_sim_strict -s ios-s2p -n 1 -v 1     # one run with the report
python3 tools/ab_metrics.py 10         # A/B table, all variants
```

Options: `-s scenario|all`, `-n seeds`, `-seed first`, `-t ms` (override duration),
`-v 0..3` (1 report + events, 2 + every ATT operation, 3 + every packet with the reason a
packet wasn't heard, firmware `uprintf` output included), `-pcap file`, `-maxprint n`
(violation lines per code). Each run is forked, so a crash fails only that run. Exit status
is non-zero if any run failed.

A full pass at the depth used during development: 24 scenarios × 104 seeds (2496 runs), about
12 s with 8 parallel jobs (`-seed 1 -n 13`, `-seed 14 -n 13`, ...).

## What runs

| Piece | Source |
|---|---|
| Firmware BLE path | the real `main.c` (`fw_glue.c` includes it): `load_persistent_state()`, `switch_to_ble()`, and per main-loop pass `housekeeping_service()` → `push_adc_data()` → `ble_mode_service()` |
| BLE stack | the real `urf_lib/urf_ble_peripheral.c` and `urf_ble_att_process.c`, with `ble_flags.mk` |
| Flash storage | the real `persistent_storage.c` (`sim_storage.c`), on a modelled 512 KB flash |
| nRF52832 | `sim_hw.c`: RADIO, TIMER3, NVMC, SAADC chunks, CPU stalls; registers in RAM (`mock/nrf.h`) |
| Phone | `central.c`: an independent link layer, L2CAP and GATT client written from the Core spec |

### Hardware model (`sim_hw.c`)

- **RADIO**: 140 µs ramp-up, T_IFS 150 µs, PACKETPTR latched at START, SHORTS
  (END→DISABLE, DISABLED→TXEN/RXEN), RXIDLE deafness, whitening, MAXLEN. If the reply buffer
  isn't in place when TX starts, the radio sends what PACKETPTR points to (an echo).
- **TIMER3** (urf_timer.c re-implemented): COMPARE[0] with CLEAR/STOP shorts on time; the
  interrupt handler only when the CPU runs. Compares while the handler is held off merge
  (one interrupt, hops lost), as on the chip.
- **CPU stalls**: the nRF52832 halts the CPU during flash writes and erases. While halted,
  radio and timer interrupts wait (the events stay set) and the main loop doesn't run. Timing
  is the PS maximum: 338 µs per word, 89.7 ms per page erase.
- **NVMC / flash**: word programs only with CONFIG=WEN, erases only with CONFIG=EEN, bits can
  only go 1→0, writes only to the calibration (0x2B000) and name (0x40000) pages.
- **SAADC**: one 8-sample chunk every 7.17 ms into a single buffer; a chunk the main loop
  hasn't fetched is overwritten, as in `adc_read.c`.
- **Main loop**: one pass every 20–120 µs; interrupts run synchronously at event times.

### Central model (`central.c`)

Connection setup, SN/NESN, MD, retransmissions, Data Length Update, LL control procedures
(pipelined like iOS or one at a time like Android), channel map and connection updates with
instants, L2CAP signaling (accept/reject/Command Reject of the parameter request; Apple's
accessory rules optional), MTU exchange, full or by-UUID discovery, CCCDs, FBD03 profile
selection, status reads, renames, an ATT conformance suite and a fuzzer. Radio: per-direction
loss, CRC errors and fading bursts; clock error in ppm; anchor jitter.

It checks, among others: every PDU format and length; SN/NESN and retransmission content;
channel selection; T_IFS and anchor timing; procedure timeouts; ATT responses (opcode,
error codes, lengths vs MTU); notifications only when subscribed; every EMG sample's value,
order and latency; S2P sequence; firmware queue drops; renames read back, advertised and
in flash; LL_TERMINATE_IND handling; reconnection.

## Variants

| Binary | Firmware | Purpose |
|---|---|---|
| `umyo_sim_strict` | working tree, `ble_flags.mk` | what gets flashed; must pass everything |
| `umyo_sim_legacy` | working tree, urf_lib defaults (original link layer) | A/B for the link-layer changes |
| `umyo_sim_v311` | superproject `HEAD` main.c + urf_lib `6cb5e9c` (git archive, `tools/make_v311_main.py`) | v3.1.1 baseline |
| `umyo_sim_ungated` | strict, built with `-DUMYO_FLASH_UNGATED` | A/B for the flash-write gating |

All variants use the working tree's `persistent_storage.c` (same record format; v3.1.1 calls only the functions it already had).

## Scenarios

`./build/umyo_sim_strict -list` prints them with one-line descriptions. Groups:

- **iOS**: `ios-s2p`, `ios-s2p-uuid` (+ conformance suite), `ios-s2-only`, `ios-param-reject`,
  `ios-cmd-reject`, `ios-harsh`
- **Android / other centrals**: `android-samsung`, `android14`, `legacy-central`
- **Link layer**: `ll-stress`, `reconnect`, `walk-away`, `drift±60/120-*`, `late-chmap`,
  `late-update-instant`, `late-update-lost`, `fuzz`
- **Names and flash**: `long-name`, `rename-storm`, `rename-storm-and`, `boot-compact`

Every working-tree run longer than 20 s also writes the gyro zero offsets to flash while
streaming (the 20 s zero test passes in the model) and checks they arrive.

Add a scenario in `build_scenarios()` (`sim_main.c`); `central_cfg_t` (`central.h`) documents
every knob.

## Reading results

`-v 1` ends each run with a report: link (events, losses, NACKs), setup (MTU, DLE, parameter
requests), stream (profile, frames, samples, missing), latency, flash (writes, erases, CPU
halted, interrupts held off, ADC chunks overwritten), renames, GATT. A failing run lists its
violation codes, e.g. `CPU_STALL_BLOCKED_IRQ x1`; `-v 1` prints the first few of each with
the simulated time.

`-pcap file` (with `-n 1`) writes LINKTYPE 256 (BLE LL with PHDR), readable by Wireshark,
including advertising, scan requests and CONNECT_IND.

## Limitations

- Firmware code takes no time: interrupt handlers and the main loop run in zero simulated
  time. Real handler latency is not modelled; on hardware it is measured instead (FBD03
  status byte 15: worst RX END → reply-ready time, from DWT cycles).
- The phones are models written from the spec, not iOS or Android stacks. Real phones have
  quirks the model doesn't (e.g. Samsung's same-event behaviour is modelled only as far as the
  spec allows).
- 1M PHY only; no encryption; one peripheral; one central.
- RF is per-packet loss/CRC/burst, not interference or multipath.
- Flash timing uses PS maximums (typical values aren't specified).
- Only the BLE parts of the main loop run: no buttons, magnetometer calibration, LEDs or
  nRF24 modes. For the v3.1.1 variant only `ble_mode_service()` runs.
- An erase while advertising overwrites ~12 ADC chunks; the sample index (a count of fetched
  chunks) doesn't show the gap. This is real firmware behaviour, but only when a page needs an
  erase, which boot compaction makes rare.
