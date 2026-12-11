# uMyo firmware

nRF52-based firmware for the uMyo EMG sensor device.
Handles EMG acquisition, IMU (ACC/GYRO), MAG (QMC5883P/L), BLE GATT, nRF24 radio,
and the UF1 transport protocol for streaming sensor data to phone or base station.

## Active working directory

`uMyo_fw_v3_1/` — this is the current firmware. Work here.
Older versioned directories in the repo are historical, leave them alone.

## Build

```bash
git submodule update --init --recursive   # fetches urf_lib (already initialised in this checkout)
cd uMyo_fw_v3_1
make clean
make -j
```

Output: `uMyo_fw_v3_1/build/uMyo.hex` (SWD) / `uMyo.bin` (OTA).
urf_lib options come from `uMyo_fw_v3_1/ble_flags.mk` (included by the Makefile and by `sim/Makefile`).
**Before flashing, run the simulator** (`cd sim && make && ./build/umyo_sim_strict -s all -n 5`): see the Simulator section.
Toolchain: `arm-none-eabi-gcc` on PATH (`urf_lib/nrf_usdk52/gcc/Makefile.posix` leaves `GNU_INSTALL_ROOT` empty).
No Nordic nRF5 SDK needed — `urf_lib/nrf_usdk52/` is a bundled micro SDK.
`make clean` before `make` is a safe habit, especially after any urf_lib changes.
`make clean` can't be combined with other goals in one `make` call — run them separately.

**Toolchain must be GCC 13 or older.** GCC 14+ makes `-Wint-conversion` and
`-Wimplicit-function-declaration` hard errors; `spim_functions.c`, `adc_read.c` and `qmc7983.c` hit both,
so the build fails (confirmed with Arm GCC 15.3, 2026-11-30).

- Known good: Arm GCC 8-2018-q4-major (8.2.1) — builds with no errors.
- Ubuntu: `sudo apt install gcc-arm-none-eabi` (22.04 ships 10.3, 24.04 ships 13.2 — check the version on newer releases).
- macOS (Apple Silicon): ARM's `gcc-arm-none-eabi-8-2018-q4-major-mac.tar.bz2`, extracted and put on PATH
  (x86_64, runs under Rosetta). Set up and verified on the maintainer's Mac 2026-11-30. **Don't** use the
  `gcc-arm-embedded` cask (GCC 15, fails as above) or Homebrew's `arm-none-eabi-gcc` formula (no newlib → no `nano.specs`).

Local builds are not byte-identical to the release: at the same source tree, GCC 8.2.1 produces a
45,768 B image vs 46,900 B in `uMyo-v3.1.1-ble-ota.hex`, so the release was built with a different compiler
(exact version not recorded). For a known-good device, flash the release asset.

## Flashing

The firmware links at 0x4000 and needs the bootloader at 0x0000–0x3FFF. Neither `.hex` nor `.bin`
contains a bootloader — the app alone on a blank chip will not boot.

**SWD** (openocd 0.12, from `uMyo_fw_v3_1/`). `upload.sh` is the ST-Link version with `sudo`, which
macOS doesn't need.

```bash
openocd -f interface/stlink.cfg -f target/nrf52.cfg -c init -c "reset halt" \
  -c "flash write_image erase build/uMyo.hex" -c "verify_image build/uMyo.hex" -c reset -c exit
# CMSIS-DAP / Pico probe: replace the interface part with
#   -f interface/cmsis-dap.cfg -c "transport select swd"
```

`write_image erase` erases only the pages the image covers, so the bootloader, calibration (0x2B000) and
device name (0x40000) survive. `nrf52_recover` (needed if the chip is APPROTECT-locked) mass-erases
everything — bootloader, calibration and name included; reflash the bootloader from `umyo-bootloader` after.

**OTA:** send `build/uMyo.bin` from the Android app; needs the OTA-capable bootloader on the device.
The `v3.1.1-ble-ota` release has a `.hex` only, no `.bin`.

`rfupload.sh` / `py_rfupload.sh` call a node uploader at a hard-coded path on the original author's machine
(`~/robotics/uECG/...`) — not usable as-is.

## Branches and releases

- `main` is current. `feature/uf1-phone-mode` was merged via PR #5 (2026-03-22).
- Latest GitHub release: `v3.1.1-ble-ota` (GATT/UF1 phone mode, persistent naming, dual MAG).
- Branch off `main` for new work (e.g. `feature/ios-gatt`). Always check the branch before starting.

## urf_lib submodule (the BLE stack)

`urf_lib/` → https://github.com/ultimaterobotics/urf_lib, pinned at `6cb5e9c` (detached HEAD).
Upstream `main` is one docs-only commit ahead (`0869d35`); no need to bump for that.
**The iOS work (2026-11-30) changed urf_lib in the working tree and is not committed** — see the iOS section;
it has to be committed and pushed in urf_lib, then the submodule pointer bumped here.

**urf_lib is a hand-written BLE stack, not a Nordic SoftDevice.** Link layer, L2CAP, ATT/GATT and SMP
all live in urf_lib and run straight from the RADIO IRQ. Phone-compatibility problems (iOS included)
are fixed in this code, not by configuring an SDK.

| File | What lives there |
|---|---|
| `urf_ble_peripheral.c` | Link layer: adv / scan response / CONNECT_IND (`ble_adv_irq`), connection events + hopping (`ble_LL_hop`, `ble_conn_irq`), LL control PDUs (`ble_process_LL_control`, `ble_LL_process_answer`), L2CAP dispatch by CID (`ble_process_LL_data`) |
| `urf_ble_att_process.c` | ATT server / GATT DB: MTU exchange, discovery, read/write, notifications (`ble_process_ATT`, `ble_check_notifications`) |
| `urf_ble_smp_process.c`, `urf_ble_encryption.c` | Pairing / encryption — unused by uMyo |
| `ble_const.h` | Opcodes/constants. Uncomment `BLE_DEBUG_PRINTS` for UART logging of LL/ATT traffic |
| `urf_ble_peripheral_ok.c` | Stale copy, not compiled — ignore |

Rules:
- urf_lib is shared with `umyo-bootloader`. To change it: commit inside `urf_lib/`, push to the urf_lib repo,
  then commit the bumped submodule pointer here. Prefer `#ifndef`-guarded macros so other users are unaffected.
- After any urf_lib change: `make clean`, then build.
- Overrides for macros defined in urf_lib `.c` files go in `uMyo_fw_v3_1/ble_flags.mk` (`URF_BLE_FLAGS`,
  added to CFLAGS by the Makefile and used by the simulator too). A `#define` in a uMyo header does **not** reach
  urf_lib's translation units (the urf_lib README suggests that — it's wrong).
- New urf_lib behaviour goes behind a macro whose default keeps the old behaviour (other users: the bootloader).

urf_lib options (defaults keep the original stack; uMyo's values in `ble_flags.mk`):

| Macro | Default | uMyo | Meaning |
|---|---|---|---|
| `URF_BLE_LL_STRICT_ACK` | 0 | 1 | Spec-compliant connection-event handler (`ble_conn_rx_strict`) + L2CAP signaling + strict timing — see iOS section |
| `URF_BLE_LL_MAX_OCTETS` | 64 | 251 | LL payload advertised in LL_LENGTH_REQ/RSP |
| `URF_BLE_ATT_MAX_MTU` | 96 | 247 | Largest ATT MTU accepted in Exchange MTU |
| `URF_BLE_MAX_VALUE_LEN` | 96 | 244 | `sCharacteristic.value` size (must be the same in every translation unit) |
| `BLE_FORCE_SAME_EVENT_RESPONSE` | 0 | 0 | See below |
| `BLE_CPU_STALL_MARGIN_US` | 500 | — | Safety margin in `ble_prepare_cpu_stall()` |
- There is no `urf_lib/CLAUDE.md`; urf_lib notes live here.

### `BLE_FORCE_SAME_EVENT_RESPONSE`

Defaults to `0` in `urf_ble_peripheral.c`; the uMyo Makefile does not override it.
- `0` = always defer LL control responses to the next connection event — needed for Android (Samsung).
- `1` = always answer in the same event.
- `-1` = auto: chosen from the central's LL_VERSION_IND company ID (0x000F Broadcom → same-event,
  0x0075 Samsung → deferred), and flipped if a connection drops before reaching ATT. (Some Android phones,
  e.g. Pixels, also use Broadcom controllers — a plausible reason auto mode was abandoned.)

The original stack comment says **iPhones need same-event responses**. The likely cause was the original
handler ACKing a control PDU and then dropping it while an answer was pending; the strict handler NACKs it
instead (the central resends), and in the simulator deferred mode (`0`) then works for iOS-style pipelined
centrals and Android alike. **Not yet confirmed on a real iPhone or Samsung.** Keep `0` unless hardware says otherwise.

## Firmware variants (what gets flashed)

| Variant | Description |
|---|---|
| `fw-base` | MAG + memory fixes only. No BLE, no OTA. Needs SWD programmer to update. |
| `fw-ble` | BLE working, old bootloader. Needs one-time SWD flash to get OTA bootloader, then wireless forever. |
| `fw-ble-ota` | Full new stack, OTA-capable out of the box. This is the target state. |

Reference compiled `.hex` and `.bin` are in `fw-ble-ota-shipped-with-ukrposhta-march-2026/` — not a repo,
just reference artifacts, kept outside the repo and not present on every machine.
The `v3.1.1-ble-ota` GitHub release `.hex` is the reference that is always reachable.

## LED indicators

- Blue → BLE mode
- Green → base (nRF24) mode
- Purple → nRF24 active

## UF1 transport — profile summary

One UF1 frame = one physical device. Raw EMG is canonical. FFT is computed locally, not transmitted.

| Profile | Content | Payload |
|---|---|---|
| S1 | raw EMG + QUAT | 60-byte notify |
| S2 | raw EMG + IMU + MAG + QUAT | 52-byte raw notify + 26-byte aux notify |
| S2P | S2 content, packed (iOS) | one variable-length frame per connection event, type byte 0xA2 — `uf1_s2p.h` |
| M1 | multi-sensor raw only | bridge mode, not yet implemented in app |
| M2 | multi-sensor raw + one reference IMU | not yet implemented |
| X1 | full experimental, high-MTU | not promised |

MTU 64 = conservative baseline. MTU 247 = optimized, not universal.

Every connection starts in **S2** (`switch_to_ble()` sets `g_phone_profile = UF1P_S2_SINGLE_ADV_CAL`), so
Android and the workbench see no change. A client switches profile by writing `01 pp` to FBD03 (pp: 00 S1,
01 S2, 02 S2P); selecting S2P also asks the central for 15–30 ms and a Data Length Update.
Receivers tell S1/S2 packet types apart by notification length (60 / 52 / 26); S2P frames start with 0xA2 and
their lengths (8 or 2 mod 16) never collide with those.
If the central never raises the ATT MTU (stays 23), S2 raw packets carry fewer chunks (20 or 36 bytes) and
aux26 is dropped below MTU 29; S1 falls back to S2.

## Flash memory layout

nRF52832, 512KB total flash.

```
0x00000 ┌────────────────────────────┐
        │  Bootloader                │  16 KB  (0x0000–0x3FFF)
0x04000 ├────────────────────────────┤  ← firmware starts here (FLASH ORIGIN)
        │  .text (code + rodata)     │  ~58 KB
        │  .data init image          │  ~240 B, directly after .text
0x12728 ├────────────────────────────┤  ← image end, working tree + GCC 8.2.1, 2026-11-30 (v3.1.1 release: 0x0F734)
        │  (free, ~24 pages)         │
0x2B000 ├────────────────────────────┤
        │  Calibration storage       │  4 KB — wear-leveled, 256 × 16-byte records
        │  (IMU zeroes, MAG min/max) │  ← STORAGE_PAGE_ADDRESS
0x2C000 ├────────────────────────────┤
        │  (free)                    │
        │  ...                       │
0x3FFFF ├────────────────────────────┤  ← OTA erase ceiling (max firmware = 0x3BFFF)
0x40000 ├────────────────────────────┤  ← safe zone — NEVER touched by OTA
        │  Device name storage       │  wear-leveled, 16-byte records
        │                            │  ← NAME_STORAGE_PAGE_ADDRESS
        │  (free above)              │
0x7FFFF └────────────────────────────┘
```

**Critical:** OTA erase is hardcapped at page 64 (0x40000). Everything at 0x40000 and above
survives firmware updates unconditionally.

**Calibration at 0x2B000 is safe while firmware stays under ~156KB.** Current firmware is
~58KB — plenty of headroom. But it is not protected by design, only by size. If firmware
ever grows significantly, calibration must be migrated to 0x40000+.
Do not place any new persistent storage below 0x40000.

**Flash writes stall the CPU.** The nRF52832 halts the CPU — and every interrupt — while it programs a word
(up to 338 µs) or erases a page (up to 89.7 ms; PS "Flash programming" maximums, no partial erase on this chip).
The BLE stack runs from interrupts, so a write in the middle of a connection event sends the central's own packet
back, and an erase loses hops and the link. Rules (`main.c`, "flash writes vs. the radio"):
- Every flash write goes through `flash_op_begin()` / `flash_op_end()` in `housekeeping_service()`. It asks
  urf_lib `ble_prepare_cpu_stall(us)`: OK only between connection events with enough time to the next hop, or
  while advertising (it closes the listen window). Interrupts stay off from the check to the end of the write.
- A page erase (~90 ms) never fits between connection events at normal intervals, so a write that needs one
  waits for the link to end. `load_persistent_state()` compacts a page with fewer than 64 free records at boot
  (radio off) so that practically never happens.
- Name and calibration writes are deferred (`g_name_persist_pending`, `dev_state_changed`); RAM, GATT and
  advertising update immediately.
- `persistent_storage.c` reads/writes flash only through `FLASH_U32` / `FLASH_U8` / `FLASH_WRITE32` so the
  simulator can run it.

**The linker will not catch an overflow.** The Makefile links with `urf_lib/nrf_usdk52/ur_device_nrf52.ld`
(FLASH = 0x4000, length 0x80000), which does not stop at 0x2B000 or the OTA ceiling. Check the image end
after builds that add code: `arm-none-eabi-size build/uMyo.out` (text + data, added to 0x4000).

## BLE GATT characteristics

Service UUID: `93375900-F229-8B49-B397-44B5899B8601`

| Characteristic | UUID | Handles | Properties | Purpose |
|---|---|---|---|---|
| Telemetry | `FC7A850D-C1A5-F61F-0DA7-9995621FBD01` | 0x31/0x32/0x33 | READ, NOTIFY | EMG/IMU/QUAT stream |
| Device name | `FC7A850D-C1A5-F61F-0DA7-9995621FBD02` | 0x34/0x35/0x36 | READ, WRITE_NO_RESP, NOTIFY | Read/write 16-byte device name |
| Control / status | `FC7A850D-C1A5-F61F-0DA7-9995621FBD03` | 0x37/0x38 | READ, WRITE, WRITE_NO_RESP | Profile select, conn-param / DLE requests; 16-byte link status |

Standard services (added 2026-11-30): GAP 0x1800 at 0x01–0x05 (Device Name 0x2A00 = stored name without
terminator at 0x02/0x03, Appearance 0x2A01 = 0x0540 Generic Sensor at 0x04/0x05) and GATT 0x1801 at 0x06–0x09
(Service Changed 0x2A05 at 0x07/0x08, CCCD 0x09).

FBD03 writes (`UMYO_CTRL_CMD_*`): `01 pp` select profile; `02 min max lat to` (u16 LE each) send an L2CAP
connection parameter request; `03` ask for a Data Length Update. Read: 16 bytes — status version, active profile,
ATT MTU, max LL TX payload, interval, conn-param result (−1 none, 0 ok, 1 rejected, 2 not understood), feature
bits (0x01 strict LL, 0x02 S2P), raw queue drops, S2P seq, and worst RX END → reply-ready time in µs (byte 15;
the radio transmits ~140 µs after RX END, so a value near that is a timing bug — check it on hardware).

**GATT database layout** (`umyo_ble_fill_services()` in `main.c`):
- Handles 0x01–0x09 standard services, 0x30–0x3F uMyo. Never move existing handles (iOS caches the table;
  Service Changed exists but is never indicated). Free: 0x0A–0x2F.
- Register services/characteristics in ascending handle order. urf_lib discovery returns the first match
  in *registration* order, and Read By Group Type skips 128-bit services once it has emitted 16-bit ones.
- The name characteristic is WRITE_NO_RESP, not WRITE. Clients must write without response
  (iOS: `.withoutResponse`, otherwise CoreBluetooth refuses the write).
- urf_lib truncates written values to 24 bytes. Characteristic values are capped at `URF_BLE_MAX_VALUE_LEN` (244).
- ATT MTU: the firmware accepts up to 247 (`ble_update_our_mtu(247)`); notifications are cut to the negotiated MTU − 3.

**Advertising** (`prepare_and_send_BLE()`): connectable ADV_IND from a random static address derived from
FICR DEVICEID[1] (`umyo_get_ble_mac()`). AdvData uses 29 of 31 bytes: flags (3) + short name, first 7 chars (9)
+ manufacturer data (17; the first two bytes are `adc_data_id` and `battery_level`, not a real company ID).
The scan response (`umyo_update_scan_response()`, urf_lib `ble_set_scan_response_data()`) carries the 128-bit
service UUID (18 B) and the name (complete, or shortened to 11 chars). iOS filtered scans
(`scanForPeripherals(withServices:)`) need it.

**Device name characteristic behavior:**
- On connect: firmware sends one-shot notify with current name after CCCD enabled
- Android should READ the characteristic on connect — do not rely solely on the notify
- On write: firmware takes the written bytes up to the first NUL (a terminator is optional), requires 1–15
  printable ASCII chars (0x20–0x7E), updates RAM, characteristic, GAP name and scan response at once, and
  writes flash at the next radio-quiet moment. A rejected write leaves the characteristic showing the stored name.
  (Before 2026-11-30 a shorter name written without a terminator kept the old name's tail, e.g. "Arm" over
  "L-Forearm" → "Armorearm", and only the first char was validated.)
- Name persists across power cycles and OTA updates (stored at 0x40000)
- Default if blank: `uMyo-XXYY` where XX/YY are last 2 bytes of chip MAC
- Max 15 usable chars + null terminator (16 bytes total)
- First 7 chars of name also appear in BLE advertising packet

## Device naming

Names are stored on the device itself — they survive OTA, are visible in BLE advertising,
and travel with the hardware regardless of which app or tool connects to it.

Same name = same group. Three devices all named `L-Forearm` form a group automatically.
Channel within group is assigned by connection order in the app.

Python workbench reads name from stream and labels lanes as `L-Forearm / Ch1` etc.
Renaming is done from the phone app (Android today, iOS planned). Python only reads the name.
Clients should write the name without a terminator (nRF Connect does) or with one — both work.

## ⚠️ Critical fix — BLE connected streaming

`umyo_ble_conn_tick(ms)` must run **unconditionally** while connected over GATT.
It must NOT be gated by `unsent_cnt` or any similar send-queue check.

This was the root cause of "notifications enabled, waiting for data..." with no stream arriving.
The ADV/legacy path may stay gated separately — that's fine.
Do not re-gate the connected tick call.

## ⚠️ Rule — never block the main loop or write flash directly while BLE runs

The stream is built in the main loop (`umyo_ble_conn_tick()`), and the ADC keeps one 8-sample chunk
(7.2 ms): a main loop blocked for longer silently loses samples, and the sample index doesn't show the gap.
LED feedback uses `blink_start()` (non-blocking; the old 0.9 s / 3 s / 6 s `delay_ms` loops at the gyro zero
test, end of magnetometer calibration and manual re-zero are gone). Flash writes go through
`flash_op_begin()` (see Flash memory layout). Mode-switch blinks in `switch_to_*()` still block, before the
radio starts — that's fine.

## ⚠️ Critical fix — QMC5883P MAG re-arm

In `qmc_read()`, after reading MAG data, the next read must be re-armed:
```c
twim_read_buf(qmc_addr, qmc_data_reg, 6);
```
Without this, the driver re-parses stale data on every call.
The fix is in place — do not remove it.

Also note: QMC5883L and QMC5883P are separate chips with separate code paths. Keep them distinct.
The old fallback path also exists. Don't accidentally merge these.

## S2 payload contract

All fields are little-endian `int16` unless noted (built in `umyo_ble_conn_tick()` / `build_aux26_payload()`).

- **52 B raw ("raw3")**: `u32` sample index of the first sample, then 24 × `i16` EMG samples
  (3 chunks × 8 consecutive samples from the single EMG channel at ~1116 Hz). Not 3 electrodes.
- **26 B aux26**: acc x,y,z · gyro x,y,z · mag x,y,z · quat w,x,y,z (quat scaled ×32000).
  Sent at most every 40 ms and takes priority over raw.
- **60 B (S1, currently unused)**: the 52 B raw layout + quat w,x,y,z.

Android (and the future iOS app) parse these by length. If payload sizes change, every parser must change too — coordinate.

**S2P frame** (`uf1_s2p.h`, the format's single definition, shared with the simulator): `A2` type · flags
(bit0 = aux26 at the end) · seq (+1 per frame; gaps = lost frames) · n_chunks · `u32` first sample index ·
n × 8 `i16` EMG samples (consecutive) · aux26 if flagged. Size 8 + 16n (+26), at most min(244, MTU−3,
LL payload−7). Built just in time, one per connection event, with everything queued; aux26 at most every 40 ms.

## iOS / CoreBluetooth support (2026-11-30, branch `feature/ios-gatt`, not committed)

Goal: an iPhone connects over GATT directly (no Android bridge) and streams. **Implemented and passing the
simulator; not yet run on an iPhone, a Samsung, or any real device.** Original findings → what was done:

| # | Finding (v3.1.1) | Fix |
|---|---|---|
| 1 | Deferred LL answers: a control PDU arriving while an answer was pending was ACKed, then dropped (iOS pipelines FEATURE_REQ + VERSION_IND) | Strict handler NACKs it (NESN not flipped), the central resends. Mode `0` now serves both kinds of central in the sim |
| 2 | One packet per connection event, ~71.5 notifications/s needed for S2, iOS gives 15–30 ms | S2P profile: one packed frame per event (up to 13 chunks + aux in 244 B). DLE 251 / MTU 247. MD stays 0 |
| 3 | Peripheral never asks for an interval; iOS apps can't set one | L2CAP signaling (CID 5): Connection Parameter Update Request on S2P selection (15–30 ms, latency 0, 6 s — inside Apple's rules), response parsed, unknown requests get Command Reject |
| 4 | Unsupported ATT requests got no reply (30 s timeout) | Error 0x06 fallback, 0x10 for non-0x2800 group types, Find By Type Value, Read Blob, MTU applied, Read By Type 128-bit compare fixed, WRITE_CMD no longer drops a pending response, length checks → 0x04 Invalid PDU |
| 5 | No service UUID advertised | Scan response with the 128-bit UUID + name (`ble_set_scan_response_data`) |
| 6 | No GAP / GATT services | Added at 0x01–0x09 (see GATT section) |
| 7 | DLE/MTU mismatch (60 B notify > 64 octets; MTU never applied) | LL max octets 251, MTU applied and enforced, S2 sized to the MTU |

Further bugs found by the simulator and fixed (link-layer ones under `URF_BLE_LL_STRICT_ACK`; all present in v3.1.1):
LL_TERMINATE_IND not ACKed (phone waits for supervision timeout); corrupted CONNECT_IND accepted; losing the
first packet failed establishment; radio deaf (RXIDLE) after a foreign packet; reply sent from the RX buffer
(echo) and retransmissions with changed content; a stale notification with old data sent before subscription
after a reconnect; anchor measured from packet END (length-dependent) → link loss at 60 ppm / 30 ms and
120 ppm / 15 ms; channel map / connection update received in or after its instant (fading burst) left the link
half-synchronised; truncated LL control PDUs parsed. Also the firmware-level flash-stall, blocking-blink and
rename-tail bugs (see Flash memory layout, the main-loop rule and Device name).

urf_lib API added (declared in `urf_ble_peripheral.h` / `urf_ble_att_process.h` / `urf_timer.h`):
`ble_set_scan_response_data`, `ble_request_data_length`, `ble_request_conn_params` (validates ranges, returns
−2 if invalid), `ble_get_conn_param_result`, `ble_get_conn_interval`, `ble_get_max_tx_payload`,
`ble_get_tx_setup_max_us` (DWT probe), `ble_prepare_cpu_stall`, `ble_att_notification_len` /
`ble_att_build_notification`, `schedule_event_shift`, `schedule_event_remaining_us`.
Strict internals in `urf_ble_peripheral.c`: `ble_conn_rx_strict` (SN/NESN, TX priority: LL control > rest of a
fragmented L2CAP frame > ATT response > signaling > notification), `ble_strict_timing` (anchor from the first
packet's ADDRESS time), `ble_strict_check_instant`, `ble_ll_ctrl_min_len`.

**iOS app contract** (what the app must do):
1. Scan for service `93375900-F229-8B49-B397-44B5899B8601` (it's in the scan response, so a foreground scan
   finds it). Background discovery isn't guaranteed (UUID not in AdvData): reconnect known devices with
   `retrievePeripherals(withIdentifiers:)` + `connect` (pending connect).
2. `discoverServices(nil)` or `([uuid])` — both work now.
3. Subscribe to FBD01, then write `01 02` to FBD03 **after every connection** (each connection starts in S2).
   The device then asks for 15–30 ms and a Data Length Update.
4. Parse by first byte / length: 0xA2 → S2P (`uf1_s2p.h`); otherwise S2 lengths (52/36/20 raw, 26 aux), which
   arrive until the profile write lands. Use S2P `seq` gaps for lost frames and the sample index for continuity.
5. Rename: write FBD02 with `.withoutResponse`. Name: `peripheral.name` (GAP) or read FBD02.
6. Optional: read FBD03 for MTU / LL payload / interval / conn-param result; at 30 ms (request rejected)
   S2P still carries the full stream, with ~35 ms mean latency instead of ~17 ms.

**Hardware test plan** (nothing above is hardware-verified):
1. Flash, then nRF Connect / LightBlue on an iPhone: discovery, subscribe, write `01 02`, read FBD03
   (interval 12–24, ideally 12 = 15 ms; LL payload 251; MTU 185–247; conn-param result 0; byte 15 well below 140 µs).
2. Android app on a Samsung and a Pixel: S2 must stream exactly as with v3.1.1 (MTU 64 negotiated).
3. Python workbench.
4. Rename 70+ times while streaming, power-cycle, check the name. Leave connected > 20 s after boot (gyro
   zero write) and watch for drops.
5. If anything fails: nRF Sniffer (nRF52 DK/dongle) + `BLE_DEBUG_PRINTS`, and reproduce it in the simulator.

## Simulator (`uMyo_fw_v3_1/sim/`)

Host program that runs the real `main.c` BLE path, urf_lib and `persistent_storage.c` against an nRF52832
model (radio, TIMER3, NVMC/flash, CPU stalls, SAADC) and spec-based centrals (iOS, Android, BLE 4.0) with
fault injection, checking every packet and EMG sample. Full docs: `sim/README.md`.

```bash
cd uMyo_fw_v3_1/sim && make                    # clang, ASan/UBSan; 4 variants
./build/umyo_sim_strict -s all -n 5            # 24 scenarios; must be 0 failed
./build/umyo_sim_strict -s ios-s2p -n 1 -v 1   # one run with the report (-v 3 every packet, -pcap for Wireshark)
python3 tools/ab_metrics.py 10                 # A/B: v311 / legacy / ungated / strict
```

- Variants: `strict` (what ships), `legacy` (urf_lib defaults), `v311` (HEAD main.c + urf_lib `6cb5e9c`),
  `ungated` (strict without the flash gating). Only `strict` is expected to pass.
- Run it after every firmware or urf_lib change, and add a scenario for every bug found on hardware.
- 2026-11-30: 24 scenarios × 104 seeds, 2496/2496 pass (strict). A/B, 10 seeds: v3.1.1 fails every
  scenario (40–48% EMG lost with iOS-like centrals, 7.8% Samsung-like, supervision timeouts under clock drift,
  interrupts held off by flash writes); strict loses 0% (1% under 8% packet loss), except `drift+60-30ms`,
  which runs S2 at 30 ms on purpose (a capacity limit for every variant).
- It does not model code execution time or real phone stacks — see the README's Limitations.

## What's not yet done

- iOS direct GATT: implemented and passing the simulator, **not hardware-tested** — see the iOS section's test plan
- Commit the urf_lib changes in urf_lib, push, bump the submodule pointer; commit `feature/ios-gatt`
- iOS app (contract in the iOS section)
- Multi-device BLE — single-device only right now, active next work area
- Android app refactor for multi-GATT + device naming UI (in progress); S2P parsing optional there
- Python workbench update to read name from stream and label lanes
- Battery % not yet filled in STATUS frames
- Calibration storage migration to 0x40000+ (low urgency while firmware < 156KB)
- Top-level `README.md` still says the BLE/OTA branch is "pending merge" — stale
