# Project audit — CAN-FD bridge on ESP32-C5 (`ioniq5_canfd_bridge`, directory "v2.3open")

*Polski: [AUDYT.md](AUDYT.md) · Readme: [README_EN.md](README_EN.md) · Development: [ROZWOJ_EN.md](ROZWOJ_EN.md)*

**Audit date:** 2026-12-05
**Audited code:** `CMakeLists.txt`, `main/CMakeLists.txt`, `main/main.c`, `main/bridge_web_ota.c`,
`main/bridge_web_ota.h`, `main/hyundai_canfd_mdps.c`, `main/hyundai_canfd_mdps.h`,
`partitions.csv`, `sdkconfig`, `sdkconfig.defaults`
**Environment (from build logs):** ESP-IDF v6.0, target `esp32c5`, unicore, 240 MHz, 8 MB flash, 8 MB PSRAM (quad, 40 MHz), FreeRTOS 1 kHz

## 0. Method and evidence

| Source | What it shows |
|---|---|
| `build/log/idf_py_stdout_output_7608` | full build; **zero warnings and errors** for `main/*.c` |
| `build/log/idf_py_stdout_output_38824` | startup log from COM3: PSRAM 8 MB OK, AP + HTTP up, no panic |
| startup log, lines 136–237 | both channels `state=0` (ACTIVE), **`RX=0`, `TXok=0` the whole time** |
| `sdkconfig` | secure boot **disabled**, flash encryption **disabled**, rollback **enabled**, TWDT 5 s |
| HKG CAN-FD specification (opendbc) | checksum pattern `hkg_can_fd_checksum` and definition `BO_ 234 MDPS: 24` |

**The most important caveat:** the log shows the device **never processed a single frame** (`RX=0`).
The data path (ISR → queue → worker → TX) and the entire MDPS logic **have no confirmation of working
on the bus**. That is not a criticism of the author — it is a fact that changes the weight of the
findings: data-path bugs could not have shown up.

---

## 1. Summary

| Severity | Count | Area |
|---|---|---|
| **P0 – critical** | 4 | MDPS checksum, no bus fail-safe, unauthenticated OTA, no vehicle-state interlock |
| **P1 – high** | 6 | permanent halt with no exit, no rollback, frame loss, false halt, OTA path, PSRAM in ISR |
| **P2 – medium** | 10 | concurrency, HTTP stack, counters, error handling, tuning |
| **P3 – housekeeping** | 8 | includes, cosmetics, sdkconfig |

**Overall assessment:** the code is readable, consistently split into modules, with sensible TWAI
driver error handling (bus-off "generation" recovery, routing epoch, statistics). For a hobby
project it is above average in structure. But: **the main feature (MDPS spoofing) is written with
the wrong checksum** and as it stands has no right to work on a vehicle, and the bridge architecture
has no fail-safe path — a firmware failure cuts the vehicle's CAN bus. Fix priority:
**K1 → K2 → K3 → W1/W2**.

---

## 2. Critical findings (P0)

### K1. Wrong HKG CAN-FD checksum — the forged 0x0EA frame will be rejected
**File:** `main/hyundai_canfd_mdps.c:18-36`, used at `:123-125`
**Severity:** critical (feature does not work / generates a CRC error on the bus)

Hyundai/Kia reference algorithm for CAN-FD (`hkg_can_fd_checksum`, [opendbc](https://github.com/commaai/opendbc/blob/master/opendbc/car/hyundai/hyundaicanfd.py)):

```python
crc = 0                                  # init 0x0000, NOT 0xFFFF
for i in range(2, len(d)):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
crc = ... (address & 0xFF)               # LSB first
crc = ... ((address >> 8) & 0xFF)
if   len(d) == 8:  crc ^= 0x5F29
elif len(d) == 16: crc ^= 0x041D
elif len(d) == 24: crc ^= 0x819D         # <-- MDPS 0x0EA (BO_ 234 MDPS: 24)
elif len(d) == 32: crc ^= 0x9F5B
```

The project code differs in **two** places:

1. `crc = 0xFFFFU` (`hyundai_canfd_mdps.c:29`) — that is CRC-CCITT-FALSE, while HKG uses init `0x0000`.
2. **No final length-dependent XOR.** The MDPS frame has 24 bytes (`BO_ 234 MDPS: 24 SFA` in
   `opendbc/dbc/generator/hyundai/hyundai_canfd.dbc`), so `crc ^= 0x819D` is required.

The address byte order (`id & 0xFF`, then `id >> 8`) and the `data[2..len-1]` range are **correct** —
these are the only two bugs in this place.

**Numerical proof** (computed for frame `00 00 5A 00 00 00 00 00 00 00 FF 0F 00…`, 24 B, ID 0x0EA, torque raw = 4095):

| Implementation | Result |
|---|---|
| current code | `0x407D` |
| correct (HKG/opendbc) | **`0x2E6A`** → `data[0]=0x6A`, `data[1]=0x2E` |

**Effect:** every 0x0EA frame modified by the bridge goes out with a mismatched checksum. Receivers
(ESC, ICSC, RWA, VPC_C, ADAS camera) in HKG CAN-FD validate CHECKSUM — the frame will be rejected,
and at best a DTC from bus CRC errors will appear. In other words: **spoofing does not work, and
the bridge actively "spoils" traffic that was previously valid.**

**Fix** (Appendix A) + a unit test on the `0x2E6A` vector.

---

### K2. No fail-safe path — the bridge is a series element of the bus
**File:** `main/main.c:69-75` (`route_available`), `:189-195` (`halt_bridge`), `:250-260` (disable in halt),
`:380-387` (halt after TX error), `:116-122` (drop when unavailable)
**Severity:** critical **in a series topology** (to be confirmed with a schematic)

The code clearly implies an "inline" topology: both channels work with an all-passing filter
(`mask = 0`, `:411-414`), every frame from CHx is forwarded to CHy, and when the bridge is stopped
frames are **discarded** (`drop_unavailable`) and the TWAI nodes are **disabled** (`twai_node_disable`).

Consequences that must be stated plainly:

* `halt_bridge()` (OTA, TX error, timeout, `unexpected_tx`) **cuts the bus** — segments can no longer see each other.
* A disabled controller **stops acknowledging frames (ACK)** → ECUs on the cut-off side enter bus-off
  after ~32 failed retransmissions and report DTCs.
* Panic/reboot (and `app_main` uses `ESP_ERROR_CHECK`, `:410-420`, `:442`, `:452-455`, `:482`) = another
  bus cut, up to ~2.2 s (see boot measurement in §7) — and in a loop if the error is deterministic.
* No **hardware bypass** (relay/analog switch) and no "listen-only + give the bus back" mode at all.

**Recommendation:** a hardware-controlled bypass path (GPIO + relay/analog switch, normally closed
when the MCU is dead), a hardware watchdog, and the rule: *no firmware state may leave the bus cut*.
Alternatively: the bridge must not be a series element — it should be a tap (one transceiver, listen)
or have an external bypass.

---

### K3. OTA and API without authentication + no image signature + AP password in source
**File:** `main/bridge_web_ota.c:300-369` (OTA), `:228-239` (`/api/mdps`), `:26-27` (`main.c` — SSID/password)
**Severity:** critical (security)

* `POST /api/ota` accepts **any** file without a token, password, session or CSRF. `POST /api/mdps?enabled=1`
  as well. There is no authorization at all.
* The AP password is **hardcoded in source**: `WIFI_AP_PASS "ioniq5_bridge"` (`main.c:27`) and is the only barrier.
* `# CONFIG_SECURE_BOOT is not set`, `# CONFIG_SECURE_FLASH_ENC_ENABLED is not set` — the image is neither
  signed nor encrypted, so any uploaded firmware is "genuine" for the bootloader.
* Effect: a person within Wi-Fi range (e.g. in a parking lot, next to the car) can **upload their own
  firmware** to a device sitting on the vehicle CAN bus, or enable/disable spoofing with a single HTTP request.

**Recommendation (minimum):** a random AP password generated at first boot and shown to the user,
a header token for all `/api/*`, `esp_ota_*` + signature verification (secure boot), disabling the AP
outside service mode (button), rate-limiting.

---

### K4. No vehicle-state interlock whatsoever; spoofing active from boot
**File:** `main/hyundai_canfd_mdps.h:12` (`ENABLE_TORQUE_SPOOFING 1`), `main/main.c:482` (web start without interlock)
**Severity:** critical (safety/operation)

* `ENABLE_TORQUE_SPOOFING 1` → after every boot spoofing is **enabled**, without user confirmation
  and without the possibility of a permanent disable (state is not saved in NVS; after reset it returns to ON).
* Emulating "hands on the wheel" (adding ±torque to `MDPS_StrTqSnsrVal`) **bypasses the hands-on
  monitoring system** in LKAS/HDA — i.e. disables a safety function while driving.
* OTA (K3) can be triggered **while driving** from a phone — there is no check of vehicle speed,
  ignition state, or bus silence. Combined with K2 = loss of a bus segment in motion.

**Recommendation:** default **OFF**, state in NVS, enabling only from a physical button/with a closed
circuit + speed = 0, OTA only at `v == 0` and with no CAN traffic. This is not a matter of "code
hygiene" but of responsibility — the device interferes with the steering system.

---

## 3. High findings (P1)

### W1. `bridge_halted` is a one-way latch — no recovery, no `/api/reboot`
**File:** `main/main.c:65-67`, `:189-195`, `:250-260`; `main/bridge_web_ota.c:307-309`
`halt_bridge()` sets `bridge_halted = true` and **nobody ever clears it**; `ota_lock_cb` reacts only to
`lock_for_ota == true` (`:197-203`). Effect: **a failed OTA (Wi-Fi drop, bad file, no space) leaves the
bridge dead until power removal** — and the UI has no reboot button. On a vehicle this means a cut bus
until the next ignition cycle.
**Fix:** `set_ota_lock(false)` should trigger a resume procedure (re-enable nodes + reset `stopped`),
plus `POST /api/reboot` with confirmation.

### W2. The OTA image is confirmed immediately → rollback will never work
**File:** `main/main.c:483` → `main/bridge_web_ota.c:427-436`
`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`, but `bridge_web_ota_confirm_valid_app()` is called ~200 ms after
boot, before anything checks whether the new image actually works as a bridge. Rollback is effectively
disabled: an image that boots but does not bridge (e.g. wrong CAN config, wrong pin) is accepted as valid.
**Fix:** confirm after a "health check" (e.g. 30 s without errors, both channels ACTIVE and at least one
successful transmission) or after an explicit UI command; otherwise
`esp_ota_mark_app_invalid_rollback_and_reboot()`.

### W3. Silent frame loss under load (queue > TTL, no retry)
**File:** `main/main.c:19-21` (`BRIDGE_QUEUE_DEPTH 128`, `FRAME_MAX_AGE_MS 50`), `:350-354`, `:116-122`
A queue of 128 frames at 1000 frames/s is ~128 ms of headroom, but the TTL is 50 ms — so when it
overflows most frames are dropped as stale anyway. Frames are **discarded irreversibly** (no retry,
no priorities, no distinction of critical IDs). For an in-vehicle bridge this is a risk: dropped
frames are lost ECU messages.
**Fix:** split queues/priorities (e.g. safety IDs always first), reduce the depth to ~TTL × throughput,
add a "drop per ID" metric and a UI alarm.

### W4. `unexpected_tx` causes a permanent halt (false alarm)
**File:** `main/main.c:126-147` (lines 131-134)
If a TX-done event comes with a different frame pointer or when `pending == false` (e.g. after an abort
during recovery), the bridge **shuts down permanently**. That is a very harsh reaction to a situation
that may be a driver artefact. Also `tx_frame` is a single reused object and matching is by pointer —
a late event for frame N "consumes" the state of frame N+1.
**Fix:** add a frame counter/serial in `tx_frame` and compare it, and treat `unexpected_tx` as a
warning (statistic + LED), not as a bridge shutdown.

### W5. OTA path: several handling bugs
**File:** `main/bridge_web_ota.c:300-369`
* `esp_ota_abort(ota_handle)` is also called after a **successful** `esp_ota_end()` (short-circuit `||`
  in the condition at `:356`): if `end` succeeded and `set_boot_partition` failed, abort gets a
  handle that has already been freed. Split the steps and clear `ota_handle`.
* `int remaining = req->content_len;` — no check that `content_len > 0` and does not exceed the
  partition size (3.5 MB); no verification that it is an image of **this** project (see W2/N7).
* `httpd_resp_send_err(...)` + `return ESP_FAIL` in several places — double response; the handler
  should return `ESP_OK` after sending the error.
* No `esp_ota_mark_app_invalid_rollback_and_reboot()` on error — the user gets "OTA failed", but
  the image in `ota_1` may be partially written.

### W6. Logging in the ISR to PSRAM: 1.3 MB rings + 80 B copy per frame
**File:** `main/bridge_web_ota.c:76-99`, `:101-147`; `main/main.c:20`, `:442`
`LOG_ENTRIES_PER_CH 8192` × ~80 B × 2 channels = **~1.31 MB in PSRAM**. `bridge_logger_push()` is called
from the TWAI ISR on **every** frame and copies 80 B to PSRAM under a spinlock. At 240 MHz with 40 MHz
quad PSRAM that is several–a dozen µs of ISR per frame; under heavy traffic (FD 2 Mbit) it is a real
load and a risk of hardware queue overflow. In addition, PSRAM is not available with the cache off —
on the single-core C5 the IDF masks interrupts during flash writes, so this is not a crash today, but it
is a fragile assumption (and `memcpy` in the ISR is not in IRAM, despite `CONFIG_TWAI_ISR_IN_IRAM=y`).
**Fix:** put the ring in internal RAM, smaller (e.g. 256–512 entries/channel), or move the PSRAM write to
a task (ISR only into an SPSC queue); replace `memcpy` with an IRAM-safe loop.

---

## 4. Medium findings (P2)

| # | Place | Problem | Impact |
|---|---|---|---|
| S1 | `main.c:457-461` | `twai_node_get_info()` called **inside** `portENTER_CRITICAL` | driver API under a spinlock: risk of lockup/assert; call the getter outside the section |
| S2 | `hyundai_canfd_mdps.c:6-11` | `volatile` instead of atomics; `mdps_reset_timer_pending` test-and-set from two tasks (worker + HTTP) | lost "timer reset" event, inconsistent UI state |
| S3 | `hyundai_canfd_mdps.c:115-117` | clamp `spoofed_raw` to **4095** instead of 8189 (13-bit range) | +75 addition is clipped for raw ≥ 4021, i.e. in most of the deadband (±25 around 4095 → raw 4070…4120) |
| S4 | `bridge_web_ota.c:241-285` | unbounded `while (true)` loop; `batch[32]` = ~2.5 KB on the HTTP task stack (6 KB) | blocks the single httpd task while downloading logs; stack overflow risk |
| S5 | `bridge_web_ota.c:29-36`, `:192-226` | `snapshot.ota_in_progress` **never set**; JSON uses a separate variable `g_ota_active` | dead API field, confusing for the client |
| S6 | `main.c:498-506` | `faulted` based on **cumulative** counters (`rx_failed`, `drop_full`, …) | after the first drop the LED blinks "fault" forever; no counter reset |
| S7 | `main.c:410-420`, `:442`, `:452-455`, `:482` | `ESP_ERROR_CHECK` on initialization | a deterministic error = reboot loop = repeated bus cuts; no graceful degradation |
| S8 | whole project | no tests (not even CRC) and no traffic-direction verification | spoof works only on CAN2 (`main.c:364`); if the topology is reversed, "Impulses: 0" and nobody notices |
| S9 | `main.c:179-187` | `discard_queue()` adds to `drop_unavailable` also frames dropped during recovery | mixing categories in statistics |
| S10 | `main.c:47-61` | `queue_storage` without `__attribute__((aligned(8)))` | if port/ABI changes, the static queue alignment may stop being guaranteed |

---

## 5. Low / housekeeping findings (P3)

* **N1** `bridge_web_ota.c` uses `PRIu32`/`PRId32` without `#include <inttypes.h>` — works only due to
  transitive includes (fragile when IDF changes).
* **N2** `sdkconfig.defaults:18` — `CONFIG_BT_ENABLED=n` is invalid syntax; correct is
  `# CONFIG_BT_ENABLED is not set`. (It worked, but it is not documented syntax.)
* **N3** `CONFIG_SPIRAM_MEMTEST=y` — from the log: the PSRAM test takes **1.8 s** of boot (265 ms → 2054 ms).
  Disable in production.
* **N4** `bridge_web_ota.c:393-396` — `strlcpy` with a cast to `char *` on `uint8_t[32]` fields; no
  `ap.ssid_len`; no `ap_cfg.ap.channel` (arbitrary channel).
* **N5** `DRAM_ATTR` on `channels[]`/`bridge_lock` (`main.c:63-67`) — redundant (they are in DRAM anyway).
* **N6** `main.c:64` — `(portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED` is a non-portable cast;
  `channel_ring_t.lock` (`bridge_web_ota.c:96`) is initialized the same way.
* **N7** No `httpd_register_err_handler`; `max_uri_handlers = 6` with 6 registered handlers
  (`bridge_web_ota.c:405`) — zero headroom.
* **N8** No firmware version / build timestamp in the UI or in `/api/stats` — makes it hard to audit
  "what is actually flashed".

---

## 6. Detailed analysis

### 6.1 Frame path

```
TWAI ISR (IRAM, prio 3)
  on_rx ──► twai_node_receive_from_isr
        ──► [spinlock] validate dlc/fdf+rtr, route_available(), epoch
        ──► bridge_logger_push()  ──► 64 B memcpy ──► ring in PSRAM (spinlock)
        ──► xQueueSendFromISR(dest->queue) + notify(dest->worker)
worker (prio 18, "CAN1_TX"/"CAN2_TX", stack 4 KB)
  service_channel ──► check halt / bus-off / recovery / pending / TTL
                 ──► xQueueReceive
                 ──► hyundai_mdps_process_to_camera() (CH2 only, TX)
                 ──► twai_node_transmit(timeout 0)
  on_tx (ISR) ──► pending=false, statistics, notify
```

The bus-off/recovery state machine (`main.c:239-388`) is carefully written: a "generation" counter
(`stats.bus_off`) protects against races, there is a 1 s recovery timeout and a "superseded"
distinction. This is the strongest part of the project. Weaknesses: no exit from `bridge_halted` (W1)
and treating `unexpected_tx` as a shutdown (W4).

### 6.2 Why MDPS cannot work (K1) — full reasoning

1. `MDPS` = `BO_ 234` = 0x0EA, DLC 24 (`opendbc/dbc/generator/hyundai/hyundai_canfd.dbc`).
2. `CHECKSUM`: `0|16@1+` — 16 bits, little-endian, in bytes 0–1; `COUNTER` in byte 2.
3. Signal `MDPS_StrTqSnsrVal : 80|13@1+ (1,-4095)` — bits 80–92: byte 10 (8 bits) + low 5 bits of
   byte 11. The code reads it correctly (`mdps.c:89`) and correctly preserves the high 3 bits of byte 11 (`& 0xE0`).
4. The checksum is computed from byte 2 (i.e. **with** COUNTER) and covers address 0x0EA (LSB, MSB) plus
   the final XOR `0x819D` for 24 bytes.
5. The project computes CRC with init 0xFFFF and **without** the XOR → `0x407D` instead of `0x2E6A`.

Effect: the frame is "almost correct", so the most dangerous scenario is not a lack of operation but
**DTCs from checksum errors on the bus** and unpredictable ESC/camera behaviour.

### 6.3 OTA — flow and gaps

`POST /api/ota` → `halt_bridge()` → `esp_ota_begin(OTA_WITH_SEQUENTIAL_WRITES)` → `recv`/`esp_ota_write` loop
(2 KB heap buffer) → `esp_ota_end` → `set_boot_partition` → `esp_restart()`.

Gaps: no auth (K3), no interlock (K4), no rollback (W2), no recovery after error (W1), wrong `abort`
handling after `end` (W5), no size limit and no "is this our project" verification (W5/N7).

### 6.4 Memory and performance (from the boot log)

* Internal RAM: **217 KB + 11 KB** free after boot; `channels[]` takes ~21 KB statically
  (2 × 128 × 80 B queues) — kept in DRAM, which is correct (written from ISR).
* PSRAM: 8 MB; log rings ~1.31 MB (`CONFIG_SPIRAM_USE_CAPS_ALLOC=y` makes `malloc()` **not** go to
  PSRAM — a good decision).
* Boot: ~2.2 s to `app_main`, of which 1.8 s is `SPIRAM_MEMTEST`. With a cut bus every reset is 2.2 s
  of outage — an argument for K2 and N3.

---

## 7. What the device log confirms and what it does not

**Confirmed:** the device boots correctly, PSRAM works, AP + HTTP server come up, DHCP assigns an
address, both TWAI controllers become ACTIVE, the statistics loop works, no panic for ~230 s.

**Not confirmed (this is the verification gap):** not a single CAN frame (`RX=0`), no transmission,
no bus-off/recovery, no OTA test. All findings in §2/§3 relate to paths with zero coverage in the log.

---

## 8. Fix plan — order

1. **K1** — fix CRC to the HKG algorithm + add a unit test (vector `0x2E6A`). This is the condition for
   anything to work at all.
2. **K2** — hardware bypass / fail-safe; remove `ESP_ERROR_CHECK` from bridge initialization.
3. **K3** — token on `/api/*`, random AP password, image signature (secure boot).
4. **K4** — spoofing OFF by default, state in NVS, speed interlock for OTA and spoofing.
5. **W1/W2** — resume after failed OTA + `/api/reboot`, health-gated image confirmation.
6. **W4/W5** — frame serial instead of pointer, orderly OTA error handling.
7. **W3/W6** — prioritization and TTL, smaller ring in internal RAM.
8. **P2/P3** — MDPS concurrency, clamp 8189, HTTP stack 8 KB, cleanup.

### Hardware test checklist (currently none)

- [ ] CAN analyzer: 0x0EA 24 B frame in both directions, CHECKSUM verification (expected `0x2E6A` for the §2 vector).
- [ ] Measure bridge latency (RX vs TX timestamp) at 10 %, 50 %, 100 % load; check `drop_*`.
- [ ] Bus-off on one channel (disconnect) → does recovery return and does the other channel not follow into bus-off.
- [ ] Interrupted OTA (Wi-Fi disconnect mid-way) → does the bridge return (today: no) and does rollback work.
- [ ] OTA of a "boots but doesn't bridge" image → is there a rollback (today: no).
- [ ] 24 h test: counters, stability, temperature, leaks.
- [ ] Confirmation that the camera/ESC accepts the forged frame (no CRC DTC).

---

## 9. Appendix A — CRC fix (ready to paste)

```c
/* HKG CAN-FD checksum, matching opendbc hkg_can_fd_checksum():
 * init 0x0000, poly 0x1021 (MSB-first), address LSB→MSB, final length-dependent XOR. */
static uint16_t IRAM_ATTR hyundai_canfd_crc(const uint8_t *data, uint8_t len, uint32_t msg_id)
{
    uint16_t crc = 0x0000U;                                  /* was: 0xFFFF */
    for (uint8_t i = 2; i < len; i++) {
        crc = crc16_ccitt_step(crc, data[i]);
    }
    crc = crc16_ccitt_step(crc, (uint8_t)(msg_id & 0xFFU));
    crc = crc16_ccitt_step(crc, (uint8_t)((msg_id >> 8) & 0xFFU));

    switch (len) {                                           /* this block was missing */
        case 8:  crc ^= 0x5F29U; break;
        case 16: crc ^= 0x041DU; break;
        case 24: crc ^= 0x819DU; break;
        case 32: crc ^= 0x9F5BU; break;
        default: break;
    }
    return crc;
}
```

Test: `data = {0x00,0x00,0x5A,0,0,0,0,0,0,0,0xFF,0x0F,0,...}` (24 B), `msg_id = 0x0EA`
→ `0x2E6A`, i.e. `data[0]=0x6A`, `data[1]=0x2E`.

## 10. Appendix B — `POST /api/reboot` sketch

```c
static esp_err_t handle_reboot(httpd_req_t *req)
{
    httpd_resp_sendstr(req, "reboot");
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
    return ESP_OK;
}
```
And in `ota_lock_cb(false)`: re-`twai_node_enable()` both channels, `channel->stopped = false`,
`bridge_halted = false`, `route_epoch++` — so a failed OTA does not leave the bridge dead.

---

## 11. Audit limitations

* **Static** audit + log analysis; no access to the CAN bus, oscilloscope or schematic.
* Topology (series vs tap) inferred from code — K2 needs schematic confirmation.
* I did not verify the `MDPS_OutTqVal` signals / LKAS logic on the camera side; the audit concerns only
  frame correctness and bridge architecture.
* The CRC verdict is based on the opendbc reference (HKG CAN-FD), which is field-proven by openpilot
  on these vehicles.

---

## 12. Status after changes (2026-12-05, partial implementation)

**Only** two changes were implemented: the K1 fix (CRC) and OTA removal. Logs, rings in PSRAM,
partitions and the rest of the bridge behaviour stayed unchanged.

### 12.1 What was changed

| File | Change |
|---|---|
| `main/hyundai_canfd_mdps.c` | K1: `hyundai_canfd_crc()` — init `0x0000` + final length-dependent XOR (24 B → `0x819D`). Added `mdps_crc_selftest()` called from `hyundai_mdps_init()` (vector `0x2E6A`). S3: torque clamp `4095` → `8189` (13 bits; 8190/8191 are RESERVED/Error Indicator per DBC). |
| `main/bridge_web_ota.c` | Removed `handle_ota_post`, route `/api/ota`, `g_ota_active`, `#include esp_ota_ops.h`. UI: OTA card → "Firmware" card (version + date), `/api/stats` returns field `fw` (N8). `max_uri_handlers` 6 → 5. |
| `main/bridge_web_ota.h` | Removed `ota_in_progress`, `set_ota_lock`, `bridge_web_ota_confirm_valid_app()`. |
| `main/main.c` | Removed `ota_lock_cb` + the `.set_ota_lock` entry, the `bridge_web_ota_confirm_valid_app()` call. `halt_bridge()` stays (used on TX error). |
| `main/CMakeLists.txt` | `app_update` → `esp_app_format` in `REQUIRES`. |
| `sdkconfig`, `sdkconfig.defaults` | Removed `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`. Partitions **unchanged**. |

### 12.2 What this closes

**Closed:** K1, K3 (RCE via OTA), W2 (rollback), W5 (OTA path bugs), S5 (dead API field),
N8 (no version in UI). Partially K4 — OTA can no longer be triggered while driving.

**Still open (consciously):** K2 (no bus bypass), K4 (spoofing ON after boot, no interlocks),
W1 (no exit from `bridge_halted`), W3 (frame loss), W4 (`unexpected_tx` → halt), W6, S1–S10, N1–N7.

### 12.3 Verification

* Build `idf.py build`: **0 warnings and errors** for `main/*.c`; image `0xf2a60` B (972 KB),
  partition free 72 %.
* `build/config/sdkconfig.h`: no `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` (only
  `CONFIG_SOC_BOOTLOADER_ANTI_ROLLBACK_SUPPORTED`, i.e. a SoC definition).
* Linker map: no `handle_ota_post`, `bridge_web_ota_confirm_valid_app`, `set_ota_lock`, `g_ota_active`.
  `libapp_update.a` is still linked through `esp_partition` (IDF dependency), but **no firmware path
  writes flash**.
* CRC: implementation matches `hkg_can_fd_checksum`; the control vector was verified independently
  (Python) as `0x2E6A`.
* **Not tested on the CAN bus** — no hardware in that session.

### 12.4 How to flash

`idf.py flash` (**full**, not `app-flash` — the bootloader and configuration changed).
After boot: the log **must not** contain `CRC self-test FAILED`, and `/api/stats` should return the `fw` field.

### 12.5 Note for the future

The `ota_1` partition (3.5 MB) is now dead. If persistent logs come back — it is a ready-made place
(exactly the analysis from §2), without touching the application size.
