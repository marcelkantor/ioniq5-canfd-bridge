# Ioniq 5 — CAN-FD bridge on ESP32-C5: development summary

*Polski: [ROZWOJ.md](ROZWOJ.md) · Readme: [README_EN.md](README_EN.md) · Audit: [AUDIT_EN.md](AUDIT_EN.md)*

**As of:** 2026-12-16
**Stable version:** **2.8.0** (after the rollback from 2.7.x)
**Project directory:** `C:\Users\marce\Downloads\ioniq5\esp32\v2.3open`
**Audit report:** `AUDIT_EN.md` (2026-12-05)
**Camera specification:** `docs/Hyundai_99211-GI010_CANFD_specification.md`

---

## 0. TL;DR

The ESP32-C5 bridge works as a transparent repeater of two CAN-FD buses and **modifies the
`0x0EA` (MDPS) frame** so the camera sees "hands on the wheel". It also **injects RES+**
into `0x1CF` (CRUISE_BUTTONS) so the car resumes when the lead vehicle starts moving.

Working (state 2026-12-16, 2.8.0):

* torque spoofing — mode `floor±`, add 180, deadband 150, no baseline drift,
* auto-RES+ — one press per stop, triggered by `obj_rel > 168`,
* 1 Hz RAM telemetry (600 samples ≈ 10 min) + CSV export,
* zero resets, zero gaps in the MDPS stream (`gaps=0`), zero dropped frames while driving.

**Lesson learned:** the only serious regressions (bridge resets → "Check SCC system") came from
**writing telemetry to flash**. That is why the flash log was removed and 2.8.0 is a return to
the proven baseline.

---

## 1. Goal and context

* **Car:** Hyundai Ioniq 5 (NE1) pre-facelift, 2021+ (MFC 99211-GI010, "LFA steering" variant:
  the camera does SCC and LFA, no ADAS ECU).
* **Problem 1:** with LFA active, instead of holding the wheel, a "Hold hands on the wheel"
  message appears. Solution: fake torque (MDPS_StrTqSnsrVal in `0x0EA`) — spoofing.
* **Problem 2:** after a longer stop the car does not resume by itself — RES+ must be pressed.
  Solution: inject `CRUISE_BUTTONS = 1` into `0x1CF`.
* **Platform:** Seeed XIAO ESP32-C5 (RISC-V 240 MHz, 8 MB flash, 8 MB PSRAM, Wi-Fi 6 dual-band),
  ESP-IDF v6.0, target `esp32c5`, FreeRTOS 1 kHz.

### Pins (XIAO ESP32-C5)

| function | GPIO | board pin |
|---|---|---|
| CAN1 TX / RX | 1 / 0 | D0 / D1 |
| CAN2 TX / RX | 23 / 24 | D4 / D5 |
| USER_LED | 27 | onboard yellow LED |
| USB | 13 / 14 | Type-C |
| JTAG | 2–5 | pads on the back — **do not use** |
| BOOT | 28 | strapping |

8 MB PSRAM is used for CAN logs (`heap_caps_malloc(..., MALLOC_CAP_SPIRAM)`).

Wiring diagram (DC-DC 12V→5V, 1051 "CAN Pal" modules, 120 Ω termination): [`docs/wiring.svg`](docs/wiring.svg) /
[`docs/wiring.png`](docs/wiring.png), interactive version: [`docs/schemat.html`](docs/schemat.html) —
description in [README_EN.md](README_EN.md#wiring-diagram).

**Antenna:** the board has a **U.FL** connector (external antenna included). Empty/loose connector
= weak AP = "browser loses connection" regardless of resets. Worth checking.

**Power:** the board has a LiPo charger SGM40567 and a 3.7 V battery connector. **Do not power
through the 3V3_OUT pin** (it has reverse-current protection, it is an output). When powered from
12 V → USB check the supply capability (the ESP draws ~350 mA peak with Wi-Fi) — `POWERON` resets
were seen in the logs.

---

## 2. CAN protocol — what is in the frames

DBC file: `hyundai_canfd.dbc` (in the project directory, copied from opendbc).

| ID | name | DLC | notes |
|---|---|---|---|
| `0x0EA` | MDPS | 24 B | `MDPS_StrTqSnsrVal` — steering torque (phys. >0 = left); **this is what we modify** |
| `0x1A0` | SCC_CONTROL | 32 B | `AccMode` (byte 8 bits 4-6), `CRUISE_STANDSTILL` (byte 9 bit 4), object distance/rel/speed |
| `0x1CF` | CRUISE_BUTTONS | 8 B | `CRUISE_BUTTONS` = byte 2, bits 0-2; `ADAPTIVE_CRUISE_MAIN_BTN` = bit 3 (do not clear) |
| `0x1AA` | CRUISE_BUTTONS_ALT | 16 B | second button variant; FD checksum; 50 Hz here |
| `0x0A0` | WHEEL_SPEEDS | 24 B | `WHL_SpdFLVal` = byte 8, 14 bit, 0.03125 km/h (decoded in 2.7.x, removed in 2.8.0) |
| `0x0CB` | LFA_ALT | 24 B | `ADAS_ActvACISta` = byte 3 low nibble (2/3 = ACTIVE) — **not present on this car** |
| `0x12A` | LFA | 16 B | used in the HDA1 variant (ours) |

### HKG CAN-FD checksum (for 16/24/32 B, **verified: 185/185 frames**)

CRC-16/XMODEM (poly `0x1021`), **init `0x0000`**, over bytes 2…end, then the address (LSB, MSB),
finally length-dependent XOR: `8B→0x5F29`, `16B→0x041D`, `24B→0x819D`, `32B→0x9F5B`.
For `0x0EA` (24 B) → XOR `0x819D`. Code: `crc_core()` in `hyundai_canfd_mdps.c`.

**`0x1CF`:** checksum in byte 0, counter in high nibble of byte 1; its algorithm **is not known**
(probe of 8 candidates: 0/200). It does not matter: **the camera does not validate this checksum**
— proof: the RES button injected with a stale checksum resumes driving. Hence the frame goes out
with the original checksum.

**`0x1AA`:** the FD checksum matches **200/200** (same algorithm as `0x0EA`, len 16 → `0x041D`).

---

## 3. Firmware architecture (2.8.0)

```
main/
├── main.c               # bridge: 2× TWAI, ISR, queues, snapshot, CAN tasks, auto-RES
├── bridge_web_ota.c     # Wi-Fi AP, httpd, UI, CAN logs in RAM, 1 Hz telemetry, NVS settings
├── bridge_web_ota.h
├── hyundai_canfd_mdps.c # spoofing logic: calibration, gate, ramp, CRC, probe
├── hyundai_canfd_mdps.h
└── CMakeLists.txt
```

* **Bridge:** `channels[2]`, queues of 128 frames, workers prio 18 (`CAN1_TX`/`CAN2_TX`).
  `on_rx` (ISR, IRAM) → `xQueueSendFromISR` → worker → `twai_node_transmit`.
  `0x0EA` frames must not be lost — when the queue is full, the oldest one is evicted (rescuing).
* **Spoof:** `hyundai_mdps_process_to_camera()` called from the worker for `0x0EA` frames;
  structure: calibration → gate → mode → ramp → write 16-bit `raw+applied` and CRC.
* **Auto-RES:** `auto_resume_check()` called from the worker on each `0x1A0` frame (50 Hz).
  `bridge_web_request_res()` arms for 400 ms; `bridge_btn_try_res()` in the TX path for `0x1CF`
  modifies byte 2 (mask 0xF8 | 0x01).
* **Telemetry:** `telem_task` 1 Hz → `telem_append()` → ring `g_telem[600]` in RAM.
* **NVS (namespace `mdps`, version `ver=2`):** add, deadband, timeout, pulse, rearm, mode, auto.
  After changing `NVS_TUNE_VER` old entries are ignored and code defaults apply.
* **HTTP API:** `/api/stats`, `/api/mdps` (POST: enabled, recal, crc, mode, auto, add, deadband,
  timeout, pulse, rearm, defaults), `/api/res`, `/api/mark`, `/api/telemetry.csv`,
  `/api/log?ch=`, `/api/log/clear`.

**Defaults (2.8.0):** mode `floor±` (2), add **180**, deadband **150**, timeout 5000,
pulse 1500, rearm 5000, `auto=1` (proposal). **For driving with auto-RES+ set `auto=2`.**

**UI:** `http://192.168.4.1` — AP `IONIQ5_CANFD`, password `ioniq5_bridge` (in `main.c`).
Cards: MDPS (ON/OFF/RES test, settings, mode, Apply, Calibrate zero), Firmware (version),
Telemetry (MARKER, Download CSV, auto RES+), Status (JSON), CAN1/CAN2 logs.
No authentication — anyone within AP range can control the bridge.

---

## 4. Version history

| version | date | what |
|---|---|---|
| 2.3open | 2026-12-05 | audit baseline (CRC init 0xFFFF, OTA, no web tweaks) |
| — | 12-05 | **CRC fixed** to init 0 + XOR; probe 200/200; OTA removed |
| 2.4.0 | 12-09 | versioning in CMakeLists, `PROJECT_VER`; NVS `ver=2`; 270 limit; `gaps`; `scc_age`; RES injection |
| 2.5.0 | 12-09 | auto-RES: trigger "lead starts moving" (instead of countdown); one press per stop |
| 2.5.1 | 12-09 | auto switch in UI + NVS persistence |
| 2.5.2 | 12-09 | responsiveness: 50 Hz evaluation (on SCC frame), threshold 168, 2-sample confirm |
| 2.5.3 | 12-10 | (buggy) RES gated until checksum known — **bug: modification before the gate** |
| 2.6.0 | 12-10 | RES unblocked; counter fix (`res`), `blk` counts real non-sends; `j.mode` fix |
| 2.6.1 | 12-11 | baseline drift fixed (adaptation only in `add` mode); CSV: `mode`, `blk` |
| 2.7.0 | 12-14 | big experimental batch: speed `0x0A0`, LFA `0x0CB`, flash telemetry (`ota_1`, NVS), checksum probe, per-ID drops, reset reason |
| 2.7.1 | 12-15 | IRAM on ISR-called functions, `TELEM` stack 6 KB |
| 2.7.2 | 12-15 | NVS save moved to separate `FLLOG` task 8 KB, sector align, `rr` column (reset reason) |
| 2.7.3 | 12-15 | flash log switch in UI |
| **2.8.0** | 12-16 | **rollback**: flash log, speed, LFA, checksum probe, per-ID drops, reset reason removed — return to the proven baseline |

---

## 5. Key findings from data (lessons)

### 5.1 Spoofing

* **Camera zero = 4095**, real car rest signal is 4062–4110 (drift). Effective torque seen by
  the camera = `(raw + applied) − 4095`.
* **What did not work:**
  * `add` with gate 50: on a gentle curve, real torque 60–120 closes the gate → the message returns.
  * Zero calibration could learn 4010/4098 instead of ~4096 → gate permanently closed.
  * `add=250` sits on the "driver overrides" threshold (250) → lane wandering.
* **Modes:**
  * `add` (0) — always adds, only when the gate is open (|delta| ≤ deadband).
  * `floor+` (1) — lifts to +target; for a right turn (d<0) it wrongly added to +250 (jump +682) — **rejected**.
  * `floor±` (2) — lifts **|value|** to target keeping the sign, leaves large deviations alone.
    `|applied| ≤ target` always. **This is the target mode.**
* **Gate in floor modes:** `|raw − 4095| ≥ deadband` → pass through untouched (camera sees the truth).
  Recommended: add 180, deadband 150. Best by subjective assessment (SPOOF ~64–73 % of time).
* **Baseline drift:** `+1/s` adaptation towards raw drifted 20–60 units per drive.
  Fixed in 2.6.1: adaptation **only in `add` mode**.
* **Lane wandering** — unresolved. Felt in `floor+` and `floor±` (opposite signs), so probably not
  caused by the sign. To test: the same road with spoofing **OFF**.

### 5.2 Auto-RES+

* **One RES press arms the system for ~2–3 s**; a further press **raises the set speed** —
  therefore RES must never be repeated (2.5.2 bug: dosing every 1.5 s → "Check SCC system").
* **The time-based trigger was useless**: `CRUISE_STANDSTILL` from the camera appears ~3 s after
  the stop, exactly when the message pops up. Hence the trigger is
  **`obj_rel_dm_s > 168`** (lead started moving) with `standstill`, ACC active, lead > 2 m,
  data < 300 ms and standstill ≥ 3 s.
* **2-sample confirmation** (50 Hz = 40 ms) protects from noise; `rel` at rest ~164.
* **One press per stop**; the counter resets when `standstill → 0`.
* **2.5.3 bug:** `data[2]` was modified **before** the gate check and `return false` did not undo
  the change — the frame went out despite "blocked", `res` did not increment. Fixed in 2.6.0
  (order: check → modify → compute checksum (if known) → `res++` → send).
* **`0x1CF` checksum is not validated** — confirmed by the working UI button. No need to know it.
* **Real proof:** `res=1` + the car moved in the same second the lead departed
  (e.g. telemetry (24): t=436 RES, t=437 standstill=0).

### 5.3 Stream and resets

* **`gaps`** = `0x0EA` counter discontinuities (camera sees them as a lost frame). In stable
  drives **0**.
* `0x0EA` protection: when the queue is full the oldest frame is evicted and MDPS enters.
  `fail_retry_cnt=10`.
* **`drop`** almost always grows during **CSV download** (Wi-Fi/httpd) — not while driving.
* **INT_WDT (interrupt watchdog, 300 ms):** cause of the 2.7.x regression. Long flash sector
  erase (`esp_partition_erase_range` in the ring, NVS commit) disables interrupts for > 300 ms.
  Symptom: resets at multiples of 30 s (NVS save every 30 s) / 64 s (sector erase).
  Nothing helped: IRAM on ISR functions, bigger stack, separate NVS task. **The flash write itself
  is the culprit.**
* **`POWERON` (rr=1)** in logs — power loss (separate issue: charger/5 V/battery).
* **`USB` (rr=11)** — reset by the USB peripheral (cable connection).
* **Camera:** `lfa_age` ~70 s — `0x0CB` does not arrive on this car (HDA1 variant, `0x12A`).
  `lfa_only` will never work — do not use.

---

## 6. What was removed and why

| feature (version) | reason |
|---|---|
| flash telemetry `ota_1` + NVS (2.7.0) | **INT_WDT → bridge resets → SCC fault** |
| speed decode `0x0A0`, `vmax`, speed condition in auto-RES (2.7.0) | unnecessary, unverified; auto-RES relies on `standstill` anyway |
| LFA `0x0CB`, `lfa_only` (2.7.0) | signal not present on this car |
| reset reason + boot counter in NVS (2.7.0) | NVS write at boot; unnecessary |
| per-ID drops, stream watchdog (2.7.0) | diagnostics, not needed in the baseline |
| checksum probe 0x1CF/0x1AA "sum + constant" (2.7.0) | no result; 0x1CF is not validated anyway |
| *flash log* switch / *Pobierz CSV flash* button (2.7.2/2.7.3) | together with flash telemetry |
| **OTA** | removed already in 2.4 (security; update only via USB/UART) |

Outside the code (2.8.0): old NVS keys `fllog`, `vmax`, `lfao` remain but nothing reads them.
They can be ignored.

---

## 7. Open topics / next steps

1. **Lane wandering** — a drive with spoofing **OFF** on the same road; then `add` vs `floor±`.
   If OFF also wanders → it is the car's LFA, not the bridge.
2. **Flash telemetry — only with safe writes:**
   possible directions: batch writes only when stopped/ignition off, a PSRAM buffer flushed rarely,
   or no NVS position save (only losing precision). Beware of INT_WDT from sector erases.
3. **LFA state from `0x12A`** (HDA1) — if `lfa_only` is ever wanted.
4. **`0x1CF` vs `0x1AA`** — the DBC (opendbc) uses `CRUISE_BUTTONS_ALT` (0x1AA) for buttons, while
   our injection into `0x1CF` works. To be determined whether the camera reads both.
5. **UI authentication** — today anyone within AP range can enable spoofing / send RES.
6. **`pulses`** ("Impulses") in `floor±` mode counts irregularly (depends on the gate path) — cosmetic.
7. **Power and U.FL antenna** — check if "POWERON"/Wi-Fi loss comes back.

---

## 8. Build and flash environment

```powershell
$env:IDF_PATH = "C:\Espressif\v6.0\esp-idf"
$env:IDF_TOOLS_PATH = "C:\Espressif\tools"
$env:IDF_PYTHON_ENV_PATH = "C:\Espressif\tools\python\v6.0\venv"
$env:ESP_IDF_VERSION = "6.0.0"
$env:PATH += ";C:\Espressif\tools\riscv32-esp-elf\esp-15.2.0_20251204\riscv32-esp-elf\bin;C:\Espressif\tools\ninja\1.12.1;C:\Espressif\tools\cmake\4.0.3\bin;C:\Espressif\tools\ccache\4.12.1;C:\Espressif\tools\python\v6.0\venv\Scripts"
Set-Location "C:\Users\marce\Downloads\ioniq5\esp32\v2.3open"
& "C:\Espressif\tools\python\v6.0\venv\Scripts\python.exe" "C:\Espressif\v6.0\esp-idf\tools\idf.py" build
```

* Flashing: `idf.py app-flash` (COM port). Partition table: `nvs 0x9000/0x6000`,
  `otadata 0xF000/0x2000`, `ota_0 0x20000/0x360000`, `ota_1 0x380000/0x360000` (unused).
* `sdkconfig`: `CONFIG_ESPTOOLPY_FLASHSIZE_8MB`, `SPIRAM`, `LWIP_MAX_SOCKETS=16`,
  `HTTPD_MAX_REQ_HDR_LEN=2048`, `FREERTOS_HZ=1000`, `TWAI_ISR_IN_IRAM=y`, OTA rollback removed.
* `idf.py build` sometimes exits 1 because of `ESP_ROM_ELF_DIR` (gdbinit) **after** a successful
  link — a repeated (no-op) build exits 0.

---

## 9. Data collection protocol

* **1 Hz telemetry** — a 600-sample ring (10 min) in RAM. After an event download the CSV within
  10 minutes (`Pobierz CSV`), otherwise the ring overwrites it.
* **CSV columns (2.8.0):**
  `t_s, gate, flags, raw, base, delta, applied, pulses, standstill, acc_mode, obj_sta,
  obj_dist_dm, obj_rel_dm_s, can1_rx, can2_drop, can2_txfail, mdps_gaps, res, mode, blk`
  * `gate`: 0=DISABLED 1=CALIBRATING 2=HANDS_ON 3=WAITING 4=SPOOFING
  * `flags`: bit0=marker (ZNACZNIK), bit1=halted, bit2=enabled, bit3=auto
  * `obj_rel`: raw 0.1 m/s with −164 offset (164 = 0.0; 168 = +0.4 m/s)
  * `standstill` from `0x1A0`; `mode` = mode (0 add, 1 floor+, 2 floor±); `blk` = armings without a frame
* **`ZNACZNIK`** (button) adds a row with flag bit0 — mark interesting moments.
* **UI snapshot** — MHT (page save) contains the full `/api/stats` JSON (including drop counters,
  `reset_name`, `boots`, `btn`).
* **Verifying "did the bridge reset"** — in the CSV `t_s` grows monotonically (in the RAM ring a
  restart shows as t_s jumping backwards; since 2.8.0 there is no `rr` column, so rely on t_s).
* Analysis: columns 3–6 bytes; typical patterns — look for `rel > 168` with `standstill=0` (departure),
  `gaps` > 0 (counter gaps), `drop` during driving (not while downloading).

---

## 10. Files and data (where to find what)

| what | where |
|---|---|
| firmware | `…\v2.3open\build\ioniq5_canfd_bridge.bin` |
| sources | `…\v2.3open\main\*.c`, `*.h` |
| DBC | `…\v2.3open\hyundai_canfd.dbc` |
| audit | `…\v2.3open\AUDIT_EN.md` |
| camera specification | `…\v2.3open\docs\Hyundai_99211-GI010_CANFD_specification.md` |
| telemetry logs | `C:\Users\marce\Downloads\Mobile Devices\telemetry*.csv` |
| UI snapshots | `…\Mobile Devices\IONIQ 5 CAN-FD Bridge (*).mht` |

---

## 11. General conclusions (remember)

* Never mix **measurement** with **action**: a counter that does not reflect the actual transmission
  (2.5.3) can mislead for days.
* On a bridge that runs while driving — **no flash writes**; long erase blocks interrupts and resets
  the ESP (INT_WDT).
* Time-based `standstill` triggers lag by ~3 s; events (lead departing) are better.
* RES+ is **one** press; repeats change the set speed.
* Changing defaults in code requires NVS versioning, otherwise a device with stored values will
  never see them.
* Every version = a new number (`PROJECT_VER`) in the UI and in the boot log.
