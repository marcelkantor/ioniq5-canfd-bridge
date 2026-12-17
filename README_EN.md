# Ioniq 5 CAN-FD Bridge (ESP32-C5)

*Polski: [README.md](README.md) · Development summary: [ROZWOJ_EN.md](ROZWOJ_EN.md) · Audit: [AUDIT_EN.md](AUDIT_EN.md) · Camera spec: [docs/Hyundai_99211-GI010_CANFD_specification.md](docs/Hyundai_99211-GI010_CANFD_specification.md)*

A transparent dual-channel CAN-FD bridge built on a Seeed Studio XIAO ESP32-C5 for a Hyundai
Ioniq 5 (NE1, pre-facelift). It attempts to satisfy the LFA hands-on detection by modifying the
steering torque value in the MDPS frame (`0x0EA`), and implements an automatic RES+ press
(`0x1CF`) to resume driving in traffic.

> **Experimental — for research only, not for use on public roads. Use at your own risk.**
> This device modifies ADAS/steering traffic on the vehicle CAN bus.

---

## What it does

The bridge sits in the vehicle CAN-FD bus (between the MFC camera and the rest of the car).
It relays frames in both directions and additionally:

* **modifies the steering torque** in the `0x0EA` (MDPS) frame so the LFA camera sees
  "hands on the wheel" (torque spoofing),
* **injects RES+ into `0x1CF`** (CRUISE_BUTTONS) when, after a stop, the car ahead starts moving —
  the car resumes without pressing the steering-wheel button,
* exposes a **web UI** over Wi-Fi (2.4 GHz AP) for tuning and monitoring,
* records **1 Hz telemetry** in RAM (600 samples ≈ 10 min) with CSV export.

Development history, data-analysis findings and open topics: **[ROZWOJ_EN.md](ROZWOJ_EN.md)** ·
initial audit report: **[AUDIT_EN.md](AUDIT_EN.md)** ·
MFC camera specification: **[docs/Hyundai_99211-GI010_CANFD_specification.md](docs/Hyundai_99211-GI010_CANFD_specification.md)**.

## Hardware

* **Seeed Studio XIAO ESP32-C5** (ESP32-C5, RISC-V @ 240 MHz, 8 MB flash, 8 MB PSRAM, Wi-Fi 6),
* 2 × CAN-FD transceiver module **CAN Pal (1051)** — one per bus channel.

| function | XIAO GPIO | board pin |
|---|---|---|
| CAN1 TX / RX | 1 / 0 | D0 / D1 |
| CAN2 TX / RX | 23 / 24 | D4 / D5 |
| USER_LED | 27 | onboard |
| USB | 13 / 14 | Type-C |
| JTAG | 2–5 | pads (do not use) |

Notes: the **U.FL** connector (external antenna) should be plugged in. The board has a LiPo
charger (SGM40567) — **do not power it through the 3V3_OUT pin** (it is an output). When powered
from 12 V via USB, use a good 5 V source (the ESP draws ~350 mA peaks).

## Wiring diagram

Static image: [docs/wiring.svg](docs/wiring.svg) (SVG) / [docs/wiring.png](docs/wiring.png) (PNG).
**Interactive** version (click a net/wire to highlight): [docs/schemat.html](docs/schemat.html) —
open it locally in a browser or via GitHub Pages:
`https://marcelkantor.github.io/ioniq5-canfd-bridge/schemat.html`.

![Wiring diagram](docs/wiring.svg)

| connection | details |
|---|---|
| 12 V power | **+12 V** (car) → **IN** of the DC-DC 12 V→5 V module **and** to the top screw terminal ("Auto" bus) and the bottom one (+12 V to the ADAS camera) |
| 5 V | **EX** output of the DC-DC → **VBUS (5 V)** of the XIAO |
| 3V3 | XIAO **3V3** → **Vcc of both CAN Pal modules** (1051) |
| ground | common GND: car GND, DC-DC, **XIAO GND**, both CAN modules, both screw terminals |
| **CAN1** ("Auto") | **TX ← D0 (GPIO1)**, **RX → D1 (GPIO0)** |
| **CAN2** ("ADAS") | **TX ← D4 (GPIO23)**, **RX → D5 (GPIO24)** |
| buses | CAN H / CAN L → top terminal (Auto) and bottom terminal (ADAS camera), **120 Ω** termination on each module (SLNT) |

```
 +12V ──┬─► DC-DC 12V→5V ──► 5V ──► XIAO VBUS (5V)
 (car)  └─► top terminal (Auto) and bottom (ADAS) +12V
 XIAO 3V3 ──► Vcc of CAN1 and CAN2
 GND (car) ──┬── XIAO GND ──┬── CAN1 GND
             └── DC-DC GND  └── CAN2 GND

 XIAO ESP32-C5          CAN1 (Auto)               CAN2 (ADAS)
   D0 (GPIO1) ── TX ──► TX                            TX ◄── D4 (GPIO23)
   D1 (GPIO0) ◄── RX ── RX                            RX ──► D5 (GPIO24)
```

## Safety (design) — relay bypass

Fail-safe layer: 2 × DPDT (4 changeover contacts) join the car CAN H/L with the camera and
disconnect the CAN Pal modules when the bridge is dead; the coil is driven by `bridge_en` AND a
watchdog (TPS3823). Description, schematic and 50×70 mm board plan:
**[docs/SAFETY_EN.md](docs/SAFETY_EN.md)**.

## Features (version 2.8.0)

### Torque spoofing (`0x0EA`, MDPS)

* modes:
  * `add` (0) — adds a fixed amount while the gate is open (|delta| ≤ deadband),
  * `floor+` (1) — lifts the value to +target (historical; produces a large jump for large
    negative torque),
  * **`floor±` (2, default)** — lifts |value| to target keeping the sign; leaves large deviations
    untouched.
* defaults: **add 180**, **deadband 150**; ramp 10 units/frame.
* zero calibration at boot (256 frames, spread ≤ 24, clamp 4096 ± 32).
* in `floor*` modes the gate is: `|raw − 4095| ≥ deadband` → pass through untouched.
* CRC: HKG CAN-FD (CRC-16/XMODEM init `0x0000` + length-dependent XOR, `0x819D` for 24 B);
  variant confirmed by a probe: 200/200 on real frames.

### Auto-RES+ (`0x1CF`, CRUISE_BUTTONS)

* trigger: `standstill` + ACC active (`acc_mode==1`) + lead present (`obj_sta != 0`, distance
  > 2 m) + `obj_rel > +0.4 m/s` (lead started moving) + fresh SCC data (< 300 ms) + standstill ≥ 3 s,
* **one press per stop** (further presses raise the set speed),
* modes: `auto=0` off, `auto=1` proposal (display only), `auto=2` active,
* injection: byte 2 `(data & 0xF8) | 0x01`; the `0x1CF` checksum is not validated by the receiver,
  so it is left as-is (the probe found no known algorithm).

### Web UI / API

Connect to the bridge AP:

* SSID: `IONIQ5_CANFD`, password: `ioniq5_bridge`
* address: `http://192.168.4.1`

Cards: MDPS (ON/OFF, RES test, tuning, mode, Apply, Calibrate zero), Firmware, Telemetry
(MARKER, Download CSV, auto RES+), Status (JSON), CAN1/CAN2 logs.

Endpoints: `/api/stats` (GET), `/api/mdps` (POST: `enabled`, `recal`, `crc`, `mode`, `auto`,
`add`, `deadband`, `timeout`, `pulse`, `rearm`, `defaults`), `/api/res` (POST), `/api/mark` (POST),
`/api/telemetry.csv` (GET), `/api/log?ch=1|2` (GET), `/api/log/clear?ch=` (POST).

> Note: the UI has no authentication — anyone within AP range can control the bridge.

## Building

ESP-IDF **v6.0**, target `esp32c5`.

```powershell
$env:IDF_PATH = "C:\Espressif\v6.0\esp-idf"
$env:IDF_TOOLS_PATH = "C:\Espressif\tools"
$env:IDF_PYTHON_ENV_PATH = "C:\Espressif\tools\python\v6.0\venv"
$env:ESP_IDF_VERSION = "6.0.0"
$env:PATH += ";C:\Espressif\tools\riscv32-esp-elf\esp-15.2.0_20251204\riscv32-esp-elf\bin;C:\Espressif\tools\ninja\1.12.1;C:\Espressif\tools\cmake\4.0.3\bin;C:\Espressif\tools\ccache\4.12.1;C:\Espressif\tools\python\v6.0\venv\Scripts"
idf.py build
idf.py app-flash -p COMx
```

`sdkconfig.defaults` contains the required settings (8 MB flash, PSRAM, LWIP_MAX_SOCKETS=16,
HTTPD_MAX_REQ_HDR_LEN=2048, TWAI ISR in IRAM). `sdkconfig` is generated — not in the repo.

Partitions (`partitions.csv`): `nvs 0x9000/0x6000`, `otadata 0xF000/0x2000`,
`ota_0 0x20000/0x360000`, `ota_1 0x380000/0x360000` (unused; OTA removed).

## Repository structure

```
main/
  main.c                 CAN-FD bridge (2× TWAI), ISR, queues, snapshot, auto-RES
  bridge_web_ota.c/.h    Wi-Fi AP, httpd, UI, CAN logs in RAM, 1 Hz telemetry, NVS
  hyundai_canfd_mdps.c/.h torque spoofing logic: calibration, gate, modes, ramp, CRC
  CMakeLists.txt
CMakeLists.txt
partitions.csv
sdkconfig.defaults
hyundai_canfd.dbc        DBC (source: opendbc, MIT)
AUDYT.md / AUDIT_EN.md          initial audit report
ROZWOJ.md / ROZWOJ_EN.md        development summary
docs/                    MFC 99211-GI010 camera specification (reverse engineering)
```

## License / sources

* Code: MIT license (see [LICENSE](LICENSE)).
* `hyundai_canfd.dbc` comes from the [commaai/opendbc](https://github.com/commaai/opendbc)
  project (MIT license) — DBC files and signal knowledge are community reverse engineering.
* `Hyundai_99211-GI010_CANFD_specyfikacja.md` is a compilation of information from public
  openpilot/opendbc community sources, not vendor documentation.

## Warning / Disclaimer

**Experimental project, for research and testing outside public traffic only.** It modifies
vehicle CAN bus frames (ADAS/steering system). Incorrect values, checksum/counter errors or
overwriting `0x1A0`/`0x0EA` frames can cause MDPS/ADAS faults and DTCs and, in extreme cases,
affect the vehicle behaviour. Use on public roads may violate regulations (e.g. UN R79/R152),
insurance conditions and national law. The author accepts no liability for any damages or legal
consequences. Use at your own risk.
