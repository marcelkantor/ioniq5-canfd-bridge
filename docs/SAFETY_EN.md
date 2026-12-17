# Safety layer — relay bypass (fail-safe)

*Status: design (schematic + board plan). Not yet implemented in firmware or hardware.*
*Schematic: [safety_schematic.svg](safety_schematic.svg) · Board plan: [safety_layout.svg](safety_layout.svg) · Polski: [BEZPIECZENSTWO.md](BEZPIECZENSTWO.md)*

## 1. Why

The bridge is a **series element** of the bus: the camera harness is cut into 4 wires
(`+12V`, `GND`, `CAN H`, `CAN L`) and goes through the board. Any firmware stop (reset, panic,
halt, power loss) cuts the bus → the camera reports "Check SCC system".

Goal: the **safe state is the original 4-wire harness**, not a cut bus.
Implementation: two small signal relays (K1, K2 — DPDT, 5 V) with **4 changeover contacts
(Form C, break-before-make)** that in the de-energized state join the car's `CAN H`/`CAN L`
with the camera and **disconnect both CAN Pal modules** from the bus (together with their
120 Ω terminations).

`+12V` and `GND` are **never switched** — the camera always has power, and the bridge is powered
from a `+12V` branch through the DC-DC 12 V→5 V.

## 2. State table

| state | coil K1/K2 | car CAN H/L ↔ camera | modules M1/M2 | 120 Ω termination |
|---|---|---|---|---|
| **bypass** (default, fault, reset, no power) | OFF | **joined** | **disconnected** | module terminators out of circuit; original car/camera 120 Ω remain |
| **bridge** (running) | ON | split | M1 to car side, M2 to camera side | each segment has its own 120 Ω (jumpers ON) |

## 3. Schematic

![Safety schematic](safety_schematic.svg)

### 3.1 Contacts K1/K2 (2 × DPDT)

Names: **A = X1 (car connector, top)**, **B = X2 (camera connector, bottom)**,
**M1 = CAN 1 Auto**, **M2 = CAN 2 ADAS**.

| contact | COM | NC — coil OFF (**bypass**) | NO — coil ON (**bridge**) |
|---|---|---|---|
| 1 (CAN H) — K1a | `CAR_H` (A) | `CAM_H` (B) | `M1_H` |
| 2 (CAN H) — K2a | `CAM_H` (B) | `CAR_H` (A) | `M2_H` |
| 3 (CAN L) — K1b | `CAR_L` (A) | `CAM_L` (B) | `M1_L` |
| 4 (CAN L) — K2b | `CAM_L` (B) | `CAR_L` (A) | `M2_L` |

Note: pairs 1–2 (CAN H) and 3–4 (CAN L) are cross-wired on purpose — in bypass each pair goes
COM→NC to the other side. In bridge, the pairs split to modules M1/M2.

### 3.2 Coil fail-safe chain

```
GPIO25 (D2) "bridge_en" ──[R1 1k]──┐ A
                                   ├──[U2 74LVC1G08]──Y──[R3 330]──G Q1 AO3400 ──► coils K1+K2 (5V) → GND
U1 TPS3823 /RESET (healthy=1) ─────┘ B
GPIO11 (D6) "WDI" ──► U1 WDI (toggles 5–10 Hz)
```

Equation: `coil ON  ⇔  bridge_en AND (watchdog OK)`.

| situation | what happens | bus state |
|---|---|---|
| no power | coil OFF (NC contacts) | bypass |
| ESP reset / panic | GPIO high-Z, R2 100 k → `bridge_en=0` | bypass |
| firmware hung (WDI stops toggling) | TPS3823 /RESET=0 → AND=0 | bypass |
| flashing (bootloader) | WDI not fed → /RESET=0 | bypass (safe) |
| firmware healthy + self-test OK | `bridge_en=1`, WDI fed | bridge |
| UI "BYPASS" | `bridge_en=0` | bypass |

* `bridge_en` has a **100 k pull-down** (R2) — default 0.
* MR of TPS3823 → 10 k to 3V3 (inactive); /RESET has a **10 k pull-up** to 3V3 (open-drain).
* LED1 + R5 (optional) lights in bridge mode (`Y` → LED → GND).
* **The watchdog does NOT drive ESP EN** — only the coil gate, so `idf.py flash` (ROM bootloader
  does not toggle WDI) does not repeatedly reset the ESP. Resetting a hung ESP stays with the
  internal WDTs (they work — `INT_WDT` observed).
* WDI is fed **from the health task** (not a timer ISR): when the system stalls, feeding stops too.

### 3.3 Power

* `+12V` of the car (X1) → **straight** to X2 (camera) — no relay, no PTC in the camera path.
* `+12V` branch → **PTC F1 0.5 A** → DC-DC `IN` → `EX` (+5 V) → XIAO `VBUS`, coils K1/K2, C3.
* `GND` common (X1, X2, DC-DC, XIAO, U1/U2, CAN modules) — fixed.
* `3V3` of the XIAO → `Vcc` of the CAN Pal modules (120 Ω jumpers ON) and `Vcc` of U1/U2 + pull-ups.

## 4. Firmware behaviour (to be implemented)

1. **Boot:** `GPIO25` (D2) = LOW (bypass, pull-down R2), `GPIO11` (D6) = WDI.
2. Init TWAI; check: both channels ACTIVE, traffic in both directions, no halt, `gaps=0`.
3. **Self-test OK** → `GPIO25 = HIGH` (coil ON → bridge).
4. **Health monitor** (loop): `bridge_halted`, BUS-OFF, no traffic > X s, growing `drop`, `gaps` > 0
   → `GPIO25 = LOW` (immediate bypass) + log entry/telemetry. Optionally `esp_restart()`.
   Stop TX of both channels before switching.
5. WDI (GPIO11) toggled by the health task as long as the system is healthy (5–10 Hz).
6. UI: **BYPASS** button (forces GPIO25 LOW until next restart), field `bypass` in `/api/stats`
   and in telemetry.

## 5. Bill of materials

| ref | part | notes |
|---|---|---|
| K1, K2 | **DPDT (2 Form C) relay, 5 V coil** | e.g. Omron G6K-2F-Y (SMD) / G6K-2P-Y (THT); coils in parallel ~40 mA |
| U1 | **TPS3823-33** (SOT-23-5) | 3V3 supervisor + watchdog; /RESET open-drain, WDI, MR |
| U2 | **74LVC1G08** (SOT-23-5) | single 2-input AND |
| Q1 | **AO3400A** (or 2N7002) | N-MOSFET, logic-level, SOT-23 |
| D1 | **1N4148** (or SS14) | coil flyback (cathode to +5 V) |
| R1 | 1 kΩ | bridge_en → AND A |
| R2 | 100 kΩ | bridge_en pull-down |
| R3 | 330 Ω | AND Y → Q1 gate |
| R4 | 100 kΩ | Q1 gate pull-down |
| R5 | 1 kΩ | LED1 (optional) |
| R6 | 10 kΩ | MR → 3V3 |
| R7 | 10 kΩ | /RESET pull-up → 3V3 |
| C1, C2 | 100 nF | U1 Vcc, U2 Vcc |
| C3 | 10 µF | 5 V at the coils |
| C4 | 100 nF | 3V3 |
| F1 | **PTC 0.5 A / 16–24 V** | DC-DC branch only |
| LED1 | 3 mm LED + R5 | bridge indicator (optional) |

## 6. Board plan 50×70 mm (2.54 mm grid, 19 × 27 holes)

![Board plan](safety_layout.svg)

| area | columns | rows | content |
|---|---|---|---|
| power | 1–8, 1–6 | | DC-DC 12V→5V (220 module) |
| PTC | 9–10, 1–2 | | F1 + 12 V branch |
| X1 (car) | 11–19, 1–4 | | 4-pin screw terminal: +12V, GND, CAN H, CAN L |
| CAN 1 Auto | 11–18, 6–13 | | 1051 module, 120 Ω jumper ON |
| CAN 2 ADAS | 11–18, 14–21 | | 1051 module, 120 Ω jumper ON |
| X2 (camera) | 11–19, 23–26 | | 4-pin screw terminal: CAN H, CAN L, GND, +12V |
| XIAO | 1–8, 8–16 | | ESP32-C5 |
| logic | 1–10, 17–22 | | U1 TPS3823, U2 74LVC1G08, Q1, D1, R1–R5, C1–C4, LED1 |
| K1, K2 | 1–5 / 6–10, 23–26 | | DPDT 5 V relays |

Dimensions are indicative — adapt to the actual modules. `+12V` and `GND` run down the right side
from X1 to X2; CAN H/L go from X1 through K1/K2 contacts to X2 and the modules.

## 7. Bench test (before the car)

- [ ] 120 Ω jumpers ON; ohmmeter CANH–CANL in bypass (coil OFF) → like the original harness (~60 Ω);
      in bridge (coil ON) — ~60 Ω per segment.
- [ ] Power: coil OFF after 12 V applied (bridge inactive, LED off).
- [ ] Firmware boots + self-test → coil ON (LED on). Reset/panic → coil OFF.
- [ ] Remove WDI feed → after ~1.6 s coil OFF.
- [ ] Remove 12 V → contacts return to bypass (NC).
- [ ] With an analyzer: count frame errors while switching bypass↔bridge.

## 8. Notes / risks

* Relay contacts in the CAN-FD 2 Mbit/s path — use **signal, low-capacitance relays** (small DPDT),
  not 10 A automotive relays.
* **Break-before-make** is required (standard Form C). During a state change there is a ~2–5 ms
  window when both the bypass and the modules are disconnected — acceptable (ECUs retransmit),
  but firmware should stop TX first.
* In bypass the CAN Pal modules are disconnected from the bus — their transceivers cannot affect
  traffic (neither 120 Ω nor a possible "stuck TX").
* Currently this is a **hardware design**; in firmware 2.8.0 pins D2/D6 are unused (free to use).
