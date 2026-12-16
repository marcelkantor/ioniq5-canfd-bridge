# Hyundai 99211-GI010 (MFC / FR_CMR) — CAN FD communication specification

*Polski: [Hyundai_99211-GI010_CANFD_specyfikacja.md](Hyundai_99211-GI010_CANFD_specyfikacja.md)*

> Module: **Front View Camera / Multi-Function Camera (MFC)**, Hyundai **`FR_CMR`** system
> Part number: **99211-GI010** (superseded by 99211-GI020 in MY2024)
> Car: Hyundai Ioniq 5 (NE1) 2021–2024 (also Kia EV6/GV60 — same CAN FD architecture)
> Supplier: **HL Klemove** (formerly Mando Mobility Solutions) — logo on the module label
> Bus: **CAN FD**, 11-bit IDs
> Diagnostic address: **0x7C4** (requests) / **0x7CC** (responses)
> Sample camera identifier (UDS 0x22 F100):
> `NE1 MFC AT EUR LHD 1.00 1.02 99211-GI010 211206`

Compiled 2026-12-14 from public openpilot/opendbc community sources
(reverse engineering, **not** official Hyundai documentation).

---

## 1. Sources

- DBC: `hyundai_canfd.dbc` — https://github.com/commaai/opendbc/blob/master/opendbc/dbc/generator/hyundai/hyundai_canfd.dbc
- Common DBC: `_hyundai_canfd_common.dbc` — https://github.com/commaai/opendbc/blob/master/opendbc/dbc/generator/hyundai/_hyundai_canfd_common.dbc
- Code: `hyundaicanfd.py` — https://github.com/commaai/opendbc/blob/master/opendbc/car/hyundai/hyundaicanfd.py
- Code: `carstate.py` — https://github.com/commaai/opendbc/blob/master/opendbc/car/hyundai/carstate.py
- Code: `interface.py` — https://github.com/commaai/opendbc/blob/master/opendbc/car/hyundai/interface.py
- Code: `values.py` — https://github.com/commaai/opendbc/blob/master/opendbc/car/hyundai/values.py
- Safety: `hyundai_canfd.h` — https://github.com/commaai/opendbc/blob/master/opendbc/safety/modes/hyundai_canfd.h
- UDS: `uds.py` — https://github.com/commaai/opendbc/blob/master/opendbc/car/uds.py
- Ioniq 5 fingerprint: https://github.com/commaai/openpilot/issues/33636
- HMG CAN FD architecture description (tuning.wales): https://tuning.wales/wiki/a/hyundai-kia-and-genesis-can-bus-systems-and-can-ids
- sunnypilot thread on CAN FD capture (ESCC): https://community.sunnypilot.ai/t/escc-for-can-fd/390/1

---

## 2. Topology and physical layer

- **CAN FD** (ISO 11898-1), 11-bit IDs, frames **8 / 16 / 24 / 32 B**.
- Three segments (openpilot naming):
  - **E-CAN** – powertrain/vehicle (openpilot: bus 0, for "LKA steering" cars bus 1),
  - **A-CAN** – ADAS/steering (openpilot: bus 1 / 0),
  - **CAM** – camera segment (openpilot: `Bus.cam`, bus 2).
- The camera sits on **CAM** and in the HDA2 variant also transmits on **A-CAN**.
- Speed: typically **500 kbit/s (arbitration) / 2 Mbit/s (data)** — to be confirmed with an adapter.
- ADAS/chassis frames have **CRC in bytes 0–1** and **counter in byte 2** (see section 6).

### Ioniq 5 variants (important!)

openpilot distinguishes them dynamically by the presence of `0x50` / `0x110` on the CAM bus (`interface.py`):

- **No 0x50/0x110** → "LFA steering" + **camera SCC**: the camera sends `LFA` (0x12A),
  `SCC_CONTROL` (0x1A0) and `LFAHDA_CLUSTER` (0x1E0); there is no ADAS Driving ECU.
- **0x50/0x110 present** → "LKA steering" (HDA2, ADAS ECU `0x730` exists): the camera sends
  `LKAS`/`LKAS_ALT` (0x50/0x110) and lane lines (`0x2A4`/`0x362`), and `ADAS_DRV` sends `LFA`
  (0x12A) to MDPS and `SCC_CONTROL` (0x1A0).

---

## 3. Frames sent by the camera (core — sender FR_CMR)

| ID hex | dec | Name | DLC | Cycle | Content |
|---|---|---|---|---|---|
| **0x11A** | 282 | `FR_CMR_01_10ms` | 16 B | 10 ms | HBA (auto high beam), FCA equip (`FCA_Equip_MFC`), DAW (driver attention), `FR_CMR_SCCEquipSta`, `FR_CMR_ReqADASMapMsgVal`, `FR_CMR_SwVer1Val/SwVer2Val` |
| **0x1FA** | 506 | `FR_CMR_02_100ms` | 32 B | 100 ms | **ISLW/ISLA** — traffic sign / speed limit recognition; offset, auto, country, additional signs, school zone, popup, ice |
| **0x1B5** | 437 | `FR_CMR_03_50ms` | 32 B | 50 ms | Lane geometry (left/right: quality, position, angle, curvature, curvature derivative) + `ID_CIPV`, `Relative_Velocity`, `Longitudinal_Distance` |
| **0x2BA** | 698 | `FR_CMR_04_40ms` | 32 B | 40 ms | IFS: status, number of vehicles (0–10), light intensity, angles and distances to 10 objects |

Selected signals:

```
FR_CMR_01 (0x11A):
  HBA_SysOptSta 24|2, HBA_SysSta 26|3, HBA_IndLmpReq 29|2
  iHBAref_VehLft/Ctr/RtSta 31|2, 33|2, 35|2; iHBAref_ILLAmbtSta 37|2
  FCA_Equip_MFC 39|3; FCAref_FusSta 45|3
  DAW_LVDA_PUDis 48|2; DAW_LVDA_OptUsmSta 50|2; DAW_OptUsmSta 52|3
  DAW_SysSta 55|4; DAW_WrnMsgSta 59|3; DAW_TimeRstReq 62|2; DAW_SnstvtyModRetVal 64|3
  FR_CMR_SCCEquipSta 85|2; FR_CMR_ReqADASMapMsgVal 96|16
  FR_CMR_SwVer1Val 112|4; FR_CMR_SwVer2Val 120|8

FR_CMR_02 (0x1FA):
  ISLW_OptUsmSta 24|2; ISLW_SysSta 26|2; ISLW_NoPassingInfoDis 28|3; ISLW_OvrlpSignDis 31|2
  ISLW_SpdCluMainDis 33|8; ISLW_SpdNaviMainDis 41|8
  ISLW_SubCondinfoSta1 49|4; ISLW_SubCondinfoSta2 53|4
  ISLW_SpdCluSubMainDis 64|8; ISLW_SpdCluDisSubCond1 72|8; ISLW_SpdCluDisSubCond2 80|8
  ISLW_SpdNaviSubMainDis 88|8; ISLW_SpdNaviDisSubCond1 96|8; ISLW_SpdNaviDisSubCond2 104|8
  ISLA_SpdwOffst 112|8; ISLA_SwIgnoreReq 120|2; ISLA_SpdChgReq 122|2; ISLA_SpdWrn 124|2
  ISLA_IcyWrn 126|2; ISLA_SymFlashMod 128|3; ISLA_Popup 131|3; ISLA_OptUsmSta 136|3
  ISLA_OffstUsmSta 139|3; ISLA_AutoUsmSta 142|2; ISLA_Cntry 144|4; ISLA_AddtnlSign 149|5
  ISLA_SchoolZone 154|2

FR_CMR_03 (0x1B5):
  Info_LftLnQualSta 24|3; Info_LftLnDptSta 27|2
  Info_LftLnPosVal 29|14 (0.0039625, m); Info_LftLnHdingAnglVal 43|10 (0.000976563, rad)
  Info_LftLnCvtrVal 64|16 (1e-06, 1/m); Info_LftLnCrvtrDrvtvVal 80|16 (4e-09, 1/m²)
  Info_RtLn* — analogous: 96|3, 99|2, 101|14, 115|10, 128|16, 144|16
  ID_CIPV 192|8; Relative_Velocity 200|12 (0.05, -100 m/s)
  Longitudinal_Distance 212|12 (0.05, m)

FR_CMR_04 (0x2BA):
  IFSref_FR_CMR_Sta 24|2; IFSref_VehNumVal 26|4; IFSref_ILLAmbtSta 30|2
  IFSref_VehLftAngl1Val 32|9 (0.1, -25 Deg), IFSref_VehRtAngl1Val 41|9
  ... further vehicles (Lft/Rt Angl2..10, Dst1..10)
```

`VAL_` values relevant to ISLA (`FR_CMR_02`, 0x1FA):

- `ISLA_OptUsmSta`: 0 None, 1 Off, 2 Warning, 3 Assist
- `ISLA_Cntry`: 0 Europe/Russia/Australia, 1 Domestic, 2 China, 3 USA, 4 Canada, 5 Australia
- `ISLA_OffstUsmSta`: 0 none, 1 −10 km/h, 2 −5, 3 0, 4 +5, 5 +10

---

## 4. Control/ADAS frames — by variant

| ID hex | dec | Name | Sender | Content |
|---|---|---|---|---|
| **0x1A0** | 416 | `SCC_CONTROL` | camera (without HDA2) / `ADAS_DRV` (HDA2) | `ACCMode`, `VSetDis`, `aReqValue`, `aReqRaw`, `StopReq`, `DISTANCE_SETTING`, `CRUISE_STANDSTILL`, `ACC_ObjDist`, `ACC_ObjRelSpd`, jerk limits |
| **0x12A** | 298 | `LFA` | camera (HDA1) / `ADAS_DRV` (HDA2) | `StrTqReqVal`, `ActToiSta`, `LKA_SysIndReq`, `LKA_OptUsmSta`, `LKA_UsmMod`, `Damping_Gain`, `LKA_SysWrn` |
| **0x50** | 80 | `LKAS` | camera (HDA2, A-CAN) | same as LFA |
| **0x110** | 272 | `LKAS_ALT` | camera (HDA2, ALT variant) | same as LKAS + `ADAS_StrAnglReqVal` (angle) and `LKAS_ANGLE_ACTIVE` |
| **0x1E0** | 480 | `LFAHDA_CLUSTER` | camera / ADAS ECU | `HDA_ICON`, `LFA_ICON` |

Bit-level details:

```
SCC_CONTROL (0x1A0, 32 B, 50 Hz):
  CHECKSUM 0|16; COUNTER 16|8
  ACC_ObjDist 24|11 (0.1, m); ACC_ObjRelSpd 35|9 (0.1, -16.4 m/s)
  MainMode_ACC 66|1; ACCMode 68|3 (0 off, 1 on, 2 override, 3 off/fault, 4 cancelled)
  CRUISE_STANDSTILL 76|1; DISTANCE_SETTING 88|3; VSetDis 103|8
  aReqValue 128|11 (0.01, -10.23 m/s²); aReqRaw 140|11 (0.01, -10.23 m/s²)
  JerkUpperLimit 158|7; JerkLowerLimit 166|7; StopReq 184|1

LFA (0x12A, 16 B):
  CHECKSUM 0|16; COUNTER 16|8
  LKA_OptUsmSta 24|3; LKA_RcgSta 27|3; LKA_LHLnWrnSta 30|2; LKA_RHLnWrnSta 32|2
  LKA_HndsoffSnd 34|2; LKA_StrSnd 36|2; LKA_SysIndReq 38|3
  StrTqReqVal 41|11 (1, -1024); ActToiSta 52|2; ToiFltSta 54|2; LFA_BUTTON 56|1
  LKA_SysWrn 60|4; LKA_UsmMod 80|2; Damping_Gain 104|8

LKAS (0x50, 16 B):
  CHECKSUM 0|16; COUNTER 16|8
  LKA_OptUsmSta 24|3; LKA_RcgSta 27|3; LKA_LHLnWrnSta 30|2; LKA_RHLnWrnSta 32|2
  LKA_HndsoffSnd 34|2; LKA_StrSnd 36|2; LKA_SysIndReq 38|3
  StrTqReqVal 41|11 (1, -1024); ActToiSta 52|2; ToiFltSta 54|2; LFA_BUTTON 56|1
  LKA_SysWrn 60|4; Damping_Gain 64|8; LKA_UsmMod 80|2; Info_PedtrnDst 84|3

LKAS_ALT (0x110, 32 B):
  additionally LKAS_ANGLE_ACTIVE 77|2; ADAS_StrAnglReqVal 82|14 (0.1, Deg)
  ADAS_ACIAnglTqRedcGainVal 96|8 (0.004); FCA_ESA_CtrlSta 107|1
```

`CAM_*` frames (sender `CAMERA`, content not decoded beyond CRC/counter) — **0x180–0x185**,
**0x1B6–0x1B9**, **0x1FB**, **0x2A2**, **0x2A3**, **0x2BB–0x2BE**. Used in HDA2:

- **0x2A4** (`CAM_0x2a4`, 24 B) — `LEFT_LANE_LINE` / `RIGHT_LANE_LINE` (0–3 confidence) + payload;
  per DBC used by the ADAS ECU for LFA. openpilot sends a copy with the lines zeroed.
- **0x362** (`CAM_0x362`, 32 B) — alternative version (`LKAS_ALT` variant).

---

## 5. What the camera listens to (inputs)

The DBC explicitly lists `FR_CMR` as a receiver only for:

- **0x4A** (74) `IMU_01_10ms` — `IMU_YawRtVal`, `IMU_LatAccelVal`, `IMU_LongAccelVal` + statuses
- **0xE5** (229) `ESC_02_10ms` — the same quantities from ESC

Other receivers are marked `XXX` (unspecified) in the DBC. The camera probably also reads:
`0xA0` (160) wheel speeds, `0x125` (293) steering angle, `0x1CF` (463) / `0x1AA` (426) buttons
(`LDA_BTN`, cruise), `0x1BA` (442) `ADAS_CMD_50_50ms`. **To be confirmed with a sniffer.**

---

## 6. CRC and counter

For 16/24/32 B frames (ADAS/chassis):

- **bytes 0–1**: CRC-16 (LE)
- **byte 2**: counter `COUNTER` 0–255
- algorithm: **CRC-16/XMODEM** (poly 0x1021, init 0) over bytes 2..end, then the two address
  bytes (LSB, MSB), finally XOR with a length-dependent constant:
  - 8 B → `0x5F29`
  - 16 B → `0x041D`
  - 24 B → `0x819D`
  - 32 B → `0x9F5B`

Implementation (`hyundaicanfd.py`):

```python
def hkg_can_fd_checksum(address: int, sig, d: bytearray) -> int:
    crc = 0
    for i in range(2, len(d)):
        crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 0) & 0xFF)]) & 0xFFFF
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
    if len(d) == 8:
        crc ^= 0x5F29
    elif len(d) == 16:
        crc ^= 0x041D
    elif len(d) == 24:
        crc ^= 0x819D
    elif len(d) == 32:
        crc ^= 0x9F5B
    return crc
```

8-byte frames (e.g. `CRUISE_BUTTONS` 0x1CF) have a simplified checksum (byte 0) and a counter in the
high nibble of byte 1 (`COUNTER 12|4`); in the openpilot safety code they have `ignore_checksum = true`.

---

## 7. Diagnostic layer (UDS)

- Requests: **0x7C4**, responses: **0x7CC**
- Transport: **ISO-TP** (ISO 15765-2), 8 B frames
- DIDs used for the camera:
  - `0x22 F100` — "long description" → payload `F1 00` + ASCII
    (e.g. `NE1 MFC AT EUR LHD 1.00 1.02 99211-GI010 211206`)
  - `0x22 F110` — alternative long description
  - `0x22 F18B` — ECU production date
  - `0x22 F18C` — serial number
- Standard ISO DIDs (readable): `F187` part number, `F189` SW version, `F190` VIN, `F191` HW number
- Services: `0x10` sessions, `0x27` SecurityAccess, `0x28` CommunicationControl, `0x3E` tester present,
  `0x34/0x36/0x37` download

Neighbouring ECUs on the bus (context): `0x730` ADAS Driving ECU, `0x7D0` front radar,
`0x7B1` parking ADAS, `0x7B3` HVAC, `0x7B7` corner radar, `0x7C6` cluster.
The front radar sends the **0x201–0x21F** cloud and **0x240/0x251**.

---

## 8. Practice

- Capture: a **CAN FD** adapter (e.g. CANable2/gs_usb, PCAN-USB FD, Kvaser) + `candump`/python-can
  or SavvyCAN with the DBC (in openpilot `hyundai_canfd_generated.dbc`).
- First determine the variant: presence of `0x50`/`0x110` on CAM = ADAS ECU (HDA2); `0x12A`/`0x1A0`
  then come from `ADAS_DRV`. Absence = the camera does SCC and LFA.
- In HDA2 openpilot takes over steering with its own `0x50` and silences the ADAS ECU via UDS
  (`0x28` to `0x730`); in HDA1 it sends `0x12A`/`0x1A0`.
- This is the signal layer — it **does not** provide a firmware dump. A full image requires a signed
  programming path or a hardware read (QSPI/eMMC/chip-off).

## 9. Caveats

- This is community reverse engineering, not vendor documentation. Many signals in the DBC are
  `XXX`/`NEW_SIGNAL_*` (undecoded); `CAM_0x…` frames have only CRC/counter.
- Values depend on model year, market, trim (HDA1/HDA2) and camera SW version.
- Before transmitting frames: bench unit / disconnected; wrong CRC, counter or overwriting
  `0x1A0`/`0x50` can cause MDPS/ADAS faults and DTCs.
- Changing firmware/ADAS in a road car: homologation (UN R79/R152), insurance and safety issues —
  beyond the scope of this document.
