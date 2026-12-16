# Hyundai 99211-GI010 (MFC / FR_CMR) — specyfikacja komunikacji CAN FD

*English: [Hyundai_99211-GI010_CANFD_specification.md](Hyundai_99211-GI010_CANFD_specification.md) · README: [README.md](../README.md) / [README_EN.md](../README_EN.md)*

> Moduł: **Front View Camera / Multi-Function Camera (MFC)**, system Hyundai **`FR_CMR`**
> Numer części: **99211-GI010** (zastępowany przez 99211-GI020 w MY2024)
> Auto: Hyundai Ioniq 5 (NE1) 2021–2024 (także Kia EV6/GV60 — ta sama architektura CAN FD)
> Dostawca: **HL Klemove** (dawniej Mando Mobility Solutions) — logo na etykiecie modułu
> Magistrala: **CAN FD**, 11-bitowe ID
> Adres diagnostyczny: **0x7C4** (zapytania) / **0x7CC** (odpowiedzi)
> Przykładowy identyfikator z kamery (UDS 0x22 F100):
> `NE1 MFC AT EUR LHD 1.00 1.02 99211-GI010 211206`

Dokument zebrany 2026-12-14 na podstawie publicznych źródeł społeczności openpilot/opendbc
(inżynieria odwrotna, **nie** oficjalna dokumentacja Hyundaia).

---

## 1. Źródła

- DBC: `hyundai_canfd.dbc` — https://github.com/commaai/opendbc/blob/master/opendbc/dbc/generator/hyundai/hyundai_canfd.dbc
- DBC wspólny: `_hyundai_canfd_common.dbc` — https://github.com/commaai/opendbc/blob/master/opendbc/dbc/generator/hyundai/_hyundai_canfd_common.dbc
- Kod: `hyundaicanfd.py` — https://github.com/commaai/opendbc/blob/master/opendbc/car/hyundai/hyundaicanfd.py
- Kod: `carstate.py` — https://github.com/commaai/opendbc/blob/master/opendbc/car/hyundai/carstate.py
- Kod: `interface.py` — https://github.com/commaai/opendbc/blob/master/opendbc/car/hyundai/interface.py
- Kod: `values.py` — https://github.com/commaai/opendbc/blob/master/opendbc/car/hyundai/values.py
- Safety: `hyundai_canfd.h` — https://github.com/commaai/opendbc/blob/master/opendbc/safety/modes/hyundai_canfd.h
- UDS: `uds.py` — https://github.com/commaai/opendbc/blob/master/opendbc/car/uds.py
- Fingerprint Ioniq 5: https://github.com/commaai/openpilot/issues/33636
- Opis architektury HMG CAN FD (tuning.wales): https://tuning.wales/wiki/a/hyundai-kia-and-genesis-can-bus-systems-and-can-ids
- Wątek sunnypilot o przechwytywaniu CAN FD (ESCC): https://community.sunnypilot.ai/t/escc-for-can-fd/390/1

---

## 2. Topologia i warstwa fizyczna

- **CAN FD** (ISO 11898-1), ID 11-bitowe, ramki **8 / 16 / 24 / 32 B**.
- Trzy segmenty (nazewnictwo openpilot):
  - **E-CAN** – napęd/pojazd (openpilot: bus 0, dla aut „LKA steering” bus 1),
  - **A-CAN** – ADAS/steering (openpilot: bus 1 / 0),
  - **CAM** – odcinek kamery (openpilot: `Bus.cam`, bus 2).
- Kamera siedzi na **CAM** i w wariancie HDA2 nadaje też na **A-CAN**.
- Prędkość: typowo **500 kbit/s (arbitracja) / 2 Mbit/s (dane)** — do potwierdzenia adapterem.
- Ramki ADAS/chassis mają **CRC w bajtach 0–1** i **licznik w bajcie 2** (patrz sekcja 6).

### Warianty Ioniq 5 (ważne!)

openpilot rozróżnia je dynamicznie po obecności `0x50` / `0x110` na magistrali CAM (`interface.py`):

- **Brak 0x50/0x110** → „LFA steering” + **camera SCC**: kamera wysyła `LFA` (0x12A),
  `SCC_CONTROL` (0x1A0) i `LFAHDA_CLUSTER` (0x1E0); nie ma ADAS Driving ECU.
- **Jest 0x50/0x110** → „LKA steering” (HDA2, jest ADAS ECU `0x730`): kamera wysyła
  `LKAS`/`LKAS_ALT` (0x50/0x110) i linie (`0x2A4`/`0x362`), a `ADAS_DRV` przesyła `LFA`
  (0x12A) do MDPS i `SCC_CONTROL` (0x1A0).

---

## 3. Ramki nadawane przez kamerę (rdzeń — sender FR_CMR)

| ID hex | dec | Nazwa | DLC | Cykl | Co niesie |
|---|---|---|---|---|---|
| **0x11A** | 282 | `FR_CMR_01_10ms` | 16 B | 10 ms | HBA (auto-dalekie), FCA equip (`FCA_Equip_MFC`), DAW (czujność kierowcy), `FR_CMR_SCCEquipSta`, `FR_CMR_ReqADASMapMsgVal`, `FR_CMR_SwVer1Val/SwVer2Val` |
| **0x1FA** | 506 | `FR_CMR_02_100ms` | 32 B | 100 ms | **ISLW/ISLA** — rozpoznawanie znaków i limitów prędkości; offset, auto, kraj, znaki dodatkowe, strefa szkolna, popup, mróz |
| **0x1B5** | 437 | `FR_CMR_03_50ms` | 32 B | 50 ms | Geometria pasów (lewy/prawy: jakość, pozycja, kąt, krzywizna, pochodna krzywizny) + `ID_CIPV`, `Relative_Velocity`, `Longitudinal_Distance` |
| **0x2BA** | 698 | `FR_CMR_04_40ms` | 32 B | 40 ms | IFS: status, liczba pojazdów (0–10), natężenie światła, kąty i dystanse do 10 obiektów |

Szczegółowe sygnały (wybrane):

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
  Info_RtLn* — analogicznie: 96|3, 99|2, 101|14, 115|10, 128|16, 144|16
  ID_CIPV 192|8; Relative_Velocity 200|12 (0.05, -100 m/s)
  Longitudinal_Distance 212|12 (0.05, m)

FR_CMR_04 (0x2BA):
  IFSref_FR_CMR_Sta 24|2; IFSref_VehNumVal 26|4; IFSref_ILLAmbtSta 30|2
  IFSref_VehLftAngl1Val 32|9 (0.1, -25 Deg), IFSref_VehRtAngl1Val 41|9
  ... kolejne pojazdy (Lft/Rt Angl2..10, Dst1..10)
```

Wartości `VAL_` istotne dla ISLA (`FR_CMR_02`, 0x1FA):

- `ISLA_OptUsmSta`: 0 None, 1 Off, 2 Warning, 3 Assist
- `ISLA_Cntry`: 0 Europe/Russia/Australia, 1 Domestic, 2 China, 3 USA, 4 Canada, 5 Australia
- `ISLA_OffstUsmSta`: 0 none, 1 −10 km/h, 2 −5, 3 0, 4 +5, 5 +10

---

## 4. Ramki sterujące/ADAS — wg wariantu

| ID hex | dec | Nazwa | Kto wysyła | Co niesie |
|---|---|---|---|---|
| **0x1A0** | 416 | `SCC_CONTROL` | kamera (bez HDA2) / `ADAS_DRV` (HDA2) | `ACCMode`, `VSetDis`, `aReqValue`, `aReqRaw`, `StopReq`, `DISTANCE_SETTING`, `CRUISE_STANDSTILL`, `ACC_ObjDist`, `ACC_ObjRelSpd`, limity jerku |
| **0x12A** | 298 | `LFA` | kamera (HDA1) / `ADAS_DRV` (HDA2) | `StrTqReqVal`, `ActToiSta`, `LKA_SysIndReq`, `LKA_OptUsmSta`, `LKA_UsmMod`, `Damping_Gain`, `LKA_SysWrn` |
| **0x50** | 80 | `LKAS` | kamera (HDA2, A-CAN) | jak LFA |
| **0x110** | 272 | `LKAS_ALT` | kamera (HDA2, wariant ALT) | jak LKAS + `ADAS_StrAnglReqVal` (kąt) i `LKAS_ANGLE_ACTIVE` |
| **0x1E0** | 480 | `LFAHDA_CLUSTER` | kamera / ADAS ECU | `HDA_ICON`, `LFA_ICON` |

Szczegóły bitowe:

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
  dodatkowo LKAS_ANGLE_ACTIVE 77|2; ADAS_StrAnglReqVal 82|14 (0.1, Deg)
  ADAS_ACIAnglTqRedcGainVal 96|8 (0.004); FCA_ESA_CtrlSta 107|1
```

Ramki `CAM_*` (sender `CAMERA`, treść nieodkodowana poza CRC/licznikiem) — **0x180–0x185**,
**0x1B6–0x1B9**, **0x1FB**, **0x2A2**, **0x2A3**, **0x2BB–0x2BE**. Używane w HDA2:

- **0x2A4** (`CAM_0x2a4`, 24 B) — `LEFT_LANE_LINE` / `RIGHT_LANE_LINE` (0–3 confidence) + payload;
  wg DBC używane przez ADAS ECU do LFA. openpilot wysyła kopię z wyzerowanymi liniami.
- **0x362** (`CAM_0x362`, 32 B) — alternatywna wersja (wariant `LKAS_ALT`).

---

## 5. Czego kamera słucha (wejścia)

DBC jawnie wskazuje `FR_CMR` jako odbiorcę tylko dla:

- **0x4A** (74) `IMU_01_10ms` — `IMU_YawRtVal`, `IMU_LatAccelVal`, `IMU_LongAccelVal` + statusy
- **0xE5** (229) `ESC_02_10ms` — te same wielkości z ESC

Pozostali odbiorcy są w DBC oznaczeni `XXX` (nieoznaczeni). Prawdopodobnie kamera czyta też:
`0xA0` (160) prędkości kół, `0x125` (293) kąt kierownicy, `0x1CF` (463) / `0x1AA` (426) przyciski
(`LDA_BTN`, cruise), `0x1BA` (442) `ADAS_CMD_50_50ms`. **Do potwierdzenia snifferem.**

---

## 6. CRC i licznik

Dla ramek 16/24/32 B (ADAS/chassis):

- **bajty 0–1**: CRC-16 (LE)
- **bajt 2**: licznik `COUNTER` 0–255
- algorytm: **CRC-16/XMODEM** (poly 0x1021, init 0) po bajtach 2..koniec, potem dwa bajty
  adresu (LSB, MSB), na końcu XOR ze stałą zależną od długości:
  - 8 B → `0x5F29`
  - 16 B → `0x041D`
  - 24 B → `0x819D`
  - 32 B → `0x9F5B`

Implementacja (`hyundaicanfd.py`):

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

Ramki 8-bajtowe (np. `CRUISE_BUTTONS` 0x1CF) mają uproszczoną sumę (bajt 0) i licznik w górnym
nibblu bajtu 1 (`COUNTER 12|4`); w safety openpilot ma dla nich `ignore_checksum = true`.

---

## 7. Warstwa diagnostyczna (UDS)

- Zapytania: **0x7C4**, odpowiedzi: **0x7CC**
- Transport: **ISO-TP** (ISO 15765-2), ramki 8 B
- DID-y używane dla kamery:
  - `0x22 F100` — „long description” → payload `F1 00` + ASCII
    (np. `NE1 MFC AT EUR LHD 1.00 1.02 99211-GI010 211206`)
  - `0x22 F110` — alternatywny long description
  - `0x22 F18B` — data produkcji ECU
  - `0x22 F18C` — numer seryjny
- Standardowe DID ISO (do odczytu): `F187` part number, `F189` wersja SW, `F190` VIN, `F191` numer HW
- Usługi: `0x10` sesje, `0x27` SecurityAccess, `0x28` CommunicationControl, `0x3E` tester present,
  `0x34/0x36/0x37` download

Sąsiednie ECU na magistrali (kontekst): `0x730` ADAS Driving ECU, `0x7D0` radar przedni,
`0x7B1` parking ADAS, `0x7B3` HVAC, `0x7B7` radar narożny, `0x7C6` licznik.
Radar przedni nadaje chmurę **0x201–0x21F** oraz **0x240/0x251**.

---

## 8. Praktyka

- Przechwycenie: adapter **CAN FD** (np. CANable2/gs_usb, PCAN-USB FD, Kvaser) + `candump`/python-can
  albo SavvyCAN z DBC (w openpilot `hyundai_canfd_generated.dbc`).
- Najpierw ustal wariant: obecność `0x50`/`0x110` na CAM = ADAS ECU (HDA2); `0x12A`/`0x1A0`
  pochodzą wtedy z `ADAS_DRV`. Brak = kamera robi SCC i LFA.
- W HDA2 openpilot przejmuje sterowanie własnym `0x50` i wycisza ADAS ECU przez UDS
  (`0x28` na `0x730`); w HDA1 nadaje `0x12A`/`0x1A0`.
- To warstwa sygnałowa — **nie** daje zrzutu firmware. Pełny obraz wymaga podpisanej ścieżki
  programowania albo odczytu sprzętowego (QSPI/eMMC/chip-off).

## 9. Zastrzeżenia

- To społecznościowa inżynieria odwrotna, nie dokumentacja producenta. Wiele sygnałów w DBC to
  `XXX`/`NEW_SIGNAL_*` (nieodkodowane); ramki `CAM_0x…` mają tylko CRC/licznik.
- Wartości zależą od rocznika, rynku, wersji wyposażenia (HDA1/HDA2) i wersji SW kamery.
- Przed nadawaniem ramek: egzemplarz stołowy/odłączony; błędny CRC, licznik lub nadpisanie
  `0x1A0`/`0x50` może wywołać błędy w MDPS/ADAS i DTC.
- Zmiana firmware/ADAS w aucie drogowym: kwestie homologacji (UN R79/R152), ubezpieczenia
  i bezpieczeństwa — poza zakresem tego dokumentu.
