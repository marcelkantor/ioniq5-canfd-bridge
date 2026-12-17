# Warstwa bezpieczeństwa — bypass przekaźnikowy (fail-safe)

*Status: projekt (schemat + plan płytki). Nie zaimplementowano jeszcze w firmware ani w sprzęcie.*
*Schemat: [safety_schematic.svg](safety_schematic.svg) · Plan płytki: [safety_layout.svg](safety_layout.svg) · English: [SAFETY_EN.md](SAFETY_EN.md)*

## 1. Po co

Mostek jest **elementem szeregowym** magistrali: wiązka do kamery jest rozcięta na 4 przewody
(`+12V`, `GND`, `CAN H`, `CAN L`) i przechodzi przez płytkę. Każde zatrzymanie firmware'u
(reset, panic, halt, zanik zasilania) rozcina magistralę → kamera zgłasza „Sprawdź układ SCC".

Cel: **stanem bezpiecznym ma być oryginalna 4-przewodowa wiązka**, a nie rozcięta magistrala.
Realizacja: 2 małe przekaźniki sygnałowe (K1, K2 — DPDT, 5 V) z **4 stykami przełącznymi
(Form C, break-before-make)**, które w stanie spoczynku zwierają `CAN H`/`CAN L` auta z kamerą
i **odcinają oba moduły CAN Pal** od magistrali (razem z ich terminacjami 120 Ω).

`+12V` i `GND` **nigdy nie są przełączane** — kamera ma zasilanie zawsze, a mostek jest zasilany
z odgałęzienia `+12V` przez DC-DC 12 V→5 V.

## 2. Stan logiczny

| stan | cewka K1/K2 | CAN H/L auta ↔ kamera | moduły M1/M2 | terminacje 120 Ω |
|---|---|---|---|---|
| **bypass** (domyślny, awaria, reset, brak zasilania) | OFF | **zwarte** | **odcięte** | modułów nie ma w obwodzie; zostają oryginalne 120 Ω auta i kamery |
| **most** (praca) | ON | rozdzielone | M1 do strony auta, M2 do strony kamery | każdy segment ma swoją 120 Ω (zworki ON) |

## 3. Schemat

![Schemat bezpieczeństwa](safety_schematic.svg)

### 3.1 Styki K1/K2 (2 × DPDT)

Oznaczenia: **A = X1 (złącze auta, górne)**, **B = X2 (złącze kamery, dolne)**,
**M1 = CAN 1 Auto**, **M2 = CAN 2 ADAS**.

| styk | COM | NC — cewka OFF (**bypass**) | NO — cewka ON (**most**) |
|---|---|---|---|
| 1 (CAN H) — K1a | `CAR_H` (A) | `CAM_H` (B) | `M1_H` |
| 2 (CAN H) — K2a | `CAM_H` (B) | `CAR_H` (A) | `M2_H` |
| 3 (CAN L) — K1b | `CAR_L` (A) | `CAM_L` (B) | `M1_L` |
| 4 (CAN L) — K2b | `CAM_L` (B) | `CAR_L` (A) | `M2_L` |

Uwaga: pary 1–2 (CAN H) i 3–4 (CAN L) są celowo skrzyżowane — w bypassie każda para trafia
COM→NC na drugą stronę. W mostku pary rozdzielają się na moduły M1/M2.

### 3.2 Cewki — łańcuch fail-safe

```
GPIO25 (D2) "bridge_en" ──[R1 1k]──┐ A
                                   ├──[U2 74LVC1G08]──Y──[R3 330]──G Q1 AO3400 ──► cewki K1+K2 (5V) → GND
U1 TPS3823 /RESET (zdrowy=1) ──────┘ B
GPIO11 (D6) "WDI" ──► U1 WDI (miga 5–10 Hz)
```

Równanie: `cewka ON  ⇔  bridge_en AND (watchdog OK)`.

| sytuacja | co się dzieje | stan magistrali |
|---|---|---|
| brak zasilania | cewka OFF (styki NC) | bypass |
| ESP w resecie / panic | GPIO wysokoomowe, R2 100 k → `bridge_en=0` | bypass |
| firmware zawieszony (WDI nie miga) | TPS3823 /RESET=0 → AND=0 | bypass |
| firmware wgrywany (bootloader) | WDI niekarmione → /RESET=0 | bypass (bezpiecznie) |
| firmware zdrowy + self-test OK | `bridge_en=1`, WDI karmione | most |
| firmware konsola: „BYPASS” | `bridge_en=0` | bypass |

* `bridge_en` ma **pull-down 100 k** (R2) — domyślnie 0.
* Wejście MR TPS3823 → 10 k do 3V3 (nieaktywne); /RESET ma **pull-up 10 k** do 3V3 (open-drain).
* LED1 + R5 (opcjonalnie) świeci w trybie mostu (`Y` → LED → GND).
* **Watchdog NIE steruje EN ESP** — tylko bramką cewki, żeby podczas `idf.py flash`
  (ROM bootloader nie miga WDI) nie resetować ESP w kółko. Resetowanie zawieszonego ESP
  zostaje na wewnętrznych WDT (działają — widziane `INT_WDT`).
* Karmienie WDI **z zadania health** (nie z timera przerwań): gdy system staje, karmienie też
  ma się zatrzymać.

### 3.3 Zasilanie

* `+12V` auta (X1) → **prosto** do X2 (kamera) — bez przekaźnika, bez PTC w torze kamery.
* Odgałęzienie `+12V` → **PTC F1 0,5 A** → `IN` DC-DC → `EX` (+5 V) → `VBUS` XIAO, cewki K1/K2, C3.
* `GND` wspólne (X1, X2, DC-DC, XIAO, WDI/AND, moduły CAN) — stałe.
* `3V3` XIAO → `Vcc` modułów CAN Pal (zworki 120 Ω ON) i `Vcc` U1/U2 + pull-upy.

## 4. Zachowanie firmware (do implementacji)

1. **Start:** `GPIO25` (D2) = LOW (bypass, pull-down R2), `GPIO11` (D6) = WDI.
2. Inicjalizacja TWAI, sprawdzenie: oba kanały ACTIVE, ruch w obie strony, brak halt, `gaps=0`.
3. **Self-test OK** → `GPIO25 = HIGH` (cewka ON → most).
4. **Monitor zdrowia** (w pętli): `bridge_halted`, BUS-OFF, brak ruchu > X s, rosną `drop`, `gaps` > 0
   → `GPIO25 = LOW` (natychmiast bypass) + wpis w logu/telemetrii. Opcjonalnie `esp_restart()`.
   Przed wyłączeniem: zatrzymać TX obu kanałów.
5. WDI (GPIO11) migane z zadania health dopóki system pracuje prawidłowo (5–10 Hz).
6. UI: przycisk **BYPASS** (wymusza GPIO25 LOW do następnego restartu), pole `bypass` w `/api/stats`
   i w telemetrii.

## 5. Lista materiałów (BOM)

| ref | element | uwagi |
|---|---|---|
| K1, K2 | przekaźnik **DPDT (2 Form C), cewka 5 V** | np. Omron G6K-2F-Y (SMD) / G6K-2P-Y (THT); cewki równolegle ~40 mA |
| U1 | **TPS3823-33** (SOT-23-5) | nadzorca 3V3 + watchdog; /RESET open-drain, WDI, MR |
| U2 | **74LVC1G08** (SOT-23-5) | pojedyncza bramka AND 2-wej. |
| Q1 | **AO3400A** (lub 2N7002) | MOSFET N, logic-level, SOT-23 |
| D1 | **1N4148** (lub SS14) | flyback cewek (katoda do +5 V) |
| R1 | 1 kΩ | bridge_en → AND A |
| R2 | 100 kΩ | pull-down bridge_en |
| R3 | 330 Ω | AND Y → GATE Q1 |
| R4 | 100 kΩ | pull-down GATE Q1 |
| R5 | 1 kΩ | LED1 (opcjon.) |
| R6 | 10 kΩ | MR → 3V3 |
| R7 | 10 kΩ | pull-up /RESET → 3V3 |
| C1, C2 | 100 nF | Vcc U1, Vcc U2 |
| C3 | 10 µF | 5 V przy cewkach |
| C4 | 100 nF | 3V3 |
| F1 | **PTC 0,5 A / 16–24 V** | tylko odgałęzienie do DC-DC |
| LED1 | LED 3 mm + R5 | wskaźnik „most” (opcjon.) |

## 6. Plan płytki 50×70 mm (siatka 2,54 mm, 19 × 27 otworów)

![Plan płytki](safety_layout.svg)

| strefa | kolumny | wiersze | zawartość |
|---|---|---|---|
| zasilanie | 1–8, 1–6 | | DC-DC 12V→5V (moduł 220) |
| PTC | 9–10, 1–2 | | F1 + odgałęzienie 12 V |
| X1 (auto) | 11–19, 1–4 | | złącze śrubowe 4-pin: +12V, GND, CAN H, CAN L |
| CAN 1 Auto | 11–18, 6–13 | | moduł 1051, zworka 120 Ω ON |
| CAN 2 ADAS | 11–18, 14–21 | | moduł 1051, zworka 120 Ω ON |
| X2 (kamera) | 11–19, 23–26 | | złącze śrubowe 4-pin: CAN H, CAN L, GND, +12V |
| XIAO | 1–8, 8–16 | | ESP32-C5 |
| logika | 1–10, 17–22 | | U1 TPS3823, U2 74LVC1G08, Q1, D1, R1–R5, C1–C4, LED1 |
| K1, K2 | 1–5 / 6–10, 23–26 | | przekaźniki DPDT 5 V |

Wymiary orientacyjne — dopasuj do rzeczywistych modułów. `+12V` i `GND` idą po prawej stronie płyty
z X1 do X2; CAN H/L z X1 przez styki K1/K2 do X2 i modułów.

## 7. Test na stole (przed autem)

- [ ] Zworki 120 Ω ON; omomierz CANH–CANL w bypassie (cewka OFF) → wartość jak w oryginalnej wiązce (~60 Ω);
      w mostku (cewka ON) — po ~60 Ω na każdy segment.
- [ ] Zasilanie: cewka OFF po włączeniu 12 V (most nieaktywny, LED zgaszona).
- [ ] Firmware wystartuje + self-test → cewka ON (LED świeci). Reset/panic → cewka OFF.
- [ ] Wyjąć karmienie WDI → po ~1,6 s cewka OFF.
- [ ] Usunąć zasilanie 12 V → styki wracają do bypassu (NC).
- [ ] Podpięty analizator: przy przełączaniu bypass↔most sprawdzić liczbę błędów ramek.

## 8. Uwagi / ryzyka

* Styki przekaźnika w torze CAN-FD 2 Mbit/s — dobierać **sygnałowe, niskopojemnościowe** (małe
  przekaźniki DPDT), nie żadne 10 A samochodowe.
* **Break-before-make** jest wymagane (standardowe Form C). Przy zmianie stanu jest okno ~2–5 ms,
  gdy i bypass, i moduły są odłączone — akceptowalne (ECU retransmituje), ale firmware powinien
  wcześniej wyłączyć TX.
* W bypassie moduły CAN Pal są odłączone od magistrali — ich transceivery nie mają wpływu na ruch
  (ani 120 Ω, ani ewentualny „stuck TX”).
* Na razie to jest **projekt sprzętowy**; w firmware 2.8.0 piny D2/D6 nie są zajęte (można je użyć).
