# Ioniq 5 CAN-FD Bridge (ESP32-C5)

*English: [README_EN.md](README_EN.md) · Podsumowanie rozwoju: [ROZWOJ.md](ROZWOJ.md) · Audyt: [AUDYT.md](AUDYT.md) · Specyfikacja kamery: [docs/Hyundai_99211-GI010_CANFD_specyfikacja.md](docs/Hyundai_99211-GI010_CANFD_specyfikacja.md)*

**English summary:** A transparent dual-channel CAN-FD bridge built on a Seeed Studio XIAO
ESP32-C5 for a Hyundai Ioniq 5 (NE1, pre-facelift). It attempts to satisfy the LFA hands-on
detection by modifying the steering torque value in the MDPS frame (`0x0EA`), and implements
an automatic RES+ press (`0x1CF`) to resume driving in traffic. **Experimental — for research
only, not for use on public roads. Use at your own risk.**

---

## Opis

Mostek wpięty w magistralę CAN-FD samochodu (między kamerą MFC a resztą auta). Przepuszcza ramki
w obie strony i przy okazji:

* podmienia **moment kierownicy** w ramce `0x0EA` (MDPS) — żeby kamera LFA widziała "ręce na
  kierownicy" (spoofing — podstawienie fałszywej wartości momentu),
* w korku po postoju **wstrzykuje RES+** do `0x1CF` (CRUISE_BUTTONS), gdy poprzednik zaczyna odjeżdżać —
  auto wznawia jazdę bez naciskania przycisku na kierownicy,
* udostępnia **web UI** przez Wi-Fi (AP 2.4 GHz) do strojenia i podglądu,
* rejestruje **telemetrię 1 Hz** w pamięci RAM (600 próbek ≈ 10 min) z eksportem CSV.

Dokumentacja rozwoju (historia wersji, ustalenia z analizy danych, otwarte tematy):
**[ROZWOJ.md](ROZWOJ.md)** · raport audytu initialnego: **[AUDYT.md](AUDYT.md)** ·
specyfikacja kamery MFC: **[docs/Hyundai_99211-GI010_CANFD_specyfikacja.md](docs/Hyundai_99211-GI010_CANFD_specyfikacja.md)**.

## Sprzęt

* **Seeed Studio XIAO ESP32-C5** (ESP32-C5, RISC-V @ 240 MHz, 8 MB flash, 8 MB PSRAM, Wi-Fi 6),
* 2 × moduł transceivera CAN-FD **CAN Pal (1051)** — jeden na każdy kanał magistrali.

| funkcja | GPIO XIAO | pin płytki |
|---|---|---|
| CAN1 TX / RX | 1 / 0 | D0 / D1 |
| CAN2 TX / RX | 23 / 24 | D4 / D5 |
| USER_LED | 27 | wbudowana |
| USB | 13 / 14 | Type-C |
| JTAG | 2–5 | pady (nie używać) |

## Schemat połączeń

Statyczny obrazek: [docs/wiring.svg](docs/wiring.svg) (SVG) / [docs/wiring.png](docs/wiring.png) (PNG).
Wersja **interaktywna** (klikasz sieć/przewód, podświetla się): [docs/schemat.html](docs/schemat.html) —
uruchamiana lokalnie w przeglądarce lub przez GitHub Pages:
`https://marcelkantor.github.io/ioniq5-canfd-bridge/schemat.html`.

![Schemat połączeń mostka](docs/wiring.svg)

| połączenie | szczegóły |
|---|---|
| zasilanie 12 V | **+12 V** (auto) → **IN** modułu DC‑DC 12 V→5 V **oraz** do górnego złącza śrubowego (magistrala „Auto") i dolnego (+12 V na kamerę ADAS) |
| 5 V | wyjście **EX** DC‑DC → **VBUS (5 V)** XIAO |
| 3V3 | **3V3** XIAO → **Vcc obu modułów CAN Pal** (1051) |
| masa | GND wspólne: GND auta, przetwornica, **GND XIAO**, oba moduły CAN, oba złącza śrubowe |
| **CAN1** („Auto") | **TX ← D0 (GPIO1)**, **RX → D1 (GPIO0)** |
| **CAN2** („ADAS") | **TX ← D4 (GPIO23)**, **RX → D5 (GPIO24)** |
| magistrale | CAN H / CAN L → górne złącze (Auto) i dolne (kamera ADAS), terminacja **120 Ω** na każdym module (SLNT) |

```
 +12V ──┬─► DC-DC 12V→5V ──► 5V ──► XIAO VBUS (5V)
 (auto) └─► złącze górne (Auto) i dolne (ADAS) +12V
 XIAO 3V3 ──► Vcc CAN1 i CAN2
 GND (auto) ──┬── XIAO GND ──┬── CAN1 GND
              └── DC-DC GND  └── CAN2 GND

 XIAO ESP32-C5          CAN1 (Auto)               CAN2 (ADAS)
   D0 (GPIO1) ── TX ──► TX                            TX ◄── D4 (GPIO23)
   D1 (GPIO0) ◄── RX ── RX                            RX ──► D5 (GPIO24)
```

Uwaga: złącze **U.FL** (zewnętrzna antena) powinno być wpięte. Płytka ma ładowarkę LiPo
(SGM40567) — **nie zasilać przez pin 3V3_OUT** (to wyjście). Przy zasilaniu z 12 V przez USB
używać sprawnego źródła 5 V (ESP pobiera w piku ~350 mA).

## Bezpieczeństwo (projekt) — bypass przekaźnikowy

Warstwa fail-safe: 2 × DPDT (4 styki przełączne) zwierają CAN H/L auta z kamerą i odcinają
moduły CAN Pal, gdy mostek nie żyje; cewka sterowana przez `bridge_en` AND watchdog (TPS3823).
Opis, schemat i plan płytki 50×70 mm: **[docs/BEZPIECZENSTWO.md](docs/BEZPIECZENSTWO.md)**.

## Funkcje (wersja 2.8.0)

### Spoof momentu (`0x0EA`, MDPS)

* tryby:
  * `add` (0) — dodaje stałą wartość, gdy bramka jest otwarta (|delta| ≤ deadband),
  * `floor+` (1) — podnosi wartość do +target (historyczny; przy dużym ujemnym momencie robi
    duży skok),
  * **`floor±` (2, domyślny)** — podnosi |wartość| do target z zachowaniem znaku; zostawia
    duże wychylenia nietknięte.
* domyślne: **add 180**, **deadband 150**; rampa 10 jednostek/ramkę.
* kalibracja zera przy starcie (256 ramek, spread ≤ 24, clamp 4096 ± 32).
* w trybach `floor*` bramka: `|raw − 4095| ≥ deadband` → nie ruszamy nic.
* CRC: HKG CAN-FD (CRC-16/XMODEM init `0x0000` + XOR zależny od długości, dla 24 B `0x819D`);
  wariant potwierdzony sondą 200/200 na realnych ramkach.

### Auto-RES+ (`0x1CF`, CRUISE_BUTTONS)

* wyzwalacz: `standstill` + ACC aktywne (`acc_mode==1`) + poprzednik (`obj_sta != 0`, dystans
  > 2 m) + `obj_rel > +0.4 m/s` (poprzednik ruszył) + dane SCC świeże (< 300 ms) + postój ≥ 3 s,
* **jedno naciśnięcie na postój** (kolejne naciśnięcia podnoszą prędkość zadaną),
* tryby: `auto=0` wyłączone, `auto=1` propozycja (tylko podgląd), `auto=2` aktywne,
* podmiana: bajt 2 `(data & 0xF8) | 0x01`; suma kontrolna `0x1CF` nie jest walidowana przez
  odbiorcę, więc zostaje oryginalna (z sondy: nieznana).

### Web UI / API

Po podłączeniu do AP mostka:

* SSID: `IONIQ5_CANFD`, hasło: `ioniq5_bridge`
* adres: `http://192.168.4.1`

Karty: MDPS (ON/OFF, RES test, nastawy, tryb, Zastosuj, Kalibruj zero), Firmware, Telemetria
(ZNACZNIK, Pobierz CSV, auto RES+), Status (JSON), Logi CAN1/CAN2.

Endpointy: `/api/stats` (GET), `/api/mdps` (POST: `enabled`, `recal`, `crc`, `mode`, `auto`,
`add`, `deadband`, `timeout`, `pulse`, `rearm`, `defaults`), `/api/res` (POST), `/api/mark` (POST),
`/api/telemetry.csv` (GET), `/api/log?ch=1|2` (GET), `/api/log/clear?ch=` (POST).

> Uwaga: UI nie ma uwierzytelniania — każdy w zasięgu AP może sterować mostkiem.

## Budowanie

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

`sdkconfig.defaults` zawiera wymagane ustawienia (8 MB flash, PSRAM, LWIP_MAX_SOCKETS=16,
HTTPD_MAX_REQ_HDR_LEN=2048, TWAI ISR w IRAM). `sdkconfig` jest generowany — nie jest w repo.

Partycje (`partitions.csv`): `nvs 0x9000/0x6000`, `otadata 0xF000/0x2000`,
`ota_0 0x20000/0x360000`, `ota_1 0x380000/0x360000` (nieużywana; OTA usunięte).

## Struktura repozytorium

```
main/
  main.c                 mostek CAN-FD (2× TWAI), ISR, kolejki, snapshot, auto-RES
  bridge_web_ota.c/.h    Wi-Fi AP, httpd, UI, logi CAN w RAM, telemetria 1 Hz, NVS
  hyundai_canfd_mdps.c/.h logika spoofingu: kalibracja, bramka, tryby, rampa, CRC
  CMakeLists.txt
CMakeLists.txt
partitions.csv
sdkconfig.defaults
hyundai_canfd.dbc        DBC (źródło: opendbc, MIT)
AUDYT.md                 raport z audytu initialnego
ROZWOJ.md                podsumowanie rozwoju (historia, ustalenia, otwarte tematy)
docs/                    specyfikacja kamery MFC 99211-GI010 (inżynieria odwrotna)
```

## Licencja / źródła

* Kod: licencja MIT (zob. [LICENSE](LICENSE)).
* `hyundai_canfd.dbc` pochodzi z projektu [commaai/opendbc](https://github.com/commaai/opendbc)
  (licencja MIT) — pliki DBC i wiedza o sygnałach są społecznościową inżynierią odwrotną.
* Specyfikacja `Hyundai_99211-GI010_CANFD_specyfikacja.md` jest zbiorem informacji z publicznych
  źródeł społeczności openpilot/opendbc, nie dokumentacją producenta.

## Ostrzeżenie / Disclaimer

**Projekt eksperymentalny, wyłącznie do badań i testów poza ruchem publicznym.** Modyfikuje
komunikaty na magistrali CAN samochodu (układ ADAS/kierowanie). Nieprawidłowe wartości, błędy
sumy kontrolnej, licznika lub nadpisanie ramek `0x1A0`/`0x0EA` mogą wywołać błędy w MDPS/ADAS
i kody usterek; w skrajnym przypadku wpłynąć na zachowanie pojazdu. Używanie na drogach
publicznych może naruszać przepisy (m.in. UN R79/R152), warunki ubezpieczenia i przepisy
krajowe. Autor nie ponosi odpowiedzialności za jakiekolwiek szkody ani konsekwencje prawne.
Używaj na własną odpowiedzialność.
