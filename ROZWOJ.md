# Ioniq 5 — mostek CAN-FD na ESP32‑C5: podsumowanie rozwoju

*English: [ROZWOJ_EN.md](ROZWOJ_EN.md) · README: [README.md](README.md) / [README_EN.md](README_EN.md) · Audyt: [AUDYT.md](AUDYT.md) / [AUDIT_EN.md](AUDIT_EN.md)*

**Stan na:** 2026‑12‑16
**Wersja stabilna:** **2.8.0** (po rollbacku z 2.7.x)
**Katalog projektu:** `C:\Users\marce\Downloads\ioniq5\esp32\v2.3open`
**Raport z audytu:** `AUDYT.md` (2026‑12‑05)
**Specyfikacja kamery:** `…\default-workspace\Hyundai_99211-GI010_CANFD_specyfikacja.md`

---

## 0. TL;DR

Mostek ESP32‑C5 pracuje jako przezroczysty repeater dwóch magistral CAN‑FD i **podmienia ramkę
`0x0EA` (MDPS)** tak, żeby kamera widziała "ręce na kierownicy". Dodatkowo **wstrzykuje RES+**
do `0x1CF` (CRUISE_BUTTONS), żeby auto wznowiło jazdę za odjeżdżającym poprzednikiem.

Działa (stan 2026‑12‑16, 2.8.0):

* spoof momentu — tryb `floor±`, add 180, deadband 150, zero dryfu bazy,
* auto‑RES+ — jedno naciśnięcie na postój, wyzwalane `obj_rel > 168`,
* telemetria 1 Hz w RAM (600 próbek ≈ 10 min) + eksport CSV,
* zero resetów, zero przerw w strumieniu MDPS (`gaps=0`), zero zgubionych ramek w trakcie jazdy.

**Nauka z rozwoju:** jedyne poważne regresy (resety mostka → błąd „Sprawdź układ SCC") przyszły
z **zapisu telemetrii na flash**. Dlatego flash‑log został usunięty, a 2.8.0 to powrót do bazy.

---

## 1. Cel i kontekst

* **Auto:** Hyundai Ioniq 5 (NE1) przed liftingiem, 2021+ (MFC 99211‑GI010, wariant „LFA steering":
  kamera robi SCC i LFA, brak ADAS ECU).
* **Problem 1:** przy jazdie z LFA, zamiast trzymać kierownicę, wyskakuje "Trzymaj ręce na kierownicy".
  Rozwiązanie: fałszywy moment (MDPS_StrTqSnsrVal w `0x0EA`) — spoofing.
* **Problem 2:** po dłuższym postoju auto nie wznowi samoczynnie — trzeba nacisnąć RES+.
  Rozwiązanie: wstrzyknięcie `CRUISE_BUTTONS = 1` do `0x1CF`.
* **Platforma:** Seeed XIAO ESP32‑C5 (RISC‑V 240 MHz, 8 MB flash, 8 MB PSRAM, Wi‑Fi 6 dual‑band),
  ESP‑IDF v6.0, target `esp32c5`, FreeRTOS 1 kHz.

### Piny (XIAO ESP32‑C5)

| funkcja | GPIO | pin płytki |
|---|---|---|
| CAN1 TX / RX | 1 / 0 | D0 / D1 |
| CAN2 TX / RX | 23 / 24 | D4 / D5 |
| USER_LED | 27 | wbudowana żółta LED |
| USB | 13 / 14 | Type‑C |
| JTAG | 2–5 | pady na spodzie — **nie używać** |
| BOOT | 28 | strapping |

8 MB PSRAM używane na logi CAN (`heap_caps_malloc(..., MALLOC_CAP_SPIRAM)`).

Schemat połączeń (DC-DC 12V→5V, moduły 1051 „CAN Pal", terminacje 120 Ω): [`docs/wiring.svg`](docs/wiring.svg) /
[`docs/wiring.png`](docs/wiring.png), wersja interaktywna: [`docs/schemat.html`](docs/schemat.html) —
opis w [README.md](README.md#schemat-połączeń).

**Antena:** płytka ma złącze **U.FL** (zewnętrzna antena — jest w zestawie). Puste/zle wpięte złącze
= słaby AP = „przeglądarka gubi połączenie" niezależnie od resetów. Warto sprawdzić.

**Zasilanie:** płytka ma ładowarkę LiPo SGM40567 i złącze baterii 3.7 V. **Nie zasilać przez
pin 3V3_OUT** (ma ochronę prądu wstecznego, to wyjście). Przy zasilaniu z 12 V → USB sprawdź
wydajność ładowarki (ESP w piku Wi‑Fi bierze ~350 mA) — w logach były resety `POWERON`.

---

## 2. Protokół CAN — co jest w ramkach

Plik DBC: `hyundai_canfd.dbc` (w katalogu projektu, skopiowany z opendbc).

| ID | nazwa | DLC | uwagi |
|---|---|---|---|
| `0x0EA` | MDPS | 24 B | `MDPS_StrTqSnsrVal` — moment kierownicy (fiz. >0 = w lewo); **to podmieniamy** |
| `0x1A0` | SCC_CONTROL | 32 B | `AccMode` (bajt 8 bity 4‑6), `CRUISE_STANDSTILL` (bajt 9 bit 4), dystans/rel/prędkość obiektu |
| `0x1CF` | CRUISE_BUTTONS | 8 B | `CRUISE_BUTTONS` = bajt 2, bity 0‑2; `ADAPTIVE_CRUISE_MAIN_BTN` = bit 3 (nie kasować) |
| `0x1AA` | CRUISE_BUTTONS_ALT | 16 B | druga wersja przycisków; suma FD; u nas 50 Hz |
| `0x0A0` | WHEEL_SPEEDS | 24 B | `WHL_SpdFLVal` = bajt 8, 14 bit, 0.03125 km/h (dekodowane w 2.7.x, usunięte w 2.8.0) |
| `0x0CB` | LFA_ALT | 24 B | `ADAS_ActvACISta` = bajt 3 dolny nibble (2/3 = ACTIVE) — **na tym aucie nie występuje** |
| `0x12A` | LFA | 16 B | używane w wariancie HDA1 (nasz) |

### Suma kontrolna HKG CAN‑FD (dla 16/24/32 B, **zweryfikowana: 185/185 ramek**)

CRC‑16/XMODEM (poly `0x1021`), **init `0x0000`**, po bajtach 2…koniec, potem adres (LSB, MSB),
na końcu XOR zależny od długości: `8B→0x5F29`, `16B→0x041D`, `24B→0x819D`, `32B→0x9F5B`.
Dla `0x0EA` (24 B) → XOR `0x819D`. Kod: `crc_core()` w `hyundai_canfd_mdps.c`.

**`0x1CF`:** suma w bajcie 0, licznik w górnym nibblu bajtu 1; jej algorytm **nie jest znany**
(sonda 8 kandydatów: 0/200). Nie ma to znaczenia: **kamera nie waliduje tej sumy** — dowód:
przycisk RES wstrzykiwany z nieaktualną sumą wznawia jazdę. Dlatego ramka idzie z oryginalną sumą.

**`0x1AA`:** suma FD zgadza się **200/200** (ten sam algorytm co `0x0EA`, len 16 → `0x041D`).

---

## 3. Architektura firmware (2.8.0)

```
main/
├── main.c              # mostek: 2× TWAI, ISR, kolejki, snapshot, taski CAN, auto‑RES
├── bridge_web_ota.c    # Wi‑Fi AP, httpd, UI, logi CAN w RAM, telemetria 1 Hz, NVS nastaw
├── bridge_web_ota.h
├── hyundai_canfd_mdps.c # logika spoofingu: kalibracja, bramka, rampa, CRC, sonda
├── hyundai_canfd_mdps.h
└── CMakeLists.txt
```

* **Mostek:** `channels[2]`, kolejki 128 ramek, workery prio 18 (`CAN1_TX`/`CAN2_TX`).
  `on_rx` (ISR, IRAM) → `xQueueSendFromISR` → worker → `twai_node_transmit`.
  Ramki `0x0EA` nie wolno zgubić — przy pełnej kolejce wywalamy najstarszą (rescuing).
* **Spoof:** `hyundai_mdps_process_to_camera()` wołane z workera dla ramek `0x0EA`;
  strukturа: kalibracja → bramka → tryb → rampa → zapis 16‑bit `raw+applied` i CRC.
* **Auto‑RES:** `auto_resume_check()` wołane z workera przy każdej ramce `0x1A0` (50 Hz).
  `bridge_web_request_res()` uzbraja na 400 ms; `bridge_btn_try_res()` w ścieżce TX `0x1CF`
  podmienia bajt 2 (mask 0xF8 | 0x01).
* **Telemetria:** `telem_task` 1 Hz → `telem_append()` → pierścień `g_telem[600]` w RAM.
* **NVS (namespace `mdps`, wersja `ver=2`):** add, deadband, timeout, pulse, rearm, mode, auto.
  Po zmianie `NVS_TUNE_VER` stare wpisy są ignorowane i wchodzą domyślne z kodu.
* **HTTP API:** `/api/stats`, `/api/mdps` (POST: enabled, recal, crc, mode, auto, add, deadband,
  timeout, pulse, rearm, defaults), `/api/res`, `/api/mark`, `/api/telemetry.csv`,
  `/api/log?ch=`, `/api/log/clear`.

**Domyślne nastawy (2.8.0):** tryb `floor±` (2), add **180**, deadband **150**, timeout 5000,
pulse 1500, rearm 5000, `auto=1` (propozycja). **Do jazdy z auto‑RES+ ustaw `auto=2`.**

**UI:** `http://192.168.4.1` — AP `IONIQ5_CANFD`, hasło `ioniq5_bridge` (w `main.c`).
Karty: MDPS (ON/OFF/RES test, nastawy, tryb, Zastosuj, Kalibruj zero), Firmware (wersja),
Telemetria (ZNACZNIK, Pobierz CSV, auto RES+), Status (JSON), Logi CAN1/CAN2.
Brak uwierzytelniania — każdy w zasięgu AP może sterować mostkiem.

---

## 4. Historia wersji

| wersja | data | co |
|---|---|---|
| 2.3open | 2026‑12‑05 | stan wyjściowy audytu (CRC init 0xFFFF, OTA, brak web‑spoilerów) |
| — | 12‑05 | **CRC poprawione** na init 0 + XOR; sonda 200/200; usunięte OTA |
| 2.4.0 | 12‑09 | numeracja w CMakeLists, `PROJECT_VER`; NVS `ver=2`; limit 270; `gaps`; `scc_age`; wstrzykiwanie RES |
| 2.5.0 | 12‑09 | auto‑RES: wyzwalacz „poprzednik odjeżdża" (zamiast odliczania); jedno naciśnięcie na postój |
| 2.5.1 | 12‑09 | przełącznik auto w UI + zapis w NVS |
| 2.5.2 | 12‑09 | responsywność: ocena 50 Hz (na ramce SCC), próg 168, potwierdzenie 2 próbek |
| 2.5.3 | 12‑10 | (błędna) blokada RES do czasu znanej sumy — **błąd: modyfikacja przed blokadą** |
| 2.6.0 | 12‑10 | odblokowanie RES; brudna naprawa liczników (`res`), `blk` liczy realnie niewysłane; fix `j.mode` |
| 2.6.1 | 12‑11 | koniec dryfu bazy (adaptacja tylko w trybie `add`); CSV: `mode`, `blk` |
| 2.7.0 | 12‑14 | duży pakiet eksperymentalny: prędkość `0x0A0`, LFA `0x0CB`, telemetria flash (`ota_1`, NVS), sonda sum, dropy per ID, reset reason |
| 2.7.1 | 12‑15 | IRAM na funkcje z ISR, stos `TELEM` 6 KB |
| 2.7.2 | 12‑15 | zapis NVS na osobne zadanie `FLLOG` 8 KB, align sektorów, kolumna `rr` (reset reason) |
| 2.7.3 | 12‑15 | przełącznik flash log w UI |
| **2.8.0** | 12‑16 | **rollback**: usunięty flash‑log, prędkość, LFA, sonda sum, dropy per ID, reset reason — powrót do sprawdzonej bazy |

---

## 5. Kluczowe ustalenia z danych (lekcje)

### 5.1 Spoofing

* **Zero kamery = 4095**, a spoczynkowy sygnał auta to 4062–4110 (dryf). Efektywny moment
  widziany przez kamerę = `(raw + applied) − 4095`.
* **Co się nie udawało:**
  * `add` z bramką 50: przy lekkim łuku realny moment 60–120 zamyka bramkę → napis wraca.
  * Kalibracja zera potrafiła wyuczyć 4010/4098 zamiast ~4096 → bramka stale zamknięta.
  * `add=250` leży na progu „kierowca przejmuje" (250) → myszkowanie.
* **Tryby:**
  * `add` (0) — stale dodaje, tylko gdy bramka otwarta (|delta| ≤ deadband).
  * `floor+` (1) — podnosi do +target; przy d>0 wadliwie dodawał do +250 w łuku w prawo (skok +682) — **odrzucony**.
  * `floor±` (2) — podnosi **|wartość|** do target z zachowaniem znaku, duże wychylenia zostawia.
    `|applied| ≤ target` zawsze. **To jest tryb docelowy.**
* **Brama w trybach floor:** `|raw − 4095| ≥ deadband` → nie ruszamy nic (kamera widzi prawdę).
  Zalecane: add 180, deadband 150. To najlepszy wg subiektywnej oceny (SPOOF ~64–73 % czasu).
* **Dryf bazy:** adaptacja `+1/s` w stronę raw dryfowała o 20–60 jednostek na przejazd.
  Naprawione w 2.6.1: adaptacja **tylko w trybie `add`**.
* **Myszkowanie pasa** — nierozstrzygnięte. Było odczuwalne w `floor+` i `floor±` (przeciwne znaki),
  więc najpewniej nie od znaku. Do sprawdzenia: ten sam odcinek z **OFF** na spoofingu.

### 5.2 Auto‑RES+

* **Jedno naciśnięcie RES uzbraja system na ~2–3 s**; kolejne naciśnięcie **podnosi prędkość zadaną**
  — dlatego absolutnie nie wolno powtarzać RES (błąd 2.5.2: dawkowanie co 1,5 s → „Sprawdź układ SCC").
* **Wyzwalacz czasowy był beznadziejny**: `CRUISE_STANDSTILL` od kamery pojawia się ~3 s po
  zatrzymaniu, czyli dokładnie gdy wyskakuje komunikat. Dlatego wyzwalaczem jest
  **`obj_rel_dm_s > 168`** (poprzednik ruszył) przy `standstill`, ACC aktywnej, poprzedniku > 2 m,
  danych < 300 ms i postoju ≥ 3 s.
* **Potwierdzenie 2 próbek** (przy 50 Hz = 40 ms) chroni przed szumem; `rel` w spoczynku ~164.
* **Jedno naciśnięcie na postój**; licznik resetuje się, gdy `standstill → 0`.
* **Błąd 2.5.3:** `data[2]` było modyfikowane **przed** sprawdzeniem blokady, a `return false`
  nie cofał zmiany — ramka szła mimo „blokady", a `res` nie rosło. Naprawione w 2.6.0
  (kolejność: sprawdź → zmodyfikuj → policz sumę (jeśli znana) → `res++` → wyślij).
* **Suma `0x1CF` nie jest walidowana** — potwierdzone działającym przyciskiem w UI.
  Nie ma potrzeby jej znać.
* **Prawdziwe potwierdzenie:** `res=1` + auto ruszyło w tej samej sekundzie co odjazd poprzednika
  (np. telemetry (24): t=436 RES, t=437 standstill=0).

### 5.3 Strumień i resety

* **`gaps`** = przerwy licznika `0x0EA` (kamera je widzi jako zgubioną ramkę). W stabilnych
  przejazdach **0**. 
* Ochrona `0x0EA`: przy pełnej kolejce wylatuje najstarsza ramka, a MDPS wchodzi. `fail_retry_cnt=10`.
* **`drop`** prawie zawsze rośnie przy **pobieraniu CSV** (Wi‑Fi/httpd) — nie w czasie jazdy.
* **INT_WDT (interrupt watchdog, 300 ms):** przyczyna regresu 2.7.x. Długie kasowanie sektora flash
  (`esp_partition_erase_range` w pierścieniu, NVS commit) wyłącza przerwania na > 300 ms.
  Objaw: resety w wielokrotnościach 30 s (zapis NVS co 30 s) / 64 s (kasowanie sektora).
  Nie pomogły: IRAM na funkcje ISR, większy stos, osobne zadanie NVS. **Winowajcą jest sam zapis flash.**
* **`POWERON` (rr=1)** w logach — zaniki zasilania (osobna sprawa: ładowarka/5 V/akumulator).
* **`USB` (rr=11)** — reset przez peryferium USB (podłączenie kabla).
* **Kamera:** `lfa_age` ~70 s — `0x0CB` nie przychodzi na tym aucie (wariant HDA1, `0x12A`).
  `lfa_only` nigdy nie zadziała — nie używać.

---

## 6. Co zostało usunięte i dlaczego

| funkcja (wersja) | powód usunięcia |
|---|---|
| telemetria na flash `ota_1` + NVS (2.7.0) | **INT_WDT → resety mostka → błąd SCC** |
| dekodowanie prędkości `0x0A0`, `vmax`, warunek prędkości w auto‑RES (2.7.0) | niepotrzebne, niezweryfikowane; auto‑RES i tak opiera się na `standstill` |
| LFA `0x0CB`, `lfa_only` (2.7.0) | sygnału nie ma na tym aucie |
| reset reason + licznik startów w NVS (2.7.0) | zapis NVS przy starcie; zbyteczne |
| dropy per ID, watchdog strumienia (2.7.0) | diagnostyka, niepotrzebna w bazie |
| sonda sum 0x1CF/0x1AA „suma + stała" (2.7.0) | nie przyniosła wyniku; 0x1CF i tak nie jest walidowane |
| przełącznik *flash log* / przycisk *Pobierz CSV flash* (2.7.2/2.7.3) | razem z telemetrią flash |
| **OTA** | usunięte już w 2.4 (bezpieczeństwo; aktualizacja tylko po USB/UART) |

Poza kodem (2.8.0): w NVS zostają stare klucze `fllog`, `vmax`, `lfao` — nic ich nie czyta. Można
zignorować.

---

## 7. Otwarte tematy / następne kroki

1. **Myszkowanie pasa** — przejazd z **OFF** na tym samym odcinku; potem `add` vs `floor±`.
   Jeśli OFF też myszkuje → to LFA auta, nie mostek.
2. **Telemetria na flash — dopiero z bezpiecznym zapisem:**
   możliwe kierunki: zapis paczkami tylko przy postoju/wyłączonym zapłonie, bufor w PSRAM
   i zrzut rzadko, albo brak zapisu pozycji w NVS (i tak tracimy tylko precyzję). Uwaga na
   INT_WDT od kasowania sektorów.
3. **Stan LFA z `0x12A`** (HDA1) — jeśli kiedyś chcemy `lfa_only`.
4. **`0x1CF` vs `0x1AA`** — DBC (opendbc) używa `CRUISE_BUTTONS_ALT` (0x1AA) jako przycisków,
   a nasze wstrzyknięcie do `0x1CF` działa. Do ustalenia, czy kamera czyta oba.
5. **Uwierzytelnianie UI** — dziś każdy w zasięgu AP może włączyć spoofing/wysłać RES.
6. **`pulses`** („Impulsy") w trybie `floor±` liczy się nieregularnie (zależy od ścieżki bramki) —
   tylko kosmetyka.
7. **Zasilanie i antenna U.FL** — sprawdzić, jeśli wrócą „POWERON"/utrata Wi‑Fi.

---

## 8. Środowisko budowania i wgrywania

```powershell
$env:IDF_PATH = "C:\Espressif\v6.0\esp-idf"
$env:IDF_TOOLS_PATH = "C:\Espressif\tools"
$env:IDF_PYTHON_ENV_PATH = "C:\Espressif\tools\python\v6.0\venv"
$env:ESP_IDF_VERSION = "6.0.0"
$env:PATH += ";C:\Espressif\tools\riscv32-esp-elf\esp-15.2.0_20251204\riscv32-esp-elf\bin;C:\Espressif\tools\ninja\1.12.1;C:\Espressif\tools\cmake\4.0.3\bin;C:\Espressif\tools\ccache\4.12.1;C:\Espressif\tools\python\v6.0\venv\Scripts"
Set-Location "C:\Users\marce\Downloads\ioniq5\esp32\v2.3open"
& "C:\Espressif\tools\python\v6.0\venv\Scripts\python.exe" "C:\Espressif\v6.0\esp-idf\tools\idf.py" build
```

* Wgrywanie: `idf.py app-flash` (port COM). Partition table: `nvs 0x9000/0x6000`,
  `otadata 0xF000/0x2000`, `ota_0 0x20000/0x360000`, `ota_1 0x380000/0x360000` (nieużywana).
* `sdkconfig`: `CONFIG_ESPTOOLPY_FLASHSIZE_8MB`, `SPIRAM`, `LWIP_MAX_SOCKETS=16`,
  `HTTPD_MAX_REQ_HDR_LEN=2048`, `FREERTOS_HZ=1000`, `TWAI_ISR_IN_IRAM=y`, OTA rollback usunięty.
* `idf.py build` czasem kończy się exit 1 przez `ESP_ROM_ELF_DIR` (gdbinit) **po** udanym linku —
  powtórny build (no‑op) daje exit 0.

---

## 9. Protokół zbierania danych do analizy

* **Telemetria 1 Hz** — pierścień 600 próbek (10 min) w RAM. Po zdarzeniu pobierz CSV w ciągu
  10 minut (`Pobierz CSV`), bo pierścień się nadpisze.
* **Kolumny CSV (2.8.0):**
  `t_s, gate, flags, raw, base, delta, applied, pulses, standstill, acc_mode, obj_sta,
  obj_dist_dm, obj_rel_dm_s, can1_rx, can2_drop, can2_txfail, mdps_gaps, res, mode, blk`
  * `gate`: 0=DISABLED 1=CALIBRATING 2=HANDS_ON 3=WAITING 4=SPOOFING
  * `flags`: bit0=znacznik (ZNACZNIK), bit1=halted, bit2=enabled, bit3=auto
  * `obj_rel`: surowe 0.1 m/s z offsetem −164 (164 = 0.0; 168 = +0.4 m/s)
  * `standstill` z `0x1A0`; `mode` = tryb (0 add, 1 floor+, 2 floor±); `blk` = uzbrojenia bez ramki
* **`ZNACZNIK`** (przycisk) dodaje wiersz z flagą bit0 — oznaczaj ciekawe momenty.
* **Zrzut UI** — MHT (zapis strony) zawiera pełny JSON `/api/stats` (w tym licznik dropów,
  `reset_name`, `boots`, `btn`).
* **Weryfikacja „czy mostek resetował się"** — w CSV `t_s` rośnie monotonicznie (w RAM pierścieniu
  restart widać jako skok t_s w dół; od 2.8.0 nie ma kolumny `rr`, więc liczy się t_s).
* Analiza: kolumny 3–6 bajtów; typowe wzórce — szukaj `rel > 168` przy `standstill=0` (odjazd),
  `gaps` > 0 (przerwy licznika), `drop` w trakcie jazdy (nie przy pobieraniu).

---

## 10. Pliki i dane (gdzie czego szukać)

| co | gdzie |
|---|---|
| firmware | `…\v2.3open\build\ioniq5_canfd_bridge.bin` |
| źródła | `…\v2.3open\main\*.c`, `*.h` |
| DBC | `…\v2.3open\hyundai_canfd.dbc` |
| audyt | `…\v2.3open\AUDYT.md` |
| specyfikacja kamery | `…\default-workspace\Hyundai_99211-GI010_CANFD_specyfikacja.md` |
| logi telemetrii | `C:\Users\marce\Downloads\Mobile Devices\telemetry*.csv` |
| zrzuty UI | `…\Mobile Devices\IONIQ 5 CAN-FD Bridge (*).mht` |

---

## 11. Wnioski ogólne (do zapamiętania)

* Nie wolno mieszać **pomiaru** z **działaniem**: licznik, który nie odzwierciedla faktycznej
  wysyłki (2.5.3), potrafi zmylić na dwa dni.
* Na mostku, który pracuje w czasie jazdy, **żadnych zapisów do flash** — długie kasowanie blokuje
  przerwania i resetuje ESP (INT_WDT).
* Wyzwalacze czasowe `standstill` są spóźnione o ~3 s; zdarzenia (odjazd poprzednika) są lepsze.
* RES+ to **jedno** naciśnięcie; powtórzenia zmieniają prędkość zadaną.
* Zmiana domyślnych nastaw w kodzie wymaga wersjonowania NVS, inaczej urządzenie z zapisanymi
  wartościami nigdy ich nie zobaczy.
* Każda wersja = nowy numer (`PROJECT_VER`) w UI i w logu startowym.
