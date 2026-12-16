# Audyt projektu — mostek CAN-FD na ESP32-C5 (`ioniq5_canfd_bridge`, katalog „v2.3open”)

*English: [AUDIT_EN.md](AUDIT_EN.md) · README: [README.md](README.md) / [README_EN.md](README_EN.md) · Rozwój: [ROZWOJ.md](ROZWOJ.md) / [ROZWOJ_EN.md](ROZWOJ_EN.md)*

**Data audytu:** 2026-12-05
**Audytowany kod:** `CMakeLists.txt`, `main/CMakeLists.txt`, `main/main.c`, `main/bridge_web_ota.c`,
`main/bridge_web_ota.h`, `main/hyundai_canfd_mdps.c`, `main/hyundai_canfd_mdps.h`,
`partitions.csv`, `sdkconfig`, `sdkconfig.defaults`
**Środowisko (z logów budowania):** ESP-IDF v6.0, target `esp32c5`, unicore, 240 MHz, 8 MB flash, 8 MB PSRAM (quad, 40 MHz), FreeRTOS 1 kHz

## 0. Metoda i materiał dowodowy

| Źródło | Co z niego wynika |
|---|---|
| `build/log/idf_py_stdout_output_7608` | pełny build; **zero ostrzeżeń i błędów** dla `main/*.c` |
| `build/log/idf_py_stdout_output_38824` | log startu z COM3: PSRAM 8 MB OK, AP + HTTP wstały, brak panic |
| log startu, linie 136–237 | oba kanały `state=0` (ACTIVE), **`RX=0`, `TXok=0` przez cały czas pracy** |
| `sdkconfig` | secure boot **wyłączony**, flash encryption **wyłączony**, rollback **włączony**, TWDT 5 s |
| specyfikacja HKG CAN-FD (opendbc) | wzorzec sumy kontrolnej `hkg_can_fd_checksum` oraz definicja `BO_ 234 MDPS: 24` |

**Najważniejsze zastrzeżenie:** z logu wynika, że urządzenie **nigdy nie przetworzyło ani jednej ramki** (`RX=0`).
Ścieżka danych (ISR → kolejka → worker → TX) oraz cała logika MDPS **nie mają potwierdzenia działania na magistrali**.
To nie jest zarzut do autora — to fakt, który zmienia wagę znalezisk: błędy w ścieżce danych nie mogły się ujawnić.

---

## 1. Podsumowanie

| Waga | Liczba | Obszar |
|---|---|---|
| **P0 – krytyczne** | 4 | suma kontrolna MDPS, brak fail-safe magistrali, nieuwierzytelnione OTA, brak blokady stanu pojazdu |
| **P1 – wysokie** | 6 | trwały halt bez wyjścia, brak rollbacku, utrata ramek, fałszywy halt, ścieżka OTA, PSRAM w ISR |
| **P2 – średnie** | 10 | współbieżność, stos HTTP, liczniki, obsługa błędów, tuning |
| **P3 – porządkowe** | 8 | include'y, kosmetyka, sdkconfig |

**Ocena ogólna:** kod jest czytelny, konsekwentnie podzielony na moduły, z sensowną obsługą błędów sterownika TWAI
(recovery z „generacją” bus-off, epoch routingu, statystyki). Jak na projekt hobbystyczny — powyżej średniej
pod względem struktury. Ale: **główna funkcja (spoofing MDPS) jest napisana na błędnej sumie kontrolnej**
i w obecnej postaci nie ma prawa zadziałać na pojeździe, a architektura mostka nie ma żadnego toru awaryjnego —
awaria firmware'u rozcina magistralę CAN w samochodzie. Priorytet napraw: **K1 → K2 → K3 → W1/W2**.

---

## 2. Znaleziska krytyczne (P0)

### K1. Błędna suma kontrolna HKG CAN-FD — sfałszowana ramka 0x0EA będzie odrzucona
**Plik:** `main/hyundai_canfd_mdps.c:18-36`, użycie `:123-125`
**Waga:** krytyczna (funkcja nie działa / generuje błąd CRC na magistrali)

Referencyjny algorytm Hyundaia/Kii dla CAN-FD (`hkg_can_fd_checksum`, [opendbc](https://github.com/commaai/opendbc/blob/master/opendbc/car/hyundai/hyundaicanfd.py)):

```python
crc = 0                                  # init 0x0000, NIE 0xFFFF
for i in range(2, len(d)):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
crc = ... (address & 0xFF)               # LSB najpierw
crc = ... ((address >> 8) & 0xFF)
if   len(d) == 8:  crc ^= 0x5F29
elif len(d) == 16: crc ^= 0x041D
elif len(d) == 24: crc ^= 0x819D         # <-- MDPS 0x0EA (BO_ 234 MDPS: 24)
elif len(d) == 32: crc ^= 0x9F5B
```

Kod w projekcie różni się w **dwóch** miejscach:

1. `crc = 0xFFFFU` (`hyundai_canfd_mdps.c:29`) — to CRC-CCITT-FALSE, a HKG używa inicjalizacji `0x0000`.
2. **Brak końcowego XOR zależnego od długości.** Ramka MDPS ma 24 bajty (`BO_ 234 MDPS: 24 SFA` w
   `opendbc/dbc/generator/hyundai/hyundai_canfd.dbc`), więc wymagane jest `crc ^= 0x819D`.

Kolejność bajtów adresu (`id & 0xFF`, potem `id >> 8`) oraz zakres `data[2..len-1]` są **poprawne** — to jedyne
dwa błędy w tym miejscu.

**Dowód liczbowy** (wyliczone dla ramki `00 00 5A 00 00 00 00 00 00 00 FF 0F 00…`, 24 B, ID 0x0EA, torque raw = 4095):

| Implementacja | Wynik |
|---|---|
| obecny kod | `0x407D` |
| poprawnie (HKG/opendbc) | **`0x2E6A`** → `data[0]=0x6A`, `data[1]=0x2E` |

**Skutek:** każda ramka 0x0EA zmodyfikowana przez mostek wychodzi z niezgodną sumą kontrolną. Odbiorcy
(ESC, ICSC, RWA, VPC_C, kamera ADAS) w HKG CAN-FD walidują CHECKSUM — ramka zostanie odrzucona, a w najlepszym
razie pojawi się DTC od błędów CRC na magistrali. Czyli: **spoofing nie działa, a mostek aktywnie „psuje” ruch**,
który wcześniej był poprawny.

**Naprawa** (Załącznik A) + test jednostkowy na wektorze `0x2E6A`.

---

### K2. Brak toru awaryjnego — mostek jest elementem szeregowym magistrali
**Plik:** `main/main.c:69-75` (`route_available`), `:189-195` (`halt_bridge`), `:250-260` (disable w halt),
`:380-387` (halt po błędzie TX), `:116-122` (drop gdy niedostępny)
**Waga:** krytyczna **przy topologii szeregowej** (do potwierdzenia schematem)

Z kodu jednoznacznie wynika topologia „inline”: oba kanały pracują z filtrem przepuszczającym wszystko
(`mask = 0`, `:411-414`), każda ramka z CHx jest przekazywana do CHy, a gdy mostek jest zatrzymany — ramki są
**odrzucane** (`drop_unavailable`), a węzły TWAI są **wyłączane** (`twai_node_disable`).

Konsekwencje, które trzeba nazwać wprost:

* `halt_bridge()` (OTA, błąd TX, timeout, `unexpected_tx`) **rozcina magistralę** — segmenty przestają się widzieć.
* Wyłączony kontroler **przestaje potwierdzać ramki (ACK)** → ECU po odciętej stronie po ~32 nieudanych
  retransmisjach same wchodzą w bus-off i raportują DTC.
* Panic/reboot (a `app_main` używa `ESP_ERROR_CHECK`, `:410-420`, `:442`, `:452-455`, `:482`) = kolejne
  rozcięcie magistrali, do ~2,2 s (patrz pomiar bootowania w §7) — i to w pętli, jeśli błąd jest deterministyczny.
* Brak jakiegokolwiek **bypassu sprzętowego** (przekaźnik/analogowy switch) ani trybu „listen-only + oddanie
  magistrali”.

**Rekomendacja:** tor obejściowy sterowany sprzętowo (GPIO + przekaźnik/analog switch, domyślnie zwarty gdy MCU
nie żyje), watchdog sprzętowy, oraz zasada: *żaden stan firmware'u nie może pozostawić magistrli rozciętej*.
Alternatywnie: mostek nie może być elementem szeregowym — powinien być tapem (jeden transceiver, nasłuch) albo
mieć zewnętrzny bypass.

---

### K3. OTA i API bez uwierzytelniania + brak podpisu obrazu + hasło AP w źródłach
**Plik:** `main/bridge_web_ota.c:300-369` (OTA), `:228-239` (`/api/mdps`), `:26-27` (`main.c` — SSID/hasło)
**Waga:** krytyczna (bezpieczeństwo)

* `POST /api/ota` przyjmuje **dowolny** plik bez tokenu, hasła, sesji czy CSRF. `POST /api/mdps?enabled=1`
  również. Nie ma żadnej autoryzacji.
* Hasło AP jest **zaszytе w źródłach**: `WIFI_AP_PASS "ioniq5_bridge"` (`main.c:27`) i jest jedyną barierą.
* `# CONFIG_SECURE_BOOT is not set`, `# CONFIG_SECURE_FLASH_ENC_ENABLED is not set` — obraz nie jest podpisany
  ani zaszyfrowany, więc każde wgrane firmware jest „prawdziwe” dla bootloadera.
* Skutek: osoba w zasięgu WiFi (np. na parkingu, przy aucie) może **wgrać własny firmware** do urządzenia
  wiszącego na magistrali CAN pojazdu, albo w jednym żądaniu HTTP włączyć/wyłączyć spoofing.

**Rekomendacja (minimum):** losowe hasło AP generowane przy pierwszym starcie i wyświetlane/pokazywane
użytkownikowi, token w nagłówku dla wszystkich `/api/*`, `esp_ota_*` + weryfikacja podpisu (secure boot),
wyłączenie AP poza trybem serwisowym (przycisk), rate-limiting.

---

### K4. Brak jakiejkolwiek blokady stanu pojazdu; spoofing aktywny od rozruchu
**Plik:** `main/hyundai_canfd_mdps.h:12` (`ENABLE_TORQUE_SPOOFING 1`), `main/main.c:482` (web start bez interlocka)
**Waga:** krytyczna (bezpieczeństwo/eksploatacja)

* `ENABLE_TORQUE_SPOOFING 1` → po każdym starcie spoofing jest **włączony**, bez potwierdzenia użytkownika
  i bez możliwości trwałego wyłączenia (stan nie jest zapisywany w NVS; po resecie wraca do ON).
* Emulacja „rąk na kierownicy” (dodanie ±torque do `MDPS_StrTqSnsrVal`) **obchodzi system monitorowania
  obecności rąk** w LKAS/HDA — czyli wyłącza funkcję bezpieczeństwa podczas jazdy.
* OTA (K3) można wywołać **w trakcie jazdy** z telefonu — nie ma sprawdzenia prędkości, stanu zapłonu,
  ani ciszy na magistrali. Połączenie z K2 = utrata segmentu magistrali w ruchu.

**Rekomendacja:** domyślnie **OFF**, stan w NVS, włączanie wyłącznie z fizycznego przycisku/przy zamkniętym
obwodzie + prędkość = 0, OTA tylko przy `v == 0` i braku ruchu na CAN. To nie jest kwestia „higieny kodu”,
tylko odpowiedzialności — urządzenie ingeruje w układ kierowniczy.

---

## 3. Znaleziska wysokie (P1)

### W1. `bridge_halted` to jednokierunkowa zapadka — brak powrotu, brak `/api/reboot`
**Plik:** `main/main.c:65-67`, `:189-195`, `:250-260`; `main/bridge_web_ota.c:307-309`
`halt_bridge()` ustawia `bridge_halted = true` i **nikt nigdy go nie zeruje**; `ota_lock_cb` reaguje tylko na
`lock_for_ota == true` (`:197-203`). Skutek: **nieudane OTA (zerwane WiFi, zły plik, brak miejsca) zostawia
mostek martwy do odłączenia zasilania** — a UI nie ma przycisku restartu. Na pojeździe oznacza to rozciętą
magistralę do następnego cyklu zapłonu.
**Naprawa:** `set_ota_lock(false)` powinien wywoływać procedurę wznowienia (re-enable node'ów + reset `stopped`),
plus `POST /api/reboot` z potwierdzeniem.

### W2. Obraz OTA jest potwierdzany natychmiast → rollback nigdy nie zadziała
**Plik:** `main/main.c:483` → `main/bridge_web_ota.c:427-436`
`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`, ale `bridge_web_ota_confirm_valid_app()` jest wołane ~200 ms po
starcie, zanim cokolwiek sprawdzi, czy nowy obraz faktycznie działa jako mostek. Rollback jest w praktyce
wyłączony: obraz, który się uruchamia, ale nie mostkuje (np. zła konfiguracja CAN, zły pin), zostaje uznany
za poprawny.
**Naprawa:** potwierdzać po „health check” (np. 30 s bez błędu, oba kanały ACTIVE i co najmniej jedna udana
transmisja) albo po jawnym poleceniu z UI; w przeciwnym razie `esp_ota_mark_app_invalid_rollback_and_reboot()`.

### W3. Cicha utrata ramek pod obciążeniem (kolejka > TTL, brak retry)
**Plik:** `main/main.c:19-21` (`BRIDGE_QUEUE_DEPTH 128`, `FRAME_MAX_AGE_MS 50`), `:350-354`, `:116-122`
Kolejka 128 ramek przy 1000 ramek/s to ~128 ms zapasu, ale TTL to 50 ms — czyli w momencie przepełnienia
większość ramek i tak zostanie odrzucona jako przestarzałe. Ramki są **odrzucane bezpowrotnie** (brak retry,
brak priorytetów, brak rozróżnienia ID krytycznych). Dla mostka w pojeździe to ryzyko: gubione ramki to
gubione komunikaty ECU.
**Naprawa:** rozdzielić kolejki/priorytety (np. ID bezpieczeństwa zawsze pierwsze), zmniejszyć głębokość do
~TTL × przepustowość, dodać metrykę „drop per ID” i alarm w UI.

### W4. `unexpected_tx` powoduje trwały halt (fałszywy alarm)
**Plik:** `main/main.c:126-147` (linie 131-134)
Jeśli zdarzenie TX-done przyjdzie z innym wskaźnikiem ramki lub gdy `pending == false` (np. po abortcie
w czasie recovery), mostek **wyłącza się na stałe**. To bardzo ostra reakcja na sytuację, która może być
artefaktem sterownika. Dodatkowo `tx_frame` jest jednym, wielokrotnie używanym obiektem, a dopasowanie odbywa
się po wskaźniku — spóźnione zdarzenie dla ramki N „skonsumuje” stan ramki N+1.
**Naprawa:** dodać licznik/serial ramki w `tx_frame` i porównywać go, a `unexpected_tx` traktować jako
ostrzeżenie (statystyka + LED), nie jako wyłączenie mostka.

### W5. Ścieżka OTA: kilka błędów obsługi
**Plik:** `main/bridge_web_ota.c:300-369`
* `esp_ota_abort(ota_handle)` jest wołane także po **udanym** `esp_ota_end()` (skrót `||` w warunku `:356`):
  jeśli `end` się powiódł, a `set_boot_partition` nie — abort dostaje już zwolniony uchwyt. Należy rozdzielić
  kroki i czyścić `ota_handle`.
* `int remaining = req->content_len;` — brak sprawdzenia, że `content_len > 0` i że nie przekracza rozmiaru
  partycji (3,5 MB); brak weryfikacji, że to obraz **tego** projektu (patrz W2/N7).
* `httpd_resp_send_err(...)` + `return ESP_FAIL` w kilku miejscach — podwójna odpowiedź; handler powinien
  zwracać `ESP_OK` po wysłaniu błędu.
* Brak `esp_ota_mark_app_invalid_rollback_and_reboot()` przy błędzie — użytkownik dostaje „OTA failed",
  ale obraz w `ota_1` może zostać częściowo zapisany.

### W6. Logowanie w ISR do PSRAM: 1,3 MB pierścieni + 80 B kopii na każdą ramkę
**Plik:** `main/bridge_web_ota.c:76-99`, `:101-147`; `main/main.c:20`, `:442`
`LOG_ENTRIES_PER_CH 8192` × ~80 B × 2 kanały = **~1,31 MB w PSRAM**. `bridge_logger_push()` jest wołane
z ISR-a TWAI na **każdą** ramkę i kopiuje 80 B do PSRAM pod spinlockiem. Na 240 MHz z PSRAM 40 MHz quad to
kilka–kilkanaście µs ISR-a na ramkę; przy dużym ruchu (FD 2 Mbit) to realne obciążenie i ryzyko przepełnienia
kolejki sprzętowej. Do tego PSRAM jest niedostępny przy wyłączonym cache — na jednordzeniowym C5 IDF maskuje
przerwania na czas zapisu flasha, więc to nie jest dziś crash, ale to kruche założenie (i `memcpy` w ISR
nie jest w IRAM, mimo `CONFIG_TWAI_ISR_IN_IRAM=y`).
**Naprawa:** pierścień w RAM wewnętrznym, mniejszy (np. 256–512 wpisów/kanał), ewentualnie zapis do PSRAM
przeniesiony do zadania (ISR tylko do kolejki SPSC); `memcpy` zastąpić pętlą IRAM-safe.

---

## 4. Znaleziska średnie (P2)

| # | Miejsce | Problem | Wpływ |
|---|---|---|---|
| S1 | `main.c:457-461` | `twai_node_get_info()` wołane **wewnątrz** `portENTER_CRITICAL` | API sterownika pod spinlockiem: ryzyko blokady/asserta; getter rób poza sekcją |
| S2 | `hyundai_canfd_mdps.c:6-11` | `volatile` zamiast atomików; `mdps_reset_timer_pending` test-and-set z dwóch zadań (worker + HTTP) | zgubione zdarzenie „reset timera”, niespójny stan w UI |
| S3 | `hyundai_canfd_mdps.c:115-117` | clamp `spoofed_raw` do **4095** zamiast 8189 (zakres 13-bit) | dodatek +75 jest obcinany dla raw ≥ 4021, czyli w większości martwej strefy (deadband ±25 wokół 4095 → raw 4070…4120) |
| S4 | `bridge_web_ota.c:241-285` | pętla `while (true)` bez limitu; `batch[32]` = ~2,5 KB na stosie zadania HTTP (6 KB) | blokada jedynego zadania httpd na czas pobierania logów; ryzyko przepełnienia stosu |
| S5 | `bridge_web_ota.c:29-36`, `:192-226` | `snapshot.ota_in_progress` **nigdy nie ustawiane**; JSON używa osobnej zmiennej `g_ota_active` | martwe pole w API, mylące dla klienta |
| S6 | `main.c:498-506` | `faulted` na licznikach **kumulatywnych** (`rx_failed`, `drop_full`, …) | po pierwszym dropie LED miga „awaria” już zawsze; brak resetu liczników |
| S7 | `main.c:410-420`, `:442`, `:452-455`, `:482` | `ESP_ERROR_CHECK` na inicjalizacji | deterministyczny błąd = pętla restartów = powtarzane rozcięcia magistrali; brak degradacji łagodnej |
| S8 | całość | brak testów (choćby CRC) i brak weryfikacji kierunku ruchu | spoof działa tylko na CAN2 (`main.c:364`); jeśli topologia jest odwrotna, „Impulsy: 0” i nikt tego nie zauważy |
| S9 | `main.c:179-187` | `discard_queue()` dolicza do `drop_unavailable` także ramki porzucone przy recovery | mieszanie kategorii w statystykach |
| S10 | `main.c:47-61` | `queue_storage` bez `__attribute__((aligned(8)))` | przy zmianie portu/ABI wyrównanie kolejki statycznej może przestać być gwarantowane |

---

## 5. Znaleziska niskie / porządkowe (P3)

* **N1** `bridge_web_ota.c` używa `PRIu32`/`PRId32` bez `#include <inttypes.h>` — działa tylko dzięki
  tranzytywnym includom (kruche przy zmianie IDF).
* **N2** `sdkconfig.defaults:18` — `CONFIG_BT_ENABLED=n` to niepoprawna forma; poprawnie
  `# CONFIG_BT_ENABLED is not set`. (Zadziałało, ale to nie jest udokumentowana składnia.)
* **N3** `CONFIG_SPIRAM_MEMTEST=y` — z logu: test PSRAM zabiera **1,8 s** bootu (265 ms → 2054 ms).
  Wyłączyć na produkcji.
* **N4** `bridge_web_ota.c:393-396` — `strlcpy` z rzutowaniem na `char *` na pola `uint8_t[32]`; brak
  `ap.ssid_len`; brak `ap_cfg.ap.channel` (arbitralny kanał).
* **N5** `DRAM_ATTR` na `channels[]`/`bridge_lock` (`main.c:63-67`) — nadmiarowe (i tak DRAM).
* **N6** `main.c:64` — `(portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED` to rzutowanie nieprzenośne;
  `channel_ring_t.lock` (`bridge_web_ota.c:96`) inicjalizowany w ten sam sposób.
* **N7** Brak `httpd_register_err_handler`; `max_uri_handlers = 6` przy 6 zarejestrowanych handlerach
  (`bridge_web_ota.c:405`) — zero zapasu.
* **N8** Brak wersji firmware / znacznika czasu kompilacji w UI oraz w `/api/stats` — utrudnia audyt
  „co właściwie jest wgrane”.

---

## 6. Analiza szczegółowa

### 6.1 Ścieżka ramki

```
TWAI ISR (IRAM, prio 3)
  on_rx ──► twai_node_receive_from_isr
        ──► [spinlock] walidacja dlc/fdf+rtr, route_available(), epoch
        ──► bridge_logger_push()  ──► 64 B memcpy ──► pierścień w PSRAM (spinlock)
        ──► xQueueSendFromISR(dest->queue) + notify(dest->worker)
worker (prio 18, „CAN1_TX”/„CAN2_TX”, stos 4 KB)
  service_channel ──► sprawdzenie halt / bus-off / recovery / pending / TTL
                 ──► xQueueReceive
                 ──► hyundai_mdps_process_to_camera() (tylko CH2, TX)
                 ──► twai_node_transmit(timeout 0)
  on_tx (ISR) ──► pending=false, statystyki, notify
```

Maszyna stanów bus-off/recovery (`main.c:239-388`) jest napisana starannie: licznik „generacji”
(`stats.bus_off`) chroni przed wyścigami, jest timeout 1 s na recovery i rozróżnienie „superseded”.
To najmocniejsza część projektu. Słabości: brak wyjścia z `bridge_halted` (W1) i traktowanie
`unexpected_tx` jako wyłączenia (W4).

### 6.2 Dlaczego MDPS nie może działać (K1) — pełny wywód

1. `MDPS` = `BO_ 234` = 0x0EA, DLC 24 (`opendbc/dbc/generator/hyundai/hyundai_canfd.dbc`).
2. `CHECKSUM` : `0|16@1+` — 16 bitów, little-endian, w bajtach 0–1; `COUNTER` w bajcie 2.
3. Sygnał `MDPS_StrTqSnsrVal : 80|13@1+ (1,-4095)` — bity 80–92: bajt 10 (8 bitów) + dolne 5 bitów
   bajtu 11. Kod czyta to poprawnie (`mdps.c:89`), poprawnie zachowuje górne 3 bity bajtu 11 (`& 0xE0`).
4. Suma kontrolna liczy się od bajtu 2 (czyli **z** COUNTER-em) i obejmuje adres 0x0EA (LSB, MSB) oraz
   końcowy XOR `0x819D` dla 24 bajtów.
5. Projekt liczy CRC z inicjalizacją 0xFFFF i **bez** XOR-a → `0x407D` zamiast `0x2E6A`.

Efekt: ramka jest „prawie poprawna”, więc najgroźniejszy scenariusz to nie brak działania, a **DTC błędów
sumy kontrolnej na magistrali** i nieprzewidywalne zachowanie ESC/kamery.

### 6.3 OTA — przepływ i dziury

`POST /api/ota` → `halt_bridge()` → `esp_ota_begin(OTA_WITH_SEQUENTIAL_WRITES)` → pętla `recv`/`esp_ota_write`
(2 KB bufor z heapu) → `esp_ota_end` → `set_boot_partition` → `esp_restart()`.

Dziury: brak auth (K3), brak interlocka (K4), brak rollbacku (W2), brak powrotu po błędzie (W1),
błędna obsługa `abort` po `end` (W5), brak limitu rozmiaru i weryfikacji „to nasz projekt” (W5/N7).

### 6.4 Pamięć i wydajność (z logu startu)

* RAM wewnętrzny: **217 KB + 11 KB** wolne po starcie; `channels[]` zajmuje ~21 KB statycznie
  (2 × 128 × 80 B kolejek) — zostawione w DRAM, co jest poprawne (pisane z ISR).
* PSRAM: 8 MB; pierścienie logów ~1,31 MB (`CONFIG_SPIRAM_USE_CAPS_ALLOC=y` sprawia, że `malloc()`
  **nie** trafia do PSRAM — to dobra decyzja).
* Boot: ~2,2 s do `app_main`, z tego 1,8 s to `SPIRAM_MEMTEST`. Przy rozciętej magistrali każdy reset
  to 2,2 s przerwy — argument za K2 i N3.

---

## 7. Co potwierdza log z urządzenia, a czego nie

**Potwierdzone:** urządzenie startuje poprawnie, PSRAM działa, AP + serwer HTTP wstają, DHCP przydziela adres,
oba kontrolery TWAI wchodzą w stan ACTIVE, pętla statystyk działa, brak panic przez ~230 s.

**Niepotwierdzone (i to jest luka w weryfikacji):** ani jednej ramki CAN (`RX=0`), żadnej transmisji,
żadnego bus-off/recovery, żadnego testu OTA. Wszystkie znaleziska z §2/§3 dotyczą ścieżek, które w logu
mają zero pokrycia.

---

## 8. Plan napraw — kolejność

1. **K1** — poprawić CRC na algorytm HKG + dodać test jednostkowy (wektor `0x2E6A`). To warunek, żeby
   cokolwiek w ogóle działało.
2. **K2** — bypass sprzętowy / fail-safe; usunąć `ESP_ERROR_CHECK` z inicjalizacji mostka.
3. **K3** — token na `/api/*`, losowe hasło AP, podpis obrazu (secure boot).
4. **K4** — spoofing domyślnie OFF, stan w NVS, interlock prędkości dla OTA i spoofingu.
5. **W1/W2** — wznowienie po nieudanym OTA + `/api/reboot`, health-gated potwierdzanie obrazu.
6. **W4/W5** — serial ramki zamiast wskaźnika, uporządkowana obsługa błędów OTA.
7. **W3/W6** — priorytetyzacja i TTL, mniejszy pierścień w RAM wewnętrznym.
8. **P2/P3** — współbieżność MDPS, clamp 8189, stos HTTP 8 KB, porządki.

### Lista kontrolna testów na sprzęcie (obecnie brak jakichkolwiek)

- [ ] Analizator CAN: ramka 0x0EA 24 B w obie strony, weryfikacja CHECKSUM (oczekiwane `0x2E6A` dla wektora z §2).
- [ ] Pomiar latencji mostka (timestamp RX vs TX) przy 10 %, 50 %, 100 % obciążenia; sprawdzić `drop_*`.
- [ ] Bus-off na jednym kanale (odłączenie) → czy recovery wraca i czy drugi kanał nie śledzi w bus-off.
- [ ] Przerwane OTA (odłączenie WiFi w połowie) → czy mostek wraca (dziś: nie) i czy rollback działa.
- [ ] OTA obrazu „działającego, ale nie mostkującego” → czy jest rollback (dziś: nie).
- [ ] Test 24 h: liczniki, stabilność, temperatura, wycieki.
- [ ] Potwierdzenie, że kamera/ESC przyjmuje sfałszowaną ramkę (brak DTC CRC).

---

## 9. Załącznik A — poprawka CRC (gotowa do wklejenia)

```c
/* Suma kontrolna HKG CAN-FD, zgodna z opendbc hkg_can_fd_checksum():
 * init 0x0000, poly 0x1021 (MSB-first), adres LSB→MSB, końcowy XOR zależny od długości. */
static uint16_t IRAM_ATTR hyundai_canfd_crc(const uint8_t *data, uint8_t len, uint32_t msg_id)
{
    uint16_t crc = 0x0000U;                                  /* było: 0xFFFF */
    for (uint8_t i = 2; i < len; i++) {
        crc = crc16_ccitt_step(crc, data[i]);
    }
    crc = crc16_ccitt_step(crc, (uint8_t)(msg_id & 0xFFU));
    crc = crc16_ccitt_step(crc, (uint8_t)((msg_id >> 8) & 0xFFU));

    switch (len) {                                           /* brakowało tego bloku */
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
→ `0x2E6A`, czyli `data[0]=0x6A`, `data[1]=0x2E`.

## 10. Załącznik B — szkic `POST /api/reboot`

```c
static esp_err_t handle_reboot(httpd_req_t *req)
{
    httpd_resp_sendstr(req, "reboot");
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
    return ESP_OK;
}
```
Plus w `ota_lock_cb(false)`: ponowne `twai_node_enable()` obu kanałów, `channel->stopped = false`,
`bridge_halted = false`, `route_epoch++` — żeby nieudane OTA nie zostawiało mostka martwego.

---

## 11. Ograniczenia audytu

* Audyt **statyczny** + analiza logów; nie było dostępu do magistrali CAN, oscyloskopu ani schematu.
* Topologia (szeregowa vs tap) wnioskowana z kodu — K2 wymaga potwierdzenia schematem.
* Nie weryfikowałem sygnałów `MDPS_OutTqVal` / logiki LKAS po stronie kamery; audyt dotyczy tylko
  poprawności ramki i architektury mostka.
* Werdykt o CRC opiera się na referencji opendbc (HKG CAN-FD), która jest sprawdzona w praktyce
  przez openpilot na tych pojazdach.

---

## 12. Status po zmianach (2026-12-05, wdrożenie częściowe)

Wdrożono **tylko** dwie zmiany: naprawę K1 (CRC) oraz usunięcie OTA. Logi, pierścienie w PSRAM,
partycje i pozostałe zachowanie mostka pozostały bez zmian.

### 12.1 Co zmieniono

| Plik | Zmiana |
|---|---|
| `main/hyundai_canfd_mdps.c` | K1: `hyundai_canfd_crc()` — init `0x0000` + końcowy XOR zależny od długości (24 B → `0x819D`). Dodany `mdps_crc_selftest()` wołany z `hyundai_mdps_init()` (wektor `0x2E6A`). S3: clamp torque'a `4095` → `8189` (13 bitów; 8190/8191 to RESERVED/Error Indicator wg DBC). |
| `main/bridge_web_ota.c` | Usunięty `handle_ota_post`, trasa `/api/ota`, `g_ota_active`, `#include esp_ota_ops.h`. UI: karta OTA → karta „Firmware” (wersja + data), `/api/stats` zwraca pole `fw` (N8). `max_uri_handlers` 6 → 5. |
| `main/bridge_web_ota.h` | Usunięte `ota_in_progress`, `set_ota_lock`, `bridge_web_ota_confirm_valid_app()`. |
| `main/main.c` | Usunięte `ota_lock_cb` + wpis `.set_ota_lock`, wywołanie `bridge_web_ota_confirm_valid_app()`. `halt_bridge()` zostaje (używane przy błędzie TX). |
| `main/CMakeLists.txt` | `app_update` → `esp_app_format` w `REQUIRES`. |
| `sdkconfig`, `sdkconfig.defaults` | Usunięte `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`. Partycje **bez zmian**. |

### 12.2 Co to zamyka

**Zamknięte:** K1, K3 (RCE przez OTA), W2 (rollback), W5 (błędy ścieżki OTA), S5 (martwe pole API),
N8 (brak wersji w UI). Częściowo K4 — nie da się już wywołać OTA w trakcie jazdy.

**Nadal otwarte (świadomie):** K2 (brak bypassu magistrali), K4 (spoofing ON po starcie, brak interloków),
W1 (brak wyjścia z `bridge_halted`), W3 (utrata ramek), W4 (`unexpected_tx` → halt), W6, S1–S10, N1–N7.

### 12.3 Weryfikacja

* Build `idf.py build`: **0 ostrzeżeń i błędów** dla `main/*.c`; obraz `0xf2a60` B (972 KB),
  zapas partycji 72 %.
* `build/config/sdkconfig.h`: brak `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` (zostało tylko
  `CONFIG_SOC_BOOTLOADER_ANTI_ROLLBACK_SUPPORTED`, czyli definicja SoC).
* Mapa linkera: brak `handle_ota_post`, `bridge_web_ota_confirm_valid_app`, `set_ota_lock`, `g_ota_active`.
  `libapp_update.a` jest nadal linkowane przez `esp_partition` (zależność IDF), ale **żadna ścieżka
  w firmware nie zapisuje flasha**.
* CRC: implementacja zgodna z `hkg_can_fd_checksum`; wektor kontrolny zweryfikowany niezależnie
  (Python) jako `0x2E6A`.
* **Nie testowano na magistrali CAN** — brak sprzętu w tej sesji.

### 12.4 Jak wgrać

`idf.py flash` (**całość**, nie `app-flash` — zmienił się bootloader i konfiguracja).
Po starcie: w logu **nie może** pojawić się `CRC self-test FAILED`, a `/api/stats` ma zwracać pole `fw`.

### 12.5 Uwaga na przyszłość

Partycja `ota_1` (3,5 MB) jest teraz martwa. Jeśli wróci temat logów trwałych — to jest gotowe miejsce
(dokładnie analiza z §2), bez ruszania rozmiaru aplikacji.
