#include "hyundai_canfd_mdps.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_log.h"
#include <stdlib.h>
#include <inttypes.h>

static const char *TAG = "MDPS";

static DRAM_ATTR volatile bool spoof_enabled = (ENABLE_TORQUE_SPOOFING != 0);
static DRAM_ATTR volatile bool reset_timer_pending = false;
static DRAM_ATTR volatile bool in_pulse = false;
static DRAM_ATTR volatile bool calibrating = false;
static DRAM_ATTR volatile uint32_t last_activity_ms = 0;
static DRAM_ATTR volatile uint32_t phase_start_ms = 0;
static DRAM_ATTR volatile uint32_t pulse_count = 0;

static DRAM_ATTR volatile int32_t raw_val = -1;
static DRAM_ATTR volatile int32_t baseline = 4095;
static DRAM_ATTR volatile int32_t last_spoof_raw = -1;
static DRAM_ATTR volatile uint8_t gate = MDPS_GATE_CALIBRATING;

static DRAM_ATTR volatile int32_t cal_sum = 0;
static DRAM_ATTR volatile uint32_t cal_n = 0;
static DRAM_ATTR volatile int32_t cal_min = 0;
static DRAM_ATTR volatile int32_t cal_max = 0;
static DRAM_ATTR volatile uint32_t cal_try = 0;
static DRAM_ATTR volatile int32_t applied = 0;   /* ile jedn. aktualnie dodajemy (rampa) */
static DRAM_ATTR volatile uint32_t adapt_cnt = 0;

/* nastawy - zmieniane z zadania HTTP, czytane z workera mostka */
static DRAM_ATTR volatile int32_t tune_add = SIMULATED_TORQUE_ADD;
static DRAM_ATTR volatile int32_t tune_deadband = TORQUE_DEADBAND;
static DRAM_ATTR volatile uint32_t tune_timeout = HANDS_OFF_TIMEOUT_MS;
static DRAM_ATTR volatile uint32_t tune_pulse = PULSE_DURATION_MS;
static DRAM_ATTR volatile uint32_t tune_rearm = PULSE_REARM_MS;

#define CRC_PROBE_FRAMES 200U

/* wybor wariantu sumy kontrolnej - rozstrzygany na podstawie ramek z auta */
static DRAM_ATTR volatile bool crc_auto = true;
static DRAM_ATTR volatile uint8_t crc_mode = 0;
static DRAM_ATTR volatile uint32_t crc_hits_a = 0;
static DRAM_ATTR volatile uint32_t crc_hits_b = 0;
static DRAM_ATTR volatile uint32_t crc_probe = 0;

/* 0 = dodawanie, 1 = podloga */
static DRAM_ATTR volatile int32_t tune_mode = 0;

static inline uint32_t IRAM_ATTR get_time_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static uint16_t IRAM_ATTR crc16_ccitt_step(uint16_t crc, uint8_t data)
{
    crc ^= (uint16_t)data << 8;
    for (uint8_t i = 0; i < 8; i++) {
        crc = (crc & 0x8000U) ? ((crc << 1) ^ 0x1021U) : (crc << 1);
    }
    return crc;
}

/* Suma kontrolna HKG CAN-FD w dwoch wariantach - ktory jest prawdziwy, rozstrzyga
 * samo auto: wariant A (opendbc hkg_can_fd_checksum) to init 0x0000 + koncowy XOR
 * zalezny od dlugosci (24 B -> 0x819D); wariant B to klasyczne CRC-CCITT-FALSE
 * (init 0xFFFF, bez XOR), czyli to, co bylo w kodzie wczesniej.
 *
 * hyundai_mdps_crc_observe() liczy oba na KAZDEJ odebranej ramce 0x0EA i porownuje
 * z suma, ktora wpisalo auto. Wygrywa wariant zgodny z rzeczywistoscia - bez zgadywania.
 *
 * Wektor kontrolny dla wariantu A: 24 B {00 00 5A 00*7 FF 0F 00*13}, ID 0x0EA -> 0x2E6A. */
static uint16_t IRAM_ATTR crc_core(const uint8_t *data, uint8_t len, uint32_t msg_id, uint8_t mode)
{
    uint16_t crc = (mode == 0) ? 0x0000U : 0xFFFFU;
    for (uint8_t i = 2; i < len; i++) {
        crc = crc16_ccitt_step(crc, data[i]);
    }
    crc = crc16_ccitt_step(crc, (uint8_t)(msg_id & 0xFFU));
    crc = crc16_ccitt_step(crc, (uint8_t)((msg_id >> 8) & 0xFFU));

    if (mode == 0) {
        switch (len) {
        case 8:  crc ^= 0x5F29U; break;
        case 16: crc ^= 0x041DU; break;
        case 24: crc ^= 0x819DU; break;
        case 32: crc ^= 0x9F5BU; break;
        default: break;
        }
    }
    return crc;
}

static uint16_t IRAM_ATTR hyundai_canfd_crc(const uint8_t *data, uint8_t len, uint32_t msg_id)
{
    return crc_core(data, len, msg_id, crc_mode);
}

void IRAM_ATTR hyundai_mdps_crc_observe(const uint8_t *data, uint8_t len)
{
    if (!data || len < 4 || len > 64 || crc_probe >= CRC_PROBE_FRAMES) {
        return;
    }
    uint16_t got = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
    if (crc_core(data, len, HYUNDAI_ID_MDPS, 0) == got) {
        crc_hits_a++;
    }
    if (crc_core(data, len, HYUNDAI_ID_MDPS, 1) == got) {
        crc_hits_b++;
    }
    crc_probe++;

    if (crc_probe == CRC_PROBE_FRAMES && crc_auto) {
        /* rozstrzygniecie tylko przy wyraznej przewadze, zeby nie zmieniac trybu
         * na podstawie przypadkowego dopasowania */
        if (crc_hits_a >= (CRC_PROBE_FRAMES * 9U / 10U) && crc_hits_a > crc_hits_b * 3U) {
            crc_mode = 0;
        } else if (crc_hits_b >= (CRC_PROBE_FRAMES * 9U / 10U) && crc_hits_b > crc_hits_a * 3U) {
            crc_mode = 1;
        }
    }
}

void hyundai_mdps_set_mode(int32_t mode)
{
    tune_mode = (mode == 1) ? 1 : (mode == 2) ? 2 : 0;
    applied = 0;
    adapt_cnt = 0;
}

void hyundai_mdps_set_crc_mode(int32_t mode)
{
    if (mode < 0) {
        crc_auto = true;
        return;
    }
    crc_auto = false;
    crc_mode = (mode == 1) ? 1 : 0;
}

/* Test przy starcie: zla suma = ramki odrzucane przez odbiorcow, a bez tego testu
 * blad jest niewidoczny (w logu widac tylko brak reakcji ukladu kierowniczego). */
static void mdps_crc_selftest(void)
{
    static const uint8_t probe[24] = {
        0x00, 0x00, 0x5A, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xFF, 0x0F, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    uint16_t crc = hyundai_canfd_crc(probe, (uint8_t)sizeof(probe), HYUNDAI_ID_MDPS);
    if (crc != 0x2E6AU) {
        ESP_LOGE(TAG, "CRC self-test FAILED: 0x%04X != 0x2E6A - spoofed frames will be rejected",
                 crc);
    }
}

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void hyundai_mdps_init(void)
{
    spoof_enabled = (ENABLE_TORQUE_SPOOFING != 0);
    reset_timer_pending = false;
    in_pulse = false;
    pulse_count = 0;
    raw_val = -1;
    last_spoof_raw = -1;
    baseline = BASE_NOMINAL;
    cal_sum = 0;
    cal_n = 0;
    cal_min = 0;
    cal_max = 0;
    cal_try = 0;
    applied = 0;
    calibrating = true;
    gate = MDPS_GATE_CALIBRATING;
    last_activity_ms = get_time_ms();
    phase_start_ms = last_activity_ms;
    tune_add = SIMULATED_TORQUE_ADD;
    tune_deadband = TORQUE_DEADBAND;
    tune_timeout = HANDS_OFF_TIMEOUT_MS;
    tune_pulse = PULSE_DURATION_MS;
    tune_rearm = PULSE_REARM_MS;
    tune_mode = MDPS_DEFAULT_MODE;
    mdps_crc_selftest();
}

void hyundai_mdps_set_enabled(bool enabled)
{
    spoof_enabled = enabled;
    if (enabled) {
        reset_timer_pending = true;
    } else {
        in_pulse = false;
        applied = 0;
        gate = MDPS_GATE_DISABLED;
    }
}

bool hyundai_mdps_is_enabled(void)
{
    return spoof_enabled;
}

void hyundai_mdps_tune(int32_t add, int32_t deadband, int32_t timeout_ms,
                       int32_t pulse_ms, int32_t rearm_ms)
{
    if (add >= 0) {
        /* 270 = max_torque z HYUNDAI_CANFD_STEERING_LIMITS (safety model opendbc).
         * Wczesniej przyjmowalismy do 2000, czyli pole czujnika moglo zadeklarowac
         * +5 Nm - wartosc fizycznie nieprawdopodobna. */
        tune_add = clamp_i32(add, 0, 270);
    }
    if (deadband >= 0) {
        tune_deadband = clamp_i32(deadband, 0, 500);
    }
    if (timeout_ms >= 0) {
        tune_timeout = (uint32_t)clamp_i32(timeout_ms, 500, 60000);
        reset_timer_pending = true;   /* nowy timeout liczymy od teraz */
    }
    if (pulse_ms >= 0) {
        tune_pulse = (uint32_t)clamp_i32(pulse_ms, 0, 60000);
    }
    if (rearm_ms >= 0) {
        tune_rearm = (uint32_t)clamp_i32(rearm_ms, 0, 60000);
    }
}

void hyundai_mdps_recalibrate(void)
{
    cal_sum = 0;
    cal_n = 0;
    cal_min = 0;
    cal_max = 0;
    cal_try = 0;
    applied = 0;
    calibrating = true;
    gate = MDPS_GATE_CALIBRATING;
    in_pulse = false;
}

void hyundai_mdps_get_status(hyundai_mdps_status_t *out)
{
    if (!out) {
        return;
    }
    out->enabled = spoof_enabled;
    out->pulse_active = in_pulse;
    out->spoof_pulses = pulse_count;
    out->last_raw_torque = raw_val;
    out->baseline = baseline;
    out->delta = (raw_val >= 0) ? (raw_val - baseline) : 0;
    uint32_t now = get_time_ms();
    out->idle_ms = now - last_activity_ms;
    out->gate = gate;
    out->last_spoof_raw = last_spoof_raw;
    out->applied = (int16_t)applied;
    out->add = tune_add;
    out->deadband = tune_deadband;
    out->timeout_ms = tune_timeout;
    out->pulse_ms = tune_pulse;
    out->rearm_ms = tune_rearm;
    out->crc_mode = crc_mode;
    out->crc_a = crc_hits_a;
    out->crc_b = crc_hits_b;
    out->crc_probe = crc_probe;
    out->mode = tune_mode;
}

bool IRAM_ATTR hyundai_mdps_process_to_camera(uint32_t msg_id, uint8_t *data, uint8_t len)
{
    if (msg_id != HYUNDAI_ID_MDPS || len < 12 || !data) {
        return false;
    }

    uint32_t now = get_time_ms();
    if (reset_timer_pending) {
        last_activity_ms = now;
        phase_start_ms = now;
        reset_timer_pending = false;
        in_pulse = false;
    }

    /* opendbc hyundai_canfd.dbc: MDPS_StrTqSnsrVal : 80|13@1+ (1,-4095)
     * Bity 80..92 (little-endian): bajt 10 (bity 0..7) + 5 dolnych bitow bajtu 11 (bity 8..12) */
    uint16_t raw = (uint16_t)data[10] | (((uint16_t)(data[11] & 0x1FU)) << 8);
    raw_val = (int32_t)raw;

    /* --- kalibracja zera ---
     * Bierzemy 256 ramek, ale akceptujemy okno tylko wtedy, gdy sygnal w nim
     * nie "chodzil" (rozstep <= CAL_SPREAD_MAX). W praktyce: przy zapłonie z
     * rekami na kierownicy srednia wychodzi przesunieta (widziano base=4010
     * przy prawdziwym zerze 4096), a wtedy bramka stoi na HANDS_ON i spoofing
     * nie odpala ani razu. Po 3 nieudanych probach bierzemy srednia przycieta
     * do BASE_NOMINAL +/- BASE_CLAMP. */
    if (calibrating) {
        if (cal_n == 0) {
            cal_min = (int32_t)raw;
            cal_max = (int32_t)raw;
        }
        if ((int32_t)raw < cal_min) cal_min = (int32_t)raw;
        if ((int32_t)raw > cal_max) cal_max = (int32_t)raw;
        cal_sum += (int32_t)raw;
        cal_n++;
        if (cal_n >= CAL_FRAMES) {
            int32_t spread = cal_max - cal_min;
            if (spread <= CAL_SPREAD_MAX || ++cal_try >= CAL_ATTEMPTS) {
                int32_t avg = cal_sum / (int32_t)cal_n;
                baseline = clamp_i32(avg, BASE_NOMINAL - BASE_CLAMP, BASE_NOMINAL + BASE_CLAMP);
                calibrating = false;
                last_activity_ms = now;
                phase_start_ms = now;
                ESP_LOGI(TAG, "Zero: baseline=%" PRId32 " (offset %+" PRId32
                         ", rozstep okna=%" PRId32 ", prob=%" PRId32 ")",
                         baseline, baseline - BASE_NOMINAL, spread, cal_try);
            } else {
                cal_sum = 0;
                cal_n = 0;      /* kierownica w ruchu - powtorz pomiar */
            }
        }
        gate = MDPS_GATE_CALIBRATING;
        return false;
    }

    /* --- decyzja: czy w tej ramce dodajemy moment --- */
    bool want = false;
    int32_t delta = (int32_t)raw - baseline;

    if (!spoof_enabled) {
        in_pulse = false;
        gate = MDPS_GATE_DISABLED;
    } else if (abs(delta) > tune_deadband) {
        /* kierowca pracuje kierownica */
        last_activity_ms = now;
        phase_start_ms = now;
        in_pulse = false;
        gate = MDPS_GATE_HANDS_ON;
    } else if ((uint32_t)(now - last_activity_ms) < tune_timeout) {
        gate = MDPS_GATE_WAITING;
    } else if (tune_pulse == 0) {
        if (!in_pulse) {
            in_pulse = true;
            pulse_count++;                     /* w trybie ciaglym liczymy wejscia */
        }
        gate = MDPS_GATE_SPOOFING;
        want = true;
    } else if (in_pulse) {
        if ((uint32_t)(now - phase_start_ms) < tune_pulse) {
            gate = MDPS_GATE_SPOOFING;
            want = true;
        } else {
            in_pulse = false;                  /* koniec impulsu -> przerwa */
            phase_start_ms = now;
            gate = MDPS_GATE_WAITING;
        }
    } else {
        if ((uint32_t)(now - phase_start_ms) >= tune_rearm) {
            in_pulse = true;
            phase_start_ms = now;
            pulse_count++;
            gate = MDPS_GATE_SPOOFING;
            want = true;
        } else {
            gate = MDPS_GATE_WAITING;
        }
    }

    /* Adaptacja zera: przy SPOOFING przesuwamy baseline o 1 jednostke na sekunde
     * w strone biezacego sygnalu (martwa strefa 3). Wyrownuje to blad kalibracji
     * z zapłonu - w praktyce widziano base=4098 przy spoczynku 4062, czyli 36
     * jednostek bledu, ktore zjadalo margines martwej strefy (50) i obnizalo
     * skuteczna amplitude o te same 36. Kierowca kreci szybciej niz 1 jedn./s,
     * wiec jego moment nie jest wchlaniany - bramka zamyka sie natychmiast. */
    /* Adaptacja zera TYLKO w trybie add. W trybach floor baza nie jest uzywana
     * do liczenia (liczymy od 4095), a "want" potrafi byc true rowniez tam
     * (galaz pulse==0), przez co baza dryfowala o +20..+40 jednostek w czasie
     * jednego przejazdu - co widac w telemetrii jako base 4098 -> 4118. */
    if (want && tune_mode == 0) {
        if (++adapt_cnt >= 100) {              /* ~1 s przy 100 Hz */
            adapt_cnt = 0;
            int32_t d = (int32_t)raw - baseline;
            if (d > 3 && baseline < BASE_ADAPT_MAX) {
                baseline++;
            } else if (d < -3 && baseline > BASE_ADAPT_MIN) {
                baseline--;
            }
        }
    } else {
        adapt_cnt = 0;
    }

    /* Ile jednostek chcemy dodac w tej ramce.
     * Tryb 0 (add):    dodaj stala wartosc, gdy bramka otwarta.
     * Tryb 1 (floor+): podnies male wychylenie do +target (takze ujemne).
     *                  Wada: przy realnym momencie -430 dodawal 682, czyli
     *                  odwracal znak i robil ogromny skok.
     * Tryb 2 (floor±): podnies WARTOSC BEZWZGLEDNA do target, zachowujac znak.
     *                  Duze wychylenie w obie strony zostawiamy w spokoju. */
    int32_t target_applied = 0;
    if (tune_mode == 2) {
        int32_t d = (int32_t)raw - 4095;
        int32_t ad = (d < 0) ? -d : d;
        if (ad >= tune_deadband) {
            /* realny moment juz jest duzy - nie dotykamy, kamera ma widziec prawde */
            gate = MDPS_GATE_WAITING;
            in_pulse = false;
        } else {
            if (d >= 0 && d < tune_add) {
                target_applied = tune_add - d;              /* do +target */
            } else if (d < 0 && -d < tune_add) {
                target_applied = -(tune_add + d);           /* do -target */
            }
            gate = (target_applied != 0) ? MDPS_GATE_SPOOFING : MDPS_GATE_WAITING;
            in_pulse = (target_applied != 0);
        }
    } else if (tune_mode == 1) {
        int32_t d = (int32_t)raw - 4095;
        int32_t ad = (d < 0) ? -d : d;
        if (ad >= tune_deadband) {
            gate = MDPS_GATE_WAITING;
            in_pulse = false;
        } else {
            if (d < tune_add) {
                target_applied = tune_add - d;
            }
            gate = (target_applied > 0) ? MDPS_GATE_SPOOFING : MDPS_GATE_WAITING;
            in_pulse = (target_applied > 0);
        }
    } else if (want) {
        target_applied = tune_add;
    }

    /* Rampa: 10 jednostek na ramke (100 Hz -> 100 jedn. w 100 ms) w gore i w dol.
     * Prawdziwy czujnik momentu nigdy nie skacze o 250 w jednej probce, wiec
     * schodek mogl wygladac dla kamery jak usterka czujnika, a nie jak reka. */
    if (applied < target_applied) {
        applied += RAMP_STEP;
        if (applied > target_applied) applied = target_applied;
    } else if (applied > target_applied) {
        applied -= RAMP_STEP;
        if (applied < target_applied) applied = target_applied;
    }
    if (applied == 0 || tune_add <= 0) {
        return false;                          /* nie ma czego podmieniac */
    }

    int32_t spoofed = (int32_t)raw + applied;
    spoofed = clamp_i32(spoofed, 0, 8189);     /* 8190 = RESERVED, 8191 = Error Indicator */

    uint16_t new_raw = (uint16_t)spoofed & 0x1FFFU;
    data[10] = (uint8_t)(new_raw & 0xFFU);
    data[11] = (uint8_t)((data[11] & 0xE0U) | ((new_raw >> 8) & 0x1FU));
    last_spoof_raw = spoofed;

    uint16_t new_crc = hyundai_canfd_crc(data, len, HYUNDAI_ID_MDPS);
    data[0] = (uint8_t)(new_crc & 0xFFU);
    data[1] = (uint8_t)((new_crc >> 8) & 0xFFU);
    return true;
}
