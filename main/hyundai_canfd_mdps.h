#ifndef HYUNDAI_CANFD_MDPS_H
#define HYUNDAI_CANFD_MDPS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Domyslny stan po resecie: 1 = ON, 0 = OFF */
#define ENABLE_TORQUE_SPOOFING   1

#define HYUNDAI_ID_MDPS          0x0EA

#define HANDS_OFF_TIMEOUT_MS     5000U   /* ile ms bez ruchu kierownicy = "rece off" */
#define PULSE_DURATION_MS        1500U   /* dlugosc impulsu; 0 = spoofing ciagly */
#define PULSE_REARM_MS           5000U   /* przerwa miedzy impulsami */

/* |raw - 4095| ponizej tej wartosci = "rece off" / brak realnego momentu.
 * W trybie floor (domyslnym) to BRAMA: powyzej niej nie ruszamy nic, zeby nie
 * wchodzic w kompetencje LFA. W trybie add to prog wzgledem baseline. */
#define TORQUE_DEADBAND          150

/* Cel podlogi. Bylo 250 = dokladnie prog override, co powodowalo, ze kamera
 * widziala moment na granicy "kierowca przejmuje" i auto myszkowalo. */
#define SIMULATED_TORQUE_ADD     180

/* Domyslny tryb: 0 = add, 1 = floor+ (zawsze w gore), 2 = floor+/- (znak zachowany) */
#define MDPS_DEFAULT_MODE        2

#define BASE_NOMINAL             4096    /* zmierzone zero sygnalu w tym aucie */
#define BASE_CLAMP               32      /* maks. odchylenie wyuczonego zera */
#define CAL_FRAMES               256     /* ile ramek na jedna probe kalibracji */
#define CAL_SPREAD_MAX           24      /* maks. rozstep w oknie, inaczej powtarzamy */
#define CAL_ATTEMPTS             3       /* ile prob, zanim przyjmiemy srednia */
#define RAMP_STEP                10      /* jedn. na ramke (100 Hz = 100 jedn./100 ms) */
#define BASE_ADAPT_MIN           3900    /* granice powolnej adaptacji zera */
#define BASE_ADAPT_MAX           4300

typedef enum {
    MDPS_GATE_DISABLED = 0,
    MDPS_GATE_CALIBRATING,
    MDPS_GATE_HANDS_ON,
    MDPS_GATE_WAITING,
    MDPS_GATE_SPOOFING,
} hyundai_mdps_gate_t;

typedef struct {
    bool enabled;
    bool pulse_active;
    uint32_t spoof_pulses;
    int32_t last_raw_torque;
    /* diagnostyka - to trzeba widziec, zeby wiedziec CZEMU nie dziala */
    int32_t baseline;        /* wyuczone zero sygnalu (4095 + offset auta) */
    int32_t delta;           /* raw - baseline; |delta| <= deadband = rece off */
    uint32_t idle_ms;        /* jak dlugo sygnal jest w martwej strefie */
    uint8_t gate;            /* hyundai_mdps_gate_t - co blokuje / co robi */
    int32_t last_spoof_raw;  /* ostatnia wartosc wpisana do ramki, -1 = nigdy */
    int16_t applied;         /* ile jedn. dodajemy w tej chwili (wartosc rampy) */
    /* nastawy (zmieniane w locie przez /api/mdps) */
    int32_t add;
    int32_t deadband;
    uint32_t timeout_ms;
    uint32_t pulse_ms;
    uint32_t rearm_ms;
    /* suma kontrolna: ktory wariant wygral i ile bylo trafien */
    uint8_t crc_mode;        /* 0 = init 0x0000 + XOR dlugosci, 1 = init 0xFFFF bez XOR */
    uint32_t crc_a;          /* trafienia wariantu A (opendbc) */
    uint32_t crc_b;          /* trafienia wariantu B (klasyczny) */
    uint32_t crc_probe;      /* ile ramek sprawdzono */
    int32_t mode;            /* 0 = dodawanie (add), 1 = podloga (floor) */
} hyundai_mdps_status_t;

void hyundai_mdps_init(void);
void hyundai_mdps_set_enabled(bool enabled);
bool hyundai_mdps_is_enabled(void);
void hyundai_mdps_get_status(hyundai_mdps_status_t *out);

/* Strojenie w locie; wartosci sa ograniczane do bezpiecznych zakresow.
 * Kazdy argument < 0 oznacza "zostaw bez zmian". */
void hyundai_mdps_tune(int32_t add, int32_t deadband, int32_t timeout_ms,
                       int32_t pulse_ms, int32_t rearm_ms);

/* Ponowne wyuczenie zera (auto stoi, rece off, kierownica nieruchomo). */
void hyundai_mdps_recalibrate(void);

/* Probkuje ODEBRANA (niezmodyfikowana) ramke 0x0EA i porownuje oba warianty
 * sumy kontrolnej z tym, co wpisalo auto. Po 200 ramkach wybiera wariant
 * z wieksza liczba trafien. Wolane z ISR - musi byc tanie i bez logowania. */
void hyundai_mdps_crc_observe(const uint8_t *data, uint8_t len);

/* 0 = wariant opendbc, 1 = wariant klasyczny (init 0xFFFF), <0 = auto. */
void hyundai_mdps_set_crc_mode(int32_t mode);

/* 0 = dodawanie (spoofed = raw + add), 1 = podloga (spoofed = max(raw, target)).
 * Podloga rozwiazuje przypadek lekkiego luku: realny moment jest podnoszony
 * tylko do target, wiec nigdy nie przekraczamy progu override. */
void hyundai_mdps_set_mode(int32_t mode);

/* Zwraca true, jesli ramka zostala zmodyfikowana i CRC przeliczone. */
bool hyundai_mdps_process_to_camera(uint32_t msg_id, uint8_t *data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* HYUNDAI_CANFD_MDPS_H */
