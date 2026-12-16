#ifndef BRIDGE_WEB_OTA_H
#define BRIDGE_WEB_OTA_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "esp_twai.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint64_t ts_us;
    uint32_t id;
    uint8_t ch;       /* 0 = CAN1, 1 = CAN2 */
    uint8_t len;
    uint8_t flags;    /* bit0: ext, bit1: fdf, bit2: brs, bit3: rtr, bit4: spoofed */
    uint8_t data[64];
} can_log_entry_t;

typedef struct {
    uint32_t rx, rx_failed, tx_ok, tx_failed, tx_submit_failed;
    uint32_t drop_full, drop_unavailable, drop_stale, drop_invalid;
    uint32_t bus_errors, arbitration_lost, last_error_flags, bus_off, recovered;
    uint32_t unexpected_tx, tx_unconfirmed, tx_timeout, recovery_failed;
    uint32_t mdps_rx;   /* ramki 0x0EA odebrane tym kanalem - wykrywanie odwrotnego wpiecia */
} bridge_web_ch_stats_t;

/* Sygnaly z SCC_CONTROL (0x1A0) - potrzebne do detekcji "poprzednik ruszyl",
 * czyli do automatycznego wznawiania jazdy po postoju. */
typedef struct {
    uint8_t main_acc;      /* MainMode_ACC: ACC w ogole wlaczone */
    uint8_t acc_mode;      /* ACCMode: 0 off, 1 active, 2 gas override */
    uint8_t standstill;    /* CRUISE_STANDSTILL: kamera trzyma auto na postoju */
    uint8_t obj_sta;       /* SCC_ObjSta: status obiektu (0 = brak) */
    int16_t obj_dist_dm;   /* ACC_ObjDist w 0.1 m */
    int16_t obj_rel_dm_s;  /* ACC_ObjRelSpd w 0.1 m/s, offset -164 */
} bridge_web_scc_t;

typedef struct {
    bool started;
    bool halted;
    bool mdps_enabled;
    int state[2];
    bridge_web_ch_stats_t ch[2];
    bridge_web_scc_t scc;
    uint32_t mdps_gaps;      /* przerwy w liczniku 0x0EA widziane na RX */
    uint32_t scc_age_ms;     /* wiek ostatniej ramki SCC_CONTROL */
    /* tryb "propozycja": automatyka ocenia warunki wznowienia, ale NIE wysyla RES */
    bool     auto_ready;     /* warunki spelnione w tej chwili */
    uint32_t auto_count;     /* ile razy warunki zostaly spelnione */
    uint32_t standstill_s;   /* jak dlugo trwa obecny postoj (s) */
    int32_t  auto_mode;      /* 0=off 1=propozycja 2=realne RES */
} bridge_web_snapshot_t;

typedef void (*bridge_web_snapshot_cb_t)(bridge_web_snapshot_t *out, void *ctx);

typedef struct {
    bridge_web_snapshot_cb_t get_snapshot;
    void *cb_ctx;
    const char *ap_ssid;
    const char *ap_pass;
} bridge_web_config_t;

esp_err_t bridge_logger_init(size_t entries_per_channel);
void bridge_logger_push(uint8_t ch, const twai_frame_header_t *header,
                        const uint8_t *data, uint8_t len, bool spoofed);
void bridge_logger_clear(uint8_t ch);
size_t bridge_logger_pop_batch(uint8_t ch, can_log_entry_t *out, size_t max_entries,
                               uint32_t *dropped_out);

/* Uruchamia AP + serwer HTTP (podglad/statystyki/logi). OTA nie jest wspierane:
 * aktualizacja firmware wylacznie przez USB/UART (idf.py flash). */
/* Probkuje odebrana ramke CRUISE_BUTTONS (0x1CF, 8 B) i sprawdza kandydatow na
 * algorytm sumy kontrolnej. Po 200 ramkach wiadomo, ktory jest prawdziwy -
 * potrzebne, zeby moc "nacisnac RES" podmieniajac bajt 2 w locie. */
void bridge_btn_probe(const uint8_t *data, uint8_t len);

/* Reczne zadanie "nacisnij RES+": przy nastepnej przekazanej ramce 0x1CF
 * podstawiamy CRUISE_BUTTONS = 1 (res_accel). Jedno zadanie = jedna ramka. */
void bridge_web_request_res(void);
bool bridge_btn_try_res(uint8_t *data, uint8_t len);
uint32_t bridge_btn_res_count(void);
/* Ile prob wstrzykniecia wstrzymano, bo nie znamy sumy kontrolnej 0x1CF.
 * Wysylanie ramki z nieaktualna suma to jedyna droga do DTC po stronie kamery. */
uint32_t bridge_btn_res_blocked(void);
/* Wygasza uzbrojenie, ktore nie doczekalo sie ramki 0x1CF (zwieksza licznik blk). */
void bridge_btn_res_tick(void);

/* Znacznik "auto: warunki wznowienia spelnione" - trafia do telemetrii z flaga
 * TELEM_F_AUTO. W trybie propozycja nic nie wysylamy, tylko to logujemy. */
void bridge_telemetry_mark_auto(void);

/* Tryb auto-wznowienia: 0 = off, 1 = propozycja (tylko sygnalizacja),
 * 2 = realne RES odswiezane co 2 s, dopoki stoimy za poprzednikiem. */
void bridge_auto_resume_set_mode(int32_t mode);
int32_t bridge_auto_resume_mode(void);

esp_err_t bridge_web_ota_start(const bridge_web_config_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* BRIDGE_WEB_OTA_H */