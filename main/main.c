#include <inttypes.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "hyundai_canfd_mdps.h"
#include "bridge_web_ota.h"

#define CAN1_TX_GPIO GPIO_NUM_1
#define CAN1_RX_GPIO GPIO_NUM_0
#define CAN2_TX_GPIO GPIO_NUM_23
#define CAN2_RX_GPIO GPIO_NUM_24
#define USER_LED_GPIO GPIO_NUM_27
#define BRIDGE_QUEUE_DEPTH 128
#define LOG_ENTRIES_PER_CH 8192U
#define FRAME_MAX_AGE_MS 50U
#define TX_TIMEOUT_MS 100U
#define RECOVERY_TIMEOUT_MS 1000U
#define REPORT_INTERVAL_MS 5000U

#define WIFI_AP_SSID "IONIQ5_CANFD"
#define WIFI_AP_PASS "ioniq5_bridge"

static const char *TAG = "CANFD_BRIDGE";

typedef struct {
    twai_frame_header_t header;
    uint8_t data[64];
    TickType_t received_at;
    uint32_t epoch;
} queued_frame_t;

typedef struct {
    uint32_t rx, rx_failed, tx_ok, tx_failed, tx_submit_failed;
    uint32_t drop_full, drop_unavailable, drop_stale, drop_invalid;
    uint32_t bus_errors, arbitration_lost, last_error_flags, bus_off, recovered;
    uint32_t unexpected_tx;
    uint32_t tx_unconfirmed, tx_timeout, recovery_failed;
    uint32_t mdps_rx;          /* ile ramek 0x0EA przyszlo TYM kanalem (diagnostyka kierunku) */
    TickType_t last_tx_at;
} bridge_stats_t;

typedef struct bridge_channel {
    twai_node_handle_t node;
    struct bridge_channel *peer;
    QueueHandle_t queue;
    StaticQueue_t queue_control;
    uint8_t queue_storage[BRIDGE_QUEUE_DEPTH * sizeof(queued_frame_t)];
    TaskHandle_t worker;
    twai_error_state_t state;
    bool recovering, pending, stopped;
    uint32_t requested_bus_off;
    TickType_t recovery_started, tx_started;
    queued_frame_t tx_item;
    twai_frame_t tx_frame;
    bridge_stats_t stats;
} bridge_channel_t;

static DRAM_ATTR bridge_channel_t channels[2];
static DRAM_ATTR portMUX_TYPE bridge_lock = portMUX_INITIALIZER_UNLOCKED;
static DRAM_ATTR bool bridge_started;
static DRAM_ATTR bool bridge_halted;
static DRAM_ATTR uint32_t route_epoch;

/* Ostatnie zdekodowane SCC_CONTROL (0x1A0) - do telemetrii i przyszlego
 * auto-wznowienia. Aktualizowane w ISR, czytane w zadaniu HTTP. */
static DRAM_ATTR volatile uint8_t scc_main, scc_mode, scc_standstill, scc_obj;
static DRAM_ATTR volatile int16_t scc_dist_dm, scc_rel_dm_s;
static DRAM_ATTR volatile TickType_t scc_last_tick;

/* Ciagnosc licznika 0x0EA: kazda przerwa to dla kamery brakujaca ramka. */
static DRAM_ATTR volatile uint32_t mdps_gaps;
static DRAM_ATTR volatile uint8_t mdps_prev_counter;
static DRAM_ATTR volatile bool mdps_have_prev;

/* --- tryb "propozycja" / auto-wznowienia ----------------------------------
 * Wyzwalacz: POPRZEDNIK ODJEZDZA (obj_rel > +0,5 m/s) przy postoju.
 * NIE liczymy czasu jako wyzwalacza - kamera pokazuje komunikat po ~3 s,
 * a odliczanie w mostku startuje pozniej niz zdarzenie.
 *
 * JEDNO nacisniecie na postój. Powtarzanie RES+ co 1,5 s jest szkodliwe:
 * pierwszy impuls uzbraja, kolejne ZWIĘKSZAJĄ predkosc zadana.
 * Bez poprzednika RES moglby kazac ruszyc do predkosci zadanej, wiec warunek
 * "jest poprzednik" jest obowiazkowy. */
#define AUTO_STANDSTILL_MIN_MS 3000U   /* minimalny postoj przed uzbrojeniem */
#define AUTO_DEPART_DM_S       168     /* +0,4 m/s - poprzednik ruszyl (szum ~164) */
#define AUTO_SCC_MAX_AGE_MS    300U
#define AUTO_MIN_DIST_DM       20      /* > 2,0 m - jest poprzednik */

static DRAM_ATTR volatile int32_t auto_mode = 1;   /* 0=off 1=propozycja 2=realne RES */
static DRAM_ATTR volatile bool auto_ready;
static DRAM_ATTR volatile uint32_t auto_count;
static DRAM_ATTR volatile uint32_t standstill_s;
static TickType_t standstill_since;
static bool standstill_prev;
static uint8_t auto_cond_cnt;
static bool pressed_this_stop;

static void auto_resume_check(void)
{
    /* Wolane z workera mostka przy KAZDEJ przekazanej ramce SCC (0x1A0, 50 Hz),
     * a nie z petli 4 Hz - to bylo glownym zrodlem opoznienia (~250 ms).
     * Potwierdzenie 2 probek kosztuje teraz 40 ms zamiast 500 ms. */
    TickType_t now = xTaskGetTickCount();
    bool st = scc_standstill != 0;

    if (st && !standstill_prev) {
        standstill_since = now;
    }
    if (!st) {
        pressed_this_stop = false;         /* nowy postój = nowa szansa */
    }
    standstill_prev = st;
    standstill_s = st ? (uint32_t)((now - standstill_since) * portTICK_PERIOD_MS) / 1000U : 0;

    uint32_t age_ms = (uint32_t)((now - scc_last_tick) * portTICK_PERIOD_MS);
    bool cond = (auto_mode != 0) && st
                && (age_ms < AUTO_SCC_MAX_AGE_MS)
                && (scc_mode == 1)                 /* ACC aktywne, nie gas override */
                && (scc_obj != 0)
                && (scc_dist_dm > AUTO_MIN_DIST_DM)
                && (standstill_s * 1000U >= AUTO_STANDSTILL_MIN_MS)
                && (scc_rel_dm_s > AUTO_DEPART_DM_S);   /* poprzednik odjezdza */

    if (cond) {
        if (auto_cond_cnt < 3) auto_cond_cnt++;
    } else {
        auto_cond_cnt = 0;
    }
    bool confirmed = (auto_cond_cnt >= 2);

    if (confirmed && auto_mode == 2) {
        if (!pressed_this_stop) {
            pressed_this_stop = true;
            bridge_web_request_res();
            auto_count++;
            bridge_telemetry_mark_auto();
        }
    } else if (confirmed && !auto_ready) {
        auto_count++;
        bridge_telemetry_mark_auto();              /* slad w CSV (zero wysylki) */
    }
    auto_ready = confirmed;
}

void bridge_auto_resume_set_mode(int32_t mode)
{
    auto_mode = (mode == 1) ? 1 : (mode == 2) ? 2 : 0;
    auto_cond_cnt = 0;
}

int32_t bridge_auto_resume_mode(void)
{
    return auto_mode;
}

static bool IRAM_ATTR route_available(void)
{
    return bridge_started && !bridge_halted &&
           channels[0].state != TWAI_ERROR_BUS_OFF &&
           channels[1].state != TWAI_ERROR_BUS_OFF &&
           !channels[0].recovering && !channels[1].recovering;
}

static bool IRAM_ATTR on_rx(twai_node_handle_t node,
                          const twai_rx_done_event_data_t *event, void *ctx)
{
    bridge_channel_t *source = ctx;
    bridge_channel_t *dest = source->peer;
    uint8_t ch_idx = (source == &channels[0]) ? 0U : 1U;
    queued_frame_t item = {0};
    twai_frame_t frame = { .buffer = item.data, .buffer_len = sizeof(item.data) };
    BaseType_t wake = pdFALSE;

    esp_err_t err = twai_node_receive_from_isr(node, &frame);
    portENTER_CRITICAL_ISR(&bridge_lock);
    if (err != ESP_OK) {
        source->stats.rx_failed++;
        portEXIT_CRITICAL_ISR(&bridge_lock);
        return false;
    }
    source->stats.rx++;
    /* Licznik kierunku: po ktorej stronie pojawia sie 0x0EA. Sluzy do wykrycia
     * mostka wpiętego odwrotnie (patrz pole mdps_rx w /api/stats). */
    if (frame.header.id == HYUNDAI_ID_MDPS && !frame.header.ide) {
        source->stats.mdps_rx++;
    }
    if (frame.header.dlc > 15 || (frame.header.fdf && frame.header.rtr)) {
        dest->stats.drop_invalid++;
        portEXIT_CRITICAL_ISR(&bridge_lock);
        return false;
    }
    if (!route_available()) {
        dest->stats.drop_unavailable++;
        portEXIT_CRITICAL_ISR(&bridge_lock);
        return false;
    }
    item.epoch = route_epoch;
    portEXIT_CRITICAL_ISR(&bridge_lock);

    item.header = frame.header;
    item.received_at = xTaskGetTickCountFromISR();

    uint8_t rx_len = frame.header.fdf
        ? twaifd_dlc2len(frame.header.dlc)
        : (frame.header.dlc > 8 ? 8 : frame.header.dlc);
    bridge_logger_push(ch_idx, &frame.header, item.data, rx_len, false);

    /* Samo-diagnoza sumy kontrolnej: porownanie z suma, ktora wpisalo auto.
     * Tylko pierwsze 200 ramek, potem funkcja wychodzi po pierwszym warunku. */
    if (frame.header.id == HYUNDAI_ID_MDPS && !frame.header.ide) {
        hyundai_mdps_crc_observe(item.data, rx_len);

        /* Counter jest w bajcie 2. Sprawdzamy ciaglosc: przerwa = kamera
         * zobaczy skok licznika, czyli dokladnie to, co moze dawac DTC. */
        uint8_t c = item.data[2];
        if (mdps_have_prev && (uint8_t)(c - mdps_prev_counter) != 1U) {
            mdps_gaps++;
        }
        mdps_prev_counter = c;
        mdps_have_prev = true;
    }

    /* SCC_CONTROL 0x1A0 - stan ACC i poprzednika. Dekodowanie jest tanie
     * (~10 operacji na 100 Hz) i tylko dla wlasciwego ID. */
    if (frame.header.id == 0x1A0 && !frame.header.ide && rx_len >= 14) {
        const uint8_t *d = item.data;
        scc_main = (uint8_t)((d[8] >> 2) & 0x01U);
        scc_mode = (uint8_t)((d[8] >> 4) & 0x07U);
        scc_standstill = (uint8_t)((d[9] >> 4) & 0x01U);
        scc_dist_dm = (int16_t)(d[3] | ((uint16_t)(d[4] & 0x07U) << 8));
        scc_rel_dm_s = (int16_t)((d[4] >> 3) | ((uint16_t)(d[5] & 0x0FU) << 5));
        scc_obj = (uint8_t)((d[13] >> 4) & 0x07U);
        scc_last_tick = xTaskGetTickCountFromISR();
    }

    /* Sonda sumy kontrolnej CRUISE_BUTTONS (0x1CF / 0x1AA) - patrz bridge_btn_probe. */
    if ((frame.header.id == 0x1CF || frame.header.id == 0x1AA) && !frame.header.ide) {
        bridge_btn_probe(item.data, rx_len);
    }

    if (xQueueSendFromISR(dest->queue, &item, &wake) != pdTRUE) {
        /* Kolejka pelna. Ramki 0x0EA nie wolno zgubic: przerwa w liczniku MDPS
         * to dla kamery brakujaca ramka i droga do sporadycznego DTC. Wypychamy
         * najstarsza ramke z kolejki, zeby zrobic miejsce dla MDPS. */
        bool rescued = false;
        if (frame.header.id == HYUNDAI_ID_MDPS) {
            queued_frame_t stale;
            if (xQueueReceiveFromISR(dest->queue, &stale, &wake) == pdTRUE) {
                rescued = (xQueueSendFromISR(dest->queue, &item, &wake) == pdTRUE);
            }
        }
        portENTER_CRITICAL_ISR(&bridge_lock);
        dest->stats.drop_full++;
        portEXIT_CRITICAL_ISR(&bridge_lock);
        if (rescued && dest->worker) {
            vTaskNotifyGiveFromISR(dest->worker, &wake);
        }
    } else if (dest->worker) {
        vTaskNotifyGiveFromISR(dest->worker, &wake);
    }
    return wake == pdTRUE;
}

static bool IRAM_ATTR on_tx(twai_node_handle_t node,
                          const twai_tx_done_event_data_t *event, void *ctx)
{
    bridge_channel_t *channel = ctx;
    BaseType_t wake = pdFALSE;
    portENTER_CRITICAL_ISR(&bridge_lock);
    if (event->done_tx_frame != &channel->tx_frame || !channel->pending) {
        bridge_halted = true;
        channel->stats.unexpected_tx++;
    } else {
        channel->pending = false;
        if (event->is_tx_success) {
            channel->stats.tx_ok++;
            channel->stats.last_tx_at = xTaskGetTickCountFromISR();
        } else {
            channel->stats.tx_failed++;
        }
    }
    portEXIT_CRITICAL_ISR(&bridge_lock);
    if (channel->worker) vTaskNotifyGiveFromISR(channel->worker, &wake);
    return wake == pdTRUE;
}

static bool IRAM_ATTR on_state(twai_node_handle_t node,
                             const twai_state_change_event_data_t *event, void *ctx)
{
    bridge_channel_t *channel = ctx;
    BaseType_t wake = pdFALSE;
    portENTER_CRITICAL_ISR(&bridge_lock);
    channel->state = event->new_sta;
    if (event->new_sta == TWAI_ERROR_BUS_OFF) {
        channel->stats.bus_off++;
        channel->recovering = true;
        route_epoch++;
    }
    portEXIT_CRITICAL_ISR(&bridge_lock);
    if (channel->worker) vTaskNotifyGiveFromISR(channel->worker, &wake);
    return wake == pdTRUE;
}

static bool IRAM_ATTR on_error(twai_node_handle_t node,
                             const twai_error_event_data_t *event, void *ctx)
{
    bridge_channel_t *channel = ctx;
    portENTER_CRITICAL_ISR(&bridge_lock);
    if (event->err_flags.arb_lost) channel->stats.arbitration_lost++;
    if (event->err_flags.bit_err || event->err_flags.form_err ||
        event->err_flags.stuff_err || event->err_flags.ack_err) channel->stats.bus_errors++;
    channel->stats.last_error_flags = event->err_flags.val;
    portEXIT_CRITICAL_ISR(&bridge_lock);
    return false;
}

static void discard_queue(bridge_channel_t *channel)
{
    queued_frame_t item;
    uint32_t dropped = 0;
    while (xQueueReceive(channel->queue, &item, 0) == pdTRUE) dropped++;
    portENTER_CRITICAL(&bridge_lock);
    channel->stats.drop_unavailable += dropped;
    portEXIT_CRITICAL(&bridge_lock);
}

static void halt_bridge(void)
{
    portENTER_CRITICAL(&bridge_lock);
    bridge_halted = true;
    route_epoch++;
    portEXIT_CRITICAL(&bridge_lock);
}

static void snapshot_cb(bridge_web_snapshot_t *out, void *ctx)
{
    (void)ctx;
    if (!out) return;
    memset(out, 0, sizeof(*out));
    portENTER_CRITICAL(&bridge_lock);
    out->started = bridge_started;
    out->halted = bridge_halted;
    out->mdps_enabled = hyundai_mdps_is_enabled();
    out->scc.main_acc = scc_main;
    out->scc.acc_mode = scc_mode;
    out->scc.standstill = scc_standstill;
    out->scc.obj_sta = scc_obj;
    out->scc.obj_dist_dm = scc_dist_dm;
    out->scc.obj_rel_dm_s = scc_rel_dm_s;
    out->mdps_gaps = mdps_gaps;
    TickType_t now_ticks = xTaskGetTickCount();
    out->scc_age_ms = (uint32_t)((now_ticks - scc_last_tick) * portTICK_PERIOD_MS);
    out->auto_ready = auto_ready;
    out->auto_count = auto_count;
    out->standstill_s = standstill_s;
    out->auto_mode = auto_mode;
    for (int i = 0; i < 2; i++) {
        out->state[i] = (int)channels[i].state;
        const bridge_stats_t *s = &channels[i].stats;
        out->ch[i].rx = s->rx;
        out->ch[i].rx_failed = s->rx_failed;
        out->ch[i].tx_ok = s->tx_ok;
        out->ch[i].tx_failed = s->tx_failed;
        out->ch[i].tx_submit_failed = s->tx_submit_failed;
        out->ch[i].drop_full = s->drop_full;
        out->ch[i].drop_unavailable = s->drop_unavailable;
        out->ch[i].drop_stale = s->drop_stale;
        out->ch[i].drop_invalid = s->drop_invalid;
        out->ch[i].bus_errors = s->bus_errors;
        out->ch[i].arbitration_lost = s->arbitration_lost;
        out->ch[i].last_error_flags = s->last_error_flags;
        out->ch[i].bus_off = s->bus_off;
        out->ch[i].recovered = s->recovered;
        out->ch[i].unexpected_tx = s->unexpected_tx;
        out->ch[i].tx_unconfirmed = s->tx_unconfirmed;
        out->ch[i].tx_timeout = s->tx_timeout;
        out->ch[i].mdps_rx = s->mdps_rx;
        out->ch[i].recovery_failed = s->recovery_failed;
    }
    portEXIT_CRITICAL(&bridge_lock);
}

static void service_channel(bridge_channel_t *channel, bool *recovery_requested)
{
    TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&bridge_lock);
    bool halted = bridge_halted;
    bool pending = channel->pending;
    bool recovering = channel->recovering;
    twai_error_state_t state = channel->state;
    uint32_t bus_off_generation = channel->stats.bus_off;
    portEXIT_CRITICAL(&bridge_lock);

    if (halted) {
        if (!channel->stopped) {
            if (state != TWAI_ERROR_BUS_OFF) {
                esp_err_t err = twai_node_disable(channel->node);
                if (err != ESP_OK) ESP_LOGE(TAG, "Disable failed: %s", esp_err_to_name(err));
            }
            channel->stopped = true;
            discard_queue(channel);
        }
        return;
    }
    if (state == TWAI_ERROR_BUS_OFF) {
        discard_queue(channel);
        if (!*recovery_requested || channel->requested_bus_off != bus_off_generation) {
            channel->recovery_started = now;
            esp_err_t err = twai_node_recover(channel->node);
            if (err != ESP_OK) {
                portENTER_CRITICAL(&bridge_lock);
                bool superseded = channel->state != TWAI_ERROR_BUS_OFF ||
                    channel->stats.bus_off != bus_off_generation;
                if (!superseded) {
                    channel->stats.recovery_failed++;
                    bridge_halted = true;
                    route_epoch++;
                }
                portEXIT_CRITICAL(&bridge_lock);
            } else {
                channel->requested_bus_off = bus_off_generation;
                *recovery_requested = true;
            }
        } else {
            portENTER_CRITICAL(&bridge_lock);
            now = xTaskGetTickCount();
            if (channel->state == TWAI_ERROR_BUS_OFF &&
                channel->stats.bus_off == bus_off_generation &&
                (TickType_t)(now - channel->recovery_started) >= pdMS_TO_TICKS(RECOVERY_TIMEOUT_MS)) {
                channel->stats.recovery_failed++;
                bridge_halted = true;
                route_epoch++;
            }
            portEXIT_CRITICAL(&bridge_lock);
        }
        return;
    }
    if (recovering) {
        if (twai_node_transmit_wait_all_done(channel->node, 0) != ESP_OK) {
            portENTER_CRITICAL(&bridge_lock);
            if (channel->state != TWAI_ERROR_BUS_OFF &&
                channel->stats.bus_off == bus_off_generation) {
                bridge_halted = true;
                route_epoch++;
            }
            portEXIT_CRITICAL(&bridge_lock);
            return;
        }
        discard_queue(channel);
        portENTER_CRITICAL(&bridge_lock);
        if (channel->state == TWAI_ERROR_BUS_OFF ||
            channel->stats.bus_off != bus_off_generation) {
            portEXIT_CRITICAL(&bridge_lock);
            return;
        }
        if (channel->pending) {
            channel->pending = false;
            channel->stats.tx_unconfirmed++;
        }
        channel->recovering = false;
        channel->stats.recovered++;
        portEXIT_CRITICAL(&bridge_lock);
        *recovery_requested = false;
        return;
    }
    if (pending) {
        portENTER_CRITICAL(&bridge_lock);
        now = xTaskGetTickCount();
        if (channel->pending && !channel->recovering &&
            channel->state != TWAI_ERROR_BUS_OFF &&
            (TickType_t)(now - channel->tx_started) >= pdMS_TO_TICKS(TX_TIMEOUT_MS)) {
            channel->stats.tx_timeout++;
            bridge_halted = true;
            route_epoch++;
        }
        portEXIT_CRITICAL(&bridge_lock);
        return;
    }
    portENTER_CRITICAL(&bridge_lock);
    bool available = route_available();
    portEXIT_CRITICAL(&bridge_lock);
    if (!available) {
        discard_queue(channel);
        return;
    }
    if (xQueueReceive(channel->queue, &channel->tx_item, 0) != pdTRUE) return;
    portENTER_CRITICAL(&bridge_lock);
    now = xTaskGetTickCount();
    if (!route_available() || channel->tx_item.epoch != route_epoch) {
        channel->stats.drop_unavailable++;
        portEXIT_CRITICAL(&bridge_lock);
        return;
    }
    if ((TickType_t)(now - channel->tx_item.received_at) >= pdMS_TO_TICKS(FRAME_MAX_AGE_MS)) {
        channel->stats.drop_stale++;
        portEXIT_CRITICAL(&bridge_lock);
        return;
    }
    channel->pending = true;
    channel->tx_started = now;
    portEXIT_CRITICAL(&bridge_lock);

    uint8_t payload_len = channel->tx_item.header.fdf
        ? twaifd_dlc2len(channel->tx_item.header.dlc)
        : (channel->tx_item.header.dlc > 8 ? 8 : channel->tx_item.header.dlc);

    /* Spoof po ID ramki, nie po numerze kanalu: kazda ramka wychodzaca z mostka
     * jest przekazana z drugiego kanalu, wiec 0x0EA na wyjsciu to zawsze ta sama
     * ramka MDPS - niezaleznie od tego, czy mostek jest wpiety "normalnie" czy
     * odwrotnie. Wczesniej warunek `channel == &channels[1]` powodowal, ze przy
     * odwrotnym wpieciu spoofing nie odpalal ani razu (i cicho nic nie robil). */
    bool spoofed = false;
    if (!channel->tx_item.header.rtr && !channel->tx_item.header.ide &&
        channel->tx_item.header.id == HYUNDAI_ID_MDPS) {
        spoofed = hyundai_mdps_process_to_camera(channel->tx_item.header.id,
                                                  channel->tx_item.data,
                                                  payload_len);
    }

    if (spoofed) {
        uint8_t ch_idx = (channel == &channels[0]) ? 0U : 1U;
        bridge_logger_push(ch_idx, &channel->tx_item.header, channel->tx_item.data,
                           payload_len, true);
    }

    /* Reczne "nacisnij RES+" - podstawia CRUISE_BUTTONS w przekazywanej ramce. */
    if (!channel->tx_item.header.rtr && !channel->tx_item.header.ide &&
        channel->tx_item.header.id == 0x1CF) {
        if (bridge_btn_try_res(channel->tx_item.data, payload_len)) {
            uint8_t ch_idx = (channel == &channels[0]) ? 0U : 1U;
            bridge_logger_push(ch_idx, &channel->tx_item.header, channel->tx_item.data,
                               payload_len, true);
        }
    }

    channel->tx_frame = (twai_frame_t) {
        .header = channel->tx_item.header,
        .buffer = channel->tx_item.data,
        .buffer_len = (channel->tx_item.header.rtr ||
            (!channel->tx_item.header.fdf && channel->tx_item.header.dlc > 8)) ? 0 : payload_len,
    };
    esp_err_t err = twai_node_transmit(channel->node, &channel->tx_frame, 0);
    if (err != ESP_OK) {
        portENTER_CRITICAL(&bridge_lock);
        channel->pending = false;
        channel->stats.tx_submit_failed++;
        portEXIT_CRITICAL(&bridge_lock);
        if (err != ESP_ERR_INVALID_STATE) halt_bridge();
    }

    /* Auto-wznowienie oceniamy na kazdej przekazanej ramce SCC - 50 Hz zamiast
     * 4 Hz daje ~250 ms mniej opoznienia. */
    if (!channel->tx_item.header.ide && channel->tx_item.header.id == 0x1A0) {
        auto_resume_check();
    }
}

static void bridge_worker(void *arg)
{
    bridge_channel_t *channel = arg;
    bool recovery_requested = false;
    while (true) {
        service_channel(channel, &recovery_requested);
        ulTaskNotifyTake(pdTRUE, 1);
    }
}

static void configure_channel(bridge_channel_t *channel, gpio_num_t tx, gpio_num_t rx)
{
    twai_onchip_node_config_t config = {
        .io_cfg = { .tx = tx, .rx = rx, .quanta_clk_out = -1, .bus_off_indicator = -1 },
        .bit_timing = { .bitrate = 500000, .sp_permill = 800 },
        .data_timing = { .bitrate = 2000000, .sp_permill = 750 },
        .fail_retry_cnt = 10,   /* 3 powodowalo trwale gubienie ramek po krotkim
                                 * burstcie bledow - a kazda zgubiona ramka to
                                 * przerwa w liczniku dla odbiorcy */
        .tx_queue_depth = 1,
        .intr_priority = 3,
    };
    ESP_ERROR_CHECK(twai_new_node_onchip(&config, &channel->node));
    twai_mask_filter_config_t filter = { .id = 0, .mask = 0, .is_ext = false };
    ESP_ERROR_CHECK(twai_node_config_mask_filter(channel->node, 0, &filter));
    filter.is_ext = true;
    ESP_ERROR_CHECK(twai_node_config_mask_filter(channel->node, 1, &filter));
    twai_event_callbacks_t callbacks = {
        .on_rx_done = on_rx, .on_tx_done = on_tx,
        .on_state_change = on_state, .on_error = on_error,
    };
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(channel->node, &callbacks, channel));
}

static void report_stats(unsigned index, bridge_stats_t stats, twai_error_state_t state)
{
    ESP_LOGI(TAG, "CAN%u state=%d RX=%" PRIu32 " RXfail=%" PRIu32
             " TXok=%" PRIu32 " TXfail=%" PRIu32 " submitFail=%" PRIu32
             " dropFull=%" PRIu32 " dropOffline=%" PRIu32 " dropOld=%" PRIu32
             " dropInvalid=%" PRIu32 " busErr=%" PRIu32 " flags=0x%" PRIx32
             " busOff=%" PRIu32 " recovered=%" PRIu32 " unconfirmed=%" PRIu32
             " TXtimeout=%" PRIu32 " recoveryFail=%" PRIu32
             " arbLost=%" PRIu32 " unexpectedTX=%" PRIu32,
             index + 1, state, stats.rx, stats.rx_failed, stats.tx_ok, stats.tx_failed,
             stats.tx_submit_failed, stats.drop_full, stats.drop_unavailable,
             stats.drop_stale, stats.drop_invalid, stats.bus_errors, stats.last_error_flags,
             stats.bus_off, stats.recovered, stats.tx_unconfirmed, stats.tx_timeout,
             stats.recovery_failed, stats.arbitration_lost, stats.unexpected_tx);
}

void app_main(void)
{
    gpio_config_t led = { .pin_bit_mask = 1ULL << USER_LED_GPIO, .mode = GPIO_MODE_OUTPUT };
    ESP_ERROR_CHECK(gpio_config(&led));
    ESP_ERROR_CHECK(bridge_logger_init(LOG_ENTRIES_PER_CH));

    channels[0].peer = &channels[1];
    channels[1].peer = &channels[0];
    for (unsigned i = 0; i < 2; i++) {
        channels[i].state = TWAI_ERROR_BUS_OFF;
        channels[i].queue = xQueueCreateStatic(BRIDGE_QUEUE_DEPTH, sizeof(queued_frame_t),
            channels[i].queue_storage, &channels[i].queue_control);
        configASSERT(channels[i].queue);
    }
    configure_channel(&channels[0], CAN1_TX_GPIO, CAN1_RX_GPIO);
    configure_channel(&channels[1], CAN2_TX_GPIO, CAN2_RX_GPIO);
    for (unsigned i = 0; i < 2; i++) {
        ESP_ERROR_CHECK(twai_node_enable(channels[i].node));
        twai_node_status_t status = {0};
        portENTER_CRITICAL(&bridge_lock);
        esp_err_t err = twai_node_get_info(channels[i].node, &status, NULL);
        channels[i].state = status.state;
        portEXIT_CRITICAL(&bridge_lock);
        ESP_ERROR_CHECK(err);
    }

    hyundai_mdps_init();

    for (unsigned i = 0; i < 2; i++) {
        BaseType_t created = xTaskCreate(bridge_worker, i ? "CAN2_TX" : "CAN1_TX", 4096,
                     &channels[i], 18, &channels[i].worker);
        ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    }
    portENTER_CRITICAL(&bridge_lock);
    bridge_started = true;
    portEXIT_CRITICAL(&bridge_lock);

    bridge_web_config_t web_cfg = {
        .get_snapshot = snapshot_cb,
        .cb_ctx = NULL,
        .ap_ssid = WIFI_AP_SSID,
        .ap_pass = WIFI_AP_PASS,
    };
    ESP_ERROR_CHECK(bridge_web_ota_start(&web_cfg));

    TickType_t last_report = xTaskGetTickCount();
    unsigned blink = 0;
    while (true) {
        bridge_stats_t stats[2];
        twai_error_state_t state[2];
        TickType_t now = xTaskGetTickCount();
        portENTER_CRITICAL(&bridge_lock);
        bool healthy = route_available();
        bool halted = bridge_halted;
        bool faulted = halted;
        for (unsigned i = 0; i < 2; i++) {
            stats[i] = channels[i].stats;
            state[i] = channels[i].state;
            healthy = healthy && state[i] == TWAI_ERROR_ACTIVE && stats[i].tx_ok > 0 &&
                (TickType_t)(now - stats[i].last_tx_at) < pdMS_TO_TICKS(1000);
            faulted = faulted || state[i] != TWAI_ERROR_ACTIVE || stats[i].rx_failed ||
                stats[i].tx_failed || stats[i].tx_submit_failed || stats[i].drop_full ||
                stats[i].drop_unavailable || stats[i].drop_stale || stats[i].drop_invalid ||
                stats[i].bus_errors || stats[i].bus_off || stats[i].tx_unconfirmed;
        }
        portEXIT_CRITICAL(&bridge_lock);
        bridge_btn_res_tick();
        gpio_set_level(USER_LED_GPIO, faulted ? (blink++ & 1U) : !healthy);
        if ((TickType_t)(now - last_report) >= pdMS_TO_TICKS(REPORT_INTERVAL_MS)) {
            for (unsigned i = 0; i < 2; i++) report_stats(i, stats[i], state[i]);
            if (halted) ESP_LOGE(TAG, "Bridge HALTED: inspect counters; restart required.");
            last_report = now;
        }
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}