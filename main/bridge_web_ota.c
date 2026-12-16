#include "bridge_web_ota.h"
#include "hyundai_canfd_mdps.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#include "esp_app_desc.h"
#include "esp_partition.h"

static const char *TAG = "BRIDGE_WEB_OTA";

#define AP_CHANNEL 6

/* Telemetria 1 Hz do pliku CSV: 600 probek = 10 minut jazdy. Bez tego jedynym
 * sladem po przejazdzie jest czyjś zrzut ekranu z jedna sekunda historii. */
#define TELEM_SAMPLES 600

#define TELEM_F_MARK     0x01
#define TELEM_F_HALTED   0x02
#define TELEM_F_ENABLED  0x04
#define TELEM_F_AUTO     0x08     /* auto: warunki wznowienia spelnione */

typedef struct {
    uint32_t t_s;
    int32_t raw;
    int32_t base;
    int32_t delta;
    uint32_t can1_rx;
    uint32_t can2_drop;
    uint32_t can2_txfail;
    uint16_t pulses;
    int16_t applied;
    int16_t obj_dist_dm;
    int16_t obj_rel_dm_s;
    uint32_t mdps_gaps;
    uint32_t res_count;
    uint32_t blk;
    int16_t mode;
    uint8_t gate;
    uint8_t flags;
    uint8_t standstill;
    uint8_t acc_mode;
    uint8_t obj_sta;
} telem_sample_t;

static telem_sample_t g_telem[TELEM_SAMPLES];
static size_t g_telem_head = 0;
static size_t g_telem_count = 0;
static portMUX_TYPE g_telem_lock = portMUX_INITIALIZER_UNLOCKED;


typedef struct {
    can_log_entry_t *buf;
    size_t cap;
    size_t head;
    size_t tail;
    size_t count;
    uint32_t dropped;
    portMUX_TYPE lock;
} channel_ring_t;

static channel_ring_t g_logs[2];
static bridge_web_config_t g_cfg;
static httpd_handle_t g_httpd = NULL;

/* --- sonda sumy kontrolnej CRUISE_BUTTONS ---------------------------------
 * Ramka ma 8 bitow sumy w bajcie 0, licznik 4-bit w bajcie 1 i kod przycisku
 * w bajcie 2. Nie ma jej w DBC, wiec sprawdzamy kilku kandydatow i patrzymy,
 * ktory zgadza sie z tym, co wpisalo auto. */
#define BTN_PROBE_MAX 200U

static volatile uint32_t btn_hits[8];
static volatile uint32_t btn_n;
static volatile uint32_t btn_alt_n;      /* ile razy widziano 0x1AA (wariant ALT) */

static uint8_t crc8_poly(uint8_t poly, const uint8_t *d, int from, int len)
{
    uint8_t crc = 0xFFU;
    for (int i = from; i < len; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ poly) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static uint8_t btn_calc(int idx, const uint8_t *d, uint8_t len)
{
    uint8_t sum1 = 0, sum2 = 0;
    for (int i = 1; i < len; i++) sum1 = (uint8_t)(sum1 + d[i]);
    for (int i = 2; i < len; i++) sum2 = (uint8_t)(sum2 + d[i]);
    switch (idx) {
    case 0: return sum1;
    case 1: return sum2;
    case 2: return crc8_poly(0x2FU, d, 1, len);
    case 3: return crc8_poly(0x2FU, d, 2, len);
    case 4: return crc8_poly(0x1DU, d, 1, len);
    case 5: return crc8_poly(0x1DU, d, 2, len);
    case 6: return crc8_poly(0xD5U, d, 1, len);
    case 7: return crc8_poly(0xD5U, d, 2, len);
    default: return 0;
    }
}

static int btn_best_index(void)
{
    int best = -1;
    uint32_t best_hits = 0;
    for (int i = 0; i < 8; i++) {
        if (btn_hits[i] > best_hits) {
            best_hits = btn_hits[i];
            best = i;
        }
    }
    return best;
}

void IRAM_ATTR bridge_btn_probe(const uint8_t *data, uint8_t len)
{
    if (!data) {
        return;
    }
    if (len == 16) {
        btn_alt_n++;
        return;
    }
    if (len != 8 || btn_n >= BTN_PROBE_MAX) {
        return;
    }
    for (int i = 0; i < 8; i++) {
        if (btn_calc(i, data, len) == data[0]) {
            btn_hits[i]++;
        }
    }
    btn_n++;
}

/* --- reczne "nacisnij RES+" ---------------------------------------------- */
static volatile bool res_armed;
static volatile uint32_t res_armed_ms;
static volatile uint32_t res_sent;
static volatile uint32_t res_blocked;

void bridge_web_request_res(void)
{
    res_armed_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    res_armed = true;
}

uint32_t bridge_btn_res_count(void)
{
    return res_sent;
}

bool bridge_btn_try_res(uint8_t *data, uint8_t len)
{
    if (!res_armed || !data || len != 8) {
        return false;
    }
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000ULL);
    if ((uint32_t)(now - res_armed_ms) > 400U) {
        res_armed = false;                 /* ramka nie przyszla na czas */
        return false;
    }

    /* CRUISE_BUTTONS to bity 0-2 bajtu 2. Mask 0xF8 zachowuje bity 3-7 -
     * w tym ADAPTIVE_CRUISE_MAIN_BTN (bit 3), ktorego nie wolno skasowac. */
    data[2] = (uint8_t)((data[2] & 0xF8U) | 0x01U);   /* = res_accel */

    /* Suma kontrolna 0x1CF nie jest walidowana przez odbiorce - dowod: przycisk
     * testowy w UI wznawia jazde, mimo ze sonda nie znalazla zadnego algorytmu
     * (btn=0/200), wiec ramka idzie z nieaktualna suma i jest przyjmowana.
     * Dlatego NIE blokujemy wysylki. Jesli sonda kiedys potwierdzi algorytm,
     * przeliczamy sume dla porzadku; jesli nie - zostawiamy oryginalna. */
    int best = btn_best_index();
    bool known = (best >= 0 && btn_n > 20 && btn_hits[best] == btn_n);
    if (known) {
        data[0] = btn_calc(best, data, len);
    }

    res_armed = false;
    res_sent++;
    ESP_LOGI(TAG, "RES: wyslano (%s, best=%d)", known ? "suma przeliczona" : "suma bez zmian", best);
    return true;
}

uint32_t bridge_btn_res_blocked(void)
{
    return res_blocked;
}

/* Wygaszanie uzbrojenia, ktore nie doczekalo sie ramki 0x1CF. Wolane z petli
 * glownej - bez tego przypadek "uzbrojono, ale nic nie wyszlo" ginal bez sladu
 * i wygladal identycznie jak "nie zrobilismy nic". */
void bridge_btn_res_tick(void)
{
    if (!res_armed) {
        return;
    }
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000ULL);
    if ((uint32_t)(now - res_armed_ms) > 400U) {
        res_armed = false;
        res_blocked++;
    }
}

static const char INDEX_HTML[] =
"<!doctype html><html lang='pl'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>IONIQ 5 CAN-FD Bridge</title>"
"<style>body{font-family:system-ui,sans-serif;margin:16px;background:#111;color:#eee}"
"button{padding:8px 14px;margin:4px;border-radius:6px;border:1px solid #444;background:#222;color:#fff;cursor:pointer}"
".row{display:flex;flex-wrap:wrap;gap:12px}.card{background:#1b1b1b;padding:12px;border-radius:8px;flex:1;min-width:260px}"
"pre{background:#0b0b0b;padding:10px;border-radius:6px;max-height:260px;overflow:auto;font-size:12px}"
".diag{font-size:12px;margin-top:6px;opacity:.85;font-family:ui-monospace,monospace}"
".tune{font-size:12px;margin-top:8px;line-height:2}"
"input{background:#0b0b0b;color:#eee;border:1px solid #444;border-radius:4px;padding:2px 4px;font-size:12px}"
"select{background:#0b0b0b;color:#eee;border:1px solid #444;border-radius:4px;padding:2px 4px;font-size:12px}"
"</style></head><body>"
"<h2>CAN-FD Bridge (ESP32-C5HR8)</h2>"
"<div class='row'>"
"<div class='card'><h3>MDPS 0x0EA Spoofing</h3><div id='mdpsSt'>...</div>"
"<button onclick='setMdps(1)'>ON</button><button onclick='setMdps(0)'>OFF</button>"
"<button onclick='sendRes()'>RES (test)</button>"
"<div id='mdpsDiag' class='diag'>...</div>"
"<div class='tune'>add <input id='tAdd' type='number' step='10' style='width:64px'>"
" deadband <input id='tDb' type='number' step='5' style='width:58px'>"
" idle <input id='tTo' type='number' step='500' style='width:72px'>"
" pulse <input id='tPu' type='number' step='250' style='width:72px'>"
" rearm <input id='tRe' type='number' step='500' style='width:72px'></div>"
"<div class='tune'>tryb <select id='tMode' onchange='onModeChange()'>"
"<option value='0'>add (dodawanie)</option><option value='1'>floor+ (podloga)</option>"
"<option value='2'>floor&#177; (z zachowaniem znaku)</option></select></div>"
"<div class='tune'><button onclick='applyTune()'>Zastosuj</button>"
"<button onclick='recal()'>Kalibruj zero</button></div></div>"
"<div class='card'><h3>Firmware</h3><div id='fwSt'>...</div>"
"<div style='opacity:.65;font-size:12px;margin-top:8px'>Aktualizacja tylko przez USB/UART"
" (idf.py flash). OTA zostalo usuniete.</div></div></div>"
"<div class='card' style='margin-top:12px'><h3>Telemetria (1 Hz, 10 min)</h3>"
"<button onclick='markNow()'>ZNACZNIK</button><button onclick='dlTelem()'>Pobierz CSV</button>"
"<div class='tune'>auto RES+ <select id='tAuto' onchange='setAuto()'>"
"<option value='0'>wylaczone</option><option value='1'>propozycja (tylko podglad)</option>"
"<option value='2'>aktywne (wysyla RES)</option></select></div>"
"<div id='autoSt' class='diag'>auto: ...</div>"
"<div id='telemSt' class='diag'>...</div></div>"
"<div class='card' style='margin-top:12px'><h3>Status</h3><pre id='stats'>...</pre></div>"
"<div class='row' style='margin-top:12px'>"
"<div class='card'><h3>Log CAN1</h3>"
"<button onclick='fetchLog(1)'>Pobierz / Odswiez</button><button onclick='clearLog(1)'>Wyczysc</button>"
"<pre id='log1'></pre></div>"
"<div class='card'><h3>Log CAN2</h3>"
"<button onclick='fetchLog(2)'>Pobierz / Odswiez</button><button onclick='clearLog(2)'>Wyczysc</button>"
"<pre id='log2'></pre></div></div>"
"<script>"
"const $=function(id){return document.getElementById(id);};"
"let tuned=false;"
"function syncTune(m,mode){if(tuned)return;tuned=true;"
" $('tAdd').value=m.add;$('tDb').value=m.deadband;$('tTo').value=m.timeout_ms;"
" $('tPu').value=m.pulse_ms;$('tRe').value=m.rearm_ms;"
" $('tMode').value=mode;}"
"async function refreshStats(){"
" const r=await fetch('/api/stats'); const j=await r.json(); const m=j.mdps;"
" $('mdpsSt').textContent='Stan: '+(m.enabled?'ON':'OFF')+' | Impulsy: '+m.pulses;"
" $('mdpsDiag').textContent='gate='+m.gate+' | base='+m.base+' | delta='+m.delta"
"  +' | idle='+(m.idle_ms/1000).toFixed(1)+'s | raw='+m.raw+' | last='+m.last_spoof"
"  +' | crc='+m.crc+' '+m.crc_a+'/'+m.crc_b+' z '+m.crc_n"
"  +' | tryb='+['add','floor+','floor+/-'][j.mode]"
"  +' | btn='+(j.btn.n?(j.btn.best+' '+j.btn.hits+'/'+j.btn.n+(j.btn.alt?' alt='+j.btn.alt:'')):'brak 0x1CF')"
"  +' | gaps='+j.gaps+' | scc='+j.scc_age+'ms | res='+j.btn.res+' blk='+j.btn.blk"
"  +' | 0x0EA rx: CAN1='+j.can1.mdps_rx+' CAN2='+j.can2.mdps_rx;"
" $('fwSt').textContent=j.fw; syncTune(m,j.mode);"
" $('tAuto').value=j.auto.mode;"
" $('autoSt').textContent = (j.auto.mode===0) ? 'auto: wylaczone'"
"   : ((j.auto.mode===2 ? 'AUTO RES: ' : 'auto (propozycja): ') + (j.auto.ready"
"      ? 'UZBRAJAM / GOTOWE' : ('nasluchuje, postoj '+(j.auto.stand||0)+' s'))"
"      + ' | zdarzen: '+j.auto.n);"
" $('stats').textContent=JSON.stringify(j,null,2);}"
"async function setMdps(v){await fetch('/api/mdps?enabled='+v,{method:'POST'});refreshStats();}"
"async function sendRes(){"
" try{ await fetch('/api/res',{method:'POST'});"
"  $('telemSt').textContent='RES wyslany (1 ramka)';}"
" catch(e){ $('telemSt').textContent='blad RES: '+e;}}"
"async function setAuto(){"
" await fetch('/api/mdps?auto='+$('tAuto').value,{method:'POST'});refreshStats();}"
"async function applyTune(){"
" const p=new URLSearchParams({add:$('tAdd').value,deadband:$('tDb').value,timeout:$('tTo').value,"
"  pulse:$('tPu').value,rearm:$('tRe').value,mode:$('tMode').value});"
" await fetch('/api/mdps?'+p,{method:'POST'});refreshStats();}"
"function onModeChange(){"
" $('tDb').value = (+$('tMode').value===0) ? 50 : 150;"
" applyTune();}"
"async function recal(){await fetch('/api/mdps?recal=1',{method:'POST'});tuned=false;refreshStats();}"
"async function markNow(){"
" try{ await fetch('/api/mark',{method:'POST'});"
"  const t=new Date();"
"  $('telemSt').textContent='znacznik '+t.toLocaleTimeString()+' (dodany do CSV)';}"
" catch(e){ $('telemSt').textContent='blad znacznika: '+e;}}"
"function dlTelem(){ window.location.href='/api/telemetry.csv'; }"
"async function fetchLog(ch){"
" $('log'+ch).textContent='pobieram...';"
" try{"
"  const r=await fetch('/api/log?ch='+ch);"
"  const t=await r.text();"
"  $('log'+ch).textContent='HTTP '+r.status+' | '+t.length+' B | '+t.split('\\n').length"
"   +' linii\\n'+t;"
" }catch(e){ $('log'+ch).textContent='BLAD SIECI: '+e;}}"
"async function clearLog(ch){await fetch('/api/log/clear?ch='+ch,{method:'POST'});$('log'+ch).textContent='';}"
"setInterval(refreshStats,1500);refreshStats();"
"</script></body></html>";

esp_err_t bridge_logger_init(size_t entries_per_channel)
{
    if (entries_per_channel < 16) {
        entries_per_channel = 16;
    }
    for (int i = 0; i < 2; i++) {
        g_logs[i].buf = heap_caps_malloc(entries_per_channel * sizeof(can_log_entry_t),
                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!g_logs[i].buf) {
            g_logs[i].buf = heap_caps_malloc(entries_per_channel * sizeof(can_log_entry_t),
                                             MALLOC_CAP_DEFAULT);
        }
        if (!g_logs[i].buf) {
            return ESP_ERR_NO_MEM;
        }
        g_logs[i].cap = entries_per_channel;
        g_logs[i].head = 0;
        g_logs[i].tail = 0;
        g_logs[i].count = 0;
        g_logs[i].dropped = 0;
        g_logs[i].lock = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    }
    return ESP_OK;
}

static void IRAM_ATTR push_entry_internal(uint8_t ch, const can_log_entry_t *entry, bool from_isr)
{
    if (ch >= 2 || !g_logs[ch].buf) {
        return;
    }
    channel_ring_t *r = &g_logs[ch];
    if (from_isr) {
        portENTER_CRITICAL_ISR(&r->lock);
    } else {
        portENTER_CRITICAL(&r->lock);
    }
    /* Przy pelnym pierścieniu nadpisujemy NAJSTARSZY wpis. Wcześniej zapis po
     * prostu się zatrzymywał (tylko licznik dropped rósł), więc log utykał na
     * pierwszych 8192 ramkach od rozruchu i nie pokazywał bieżącego ruchu. */
    r->buf[r->head] = *entry;
    r->head = (r->head + 1) % r->cap;
    if (r->count < r->cap) {
        r->count++;
    } else {
        r->dropped++;
        r->tail = r->head;   /* najstarszy wpis został właśnie nadpisany */
    }
    if (from_isr) {
        portEXIT_CRITICAL_ISR(&r->lock);
    } else {
        portEXIT_CRITICAL(&r->lock);
    }
}

void IRAM_ATTR bridge_logger_push(uint8_t ch, const twai_frame_header_t *header,
                                  const uint8_t *data, uint8_t len, bool spoofed)
{
    if (!header || ch >= 2) {
        return;
    }
    can_log_entry_t e;
    e.ts_us = (uint64_t)esp_timer_get_time();
    e.id = header->id;
    e.ch = ch;
    e.len = (len > 64) ? 64 : len;
    e.flags = 0;
    if (header->ide)  e.flags |= (1U << 0);
    if (header->fdf)  e.flags |= (1U << 1);
    if (header->brs)  e.flags |= (1U << 2);
    if (header->rtr)  e.flags |= (1U << 3);
    if (spoofed)      e.flags |= (1U << 4);
    if (data && e.len > 0) {
        memcpy(e.data, data, e.len);
    }
    push_entry_internal(ch, &e, xPortInIsrContext());
}

void bridge_logger_clear(uint8_t ch)
{
    if (ch >= 2 || !g_logs[ch].buf) {
        return;
    }
    channel_ring_t *r = &g_logs[ch];
    portENTER_CRITICAL(&r->lock);
    r->head = 0;
    r->tail = 0;
    r->count = 0;
    r->dropped = 0;
    portEXIT_CRITICAL(&r->lock);
}

size_t bridge_logger_pop_batch(uint8_t ch, can_log_entry_t *out, size_t max_entries,
                               uint32_t *dropped_out)
{
    if (ch >= 2 || !out || max_entries == 0 || !g_logs[ch].buf) {
        if (dropped_out) *dropped_out = 0;
        return 0;
    }
    channel_ring_t *r = &g_logs[ch];
    size_t popped = 0;
    portENTER_CRITICAL(&r->lock);
    while (popped < max_entries && r->count > 0) {
        out[popped++] = r->buf[r->tail];
        r->tail = (r->tail + 1) % r->cap;
        r->count--;
    }
    if (dropped_out) {
        *dropped_out = r->dropped;
        r->dropped = 0;
    }
    portEXIT_CRITICAL(&r->lock);
    return popped;
}

static esp_err_t handle_root(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

/* Parametry strojenia MDPS przezywaja odciecie zasilania: zapis tylko przy
 * "Zastosuj" (nie przy kazdym ON/OFF), wiec zuzycie NVS jest znikome. */
#define NVS_NS_MDPS "mdps"
/* Wersja schematu nastaw. Po podniesieniu stare wpisy sa ignorowane i wchodza
 * nowe wartosci domyslne z kodu - inaczej zmiana defaultow nigdy by nie zadziala
 * na urzadzeniu, ktore ma juz cos zapisane w NVS. */
#define NVS_TUNE_VER 2

static void mdps_load_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS_MDPS, NVS_READONLY, &h) != ESP_OK) {
        return;   /* pierwszy start - zostaja wartosci domyslne z kodu */
    }
    int32_t ver = 0;
    nvs_get_i32(h, "ver", &ver);
    if (ver != NVS_TUNE_VER) {
        nvs_close(h);
        ESP_LOGI(TAG, "MDPS: NVS ver=%d (oczekiwana %d) - uzywam nowych domyslnych",
                 (int)ver, NVS_TUNE_VER);
        return;
    }
    int32_t add = -1, db = -1, to = -1, pu = -1, re = -1;
    nvs_get_i32(h, "add", &add);
    nvs_get_i32(h, "db", &db);
    nvs_get_i32(h, "to", &to);
    nvs_get_i32(h, "pu", &pu);
    nvs_get_i32(h, "re", &re);
    int32_t mode = -1;
    nvs_get_i32(h, "mode", &mode);
    int32_t amode = -1;
    nvs_get_i32(h, "auto", &amode);
    nvs_close(h);
    if (mode >= 0) {
        hyundai_mdps_set_mode(mode);
    }
    if (amode >= 0) {
        bridge_auto_resume_set_mode(amode);
    }
    if (add >= 0 || db >= 0 || to >= 0 || pu >= 0 || re >= 0) {
        hyundai_mdps_tune(add, db, to, pu, re);
        ESP_LOGI(TAG, "MDPS: nastawy z NVS add=%" PRId32 " db=%" PRId32 " to=%" PRId32
                 " pu=%" PRId32 " re=%" PRId32, add, db, to, pu, re);
    }
}

static void mdps_save_nvs(void)
{
    hyundai_mdps_status_t st = {0};
    hyundai_mdps_get_status(&st);
    nvs_handle_t h;
    if (nvs_open(NVS_NS_MDPS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "MDPS: nvs_open nieudany, nastawy zostana tylko w RAM");
        return;
    }
    nvs_set_i32(h, "add", st.add);
    nvs_set_i32(h, "db", st.deadband);
    nvs_set_i32(h, "to", (int32_t)st.timeout_ms);
    nvs_set_i32(h, "pu", (int32_t)st.pulse_ms);
    nvs_set_i32(h, "re", (int32_t)st.rearm_ms);
    nvs_set_i32(h, "mode", st.mode);
    nvs_set_i32(h, "ver", NVS_TUNE_VER);
    nvs_set_i32(h, "auto", bridge_auto_resume_mode());
    esp_err_t err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "MDPS: nastawy zapisane do NVS");
    } else {
        ESP_LOGW(TAG, "MDPS: zapis do NVS: %s", esp_err_to_name(err));
    }
}

static const char *mdps_gate_name(uint8_t gate)
{
    switch (gate) {
    case MDPS_GATE_DISABLED:    return "DISABLED";
    case MDPS_GATE_CALIBRATING: return "CALIBRATING";
    case MDPS_GATE_HANDS_ON:    return "HANDS_ON";
    case MDPS_GATE_WAITING:     return "WAITING";
    case MDPS_GATE_SPOOFING:    return "SPOOFING";
    default:                    return "?";
    }
}

static esp_err_t handle_stats(httpd_req_t *req)
{
    bridge_web_snapshot_t snap = {0};
    if (g_cfg.get_snapshot) {
        g_cfg.get_snapshot(&snap, g_cfg.cb_ctx);
    }
    hyundai_mdps_status_t mdps = {0};
    hyundai_mdps_get_status(&mdps);

    const esp_app_desc_t *app = esp_app_get_description();
    char fw[64];
    snprintf(fw, sizeof(fw), "%s (%s)", app->version, app->date);

    int btn_best = -1;
    uint32_t btn_best_hits = 0;
    for (int i = 0; i < 8; i++) {
        if (btn_hits[i] > btn_best_hits) {
            btn_best_hits = btn_hits[i];
            btn_best = i;
        }
    }

    char buf[1536];
    int n = snprintf(buf, sizeof(buf),
        "{\"started\":%s,\"halted\":%s,\"fw\":\"%s\","
        "\"mdps\":{\"enabled\":%s,\"pulse_active\":%s,\"pulses\":%" PRIu32
        ",\"gate\":\"%s\",\"raw\":%" PRId32 ",\"base\":%" PRId32 ",\"delta\":%" PRId32
        ",\"idle_ms\":%" PRIu32 ",\"last_spoof\":%" PRId32
        ",\"add\":%" PRId32 ",\"deadband\":%" PRId32 ",\"timeout_ms\":%" PRIu32
        ",\"pulse_ms\":%" PRIu32 ",\"rearm_ms\":%" PRIu32
        ",\"crc\":\"%c\",\"crc_a\":%" PRIu32 ",\"crc_b\":%" PRIu32 ",\"crc_n\":%" PRIu32 "},"
        "\"can1\":{\"state\":%d,\"rx\":%" PRIu32 ",\"tx_ok\":%" PRIu32
        ",\"tx_fail\":%" PRIu32 ",\"drop_full\":%" PRIu32 ",\"bus_off\":%" PRIu32
        ",\"mdps_rx\":%" PRIu32 "},"
        "\"can2\":{\"state\":%d,\"rx\":%" PRIu32 ",\"tx_ok\":%" PRIu32
        ",\"tx_fail\":%" PRIu32 ",\"drop_full\":%" PRIu32 ",\"bus_off\":%" PRIu32
        ",\"mdps_rx\":%" PRIu32 "},"
        "\"btn\":{\"n\":%" PRIu32 ",\"alt\":%" PRIu32
        ",\"best\":%d,\"hits\":%" PRIu32 ",\"res\":%" PRIu32 ",\"blk\":%" PRIu32 "},"
        "\"mode\":%" PRId32 ",\"gaps\":%" PRIu32 ",\"scc_age\":%" PRIu32
        ",\"auto\":{\"ready\":%s,\"n\":%" PRIu32 ",\"stand\":%" PRIu32 ",\"mode\":%" PRId32 "}}",
        snap.started ? "true" : "false",
        snap.halted ? "true" : "false",
        fw,
        mdps.enabled ? "true" : "false",
        mdps.pulse_active ? "true" : "false",
        mdps.spoof_pulses,
        mdps_gate_name(mdps.gate),
        mdps.last_raw_torque,
        mdps.baseline,
        mdps.delta,
        mdps.idle_ms,
        mdps.last_spoof_raw,
        mdps.add, mdps.deadband, mdps.timeout_ms,
        mdps.pulse_ms, mdps.rearm_ms,
        mdps.crc_mode ? 'B' : 'A', mdps.crc_a, mdps.crc_b, mdps.crc_probe,
        snap.state[0], snap.ch[0].rx, snap.ch[0].tx_ok,
        snap.ch[0].tx_failed, snap.ch[0].drop_full, snap.ch[0].bus_off, snap.ch[0].mdps_rx,
        snap.state[1], snap.ch[1].rx, snap.ch[1].tx_ok,
        snap.ch[1].tx_failed, snap.ch[1].drop_full, snap.ch[1].bus_off, snap.ch[1].mdps_rx,
        btn_n, btn_alt_n, btn_best, btn_best_hits, bridge_btn_res_count(),
        bridge_btn_res_blocked(),
        mdps.mode, snap.mdps_gaps, snap.scc_age_ms,
        snap.auto_ready ? "true" : "false", snap.auto_count, snap.standstill_s,
        snap.auto_mode);
    if (n < 0 || n >= (int)sizeof(buf)) {
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, n);
}

/* Parametr liczbowy z query stringa; brak klucza -> def. */
static int32_t query_int(httpd_req_t *req, const char *key, int32_t def)
{
    char q[192] = {0};
    char v[12] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK ||
        httpd_query_key_value(q, key, v, sizeof(v)) != ESP_OK) {
        return def;
    }
    return (int32_t)atoi(v);
}

static esp_err_t handle_mdps_post(httpd_req_t *req)
{
    int32_t en = query_int(req, "enabled", -1);
    if (en >= 0) {
        hyundai_mdps_set_enabled(en != 0);
    }
    if (query_int(req, "recal", 0) > 0) {
        hyundai_mdps_recalibrate();
    }
    /* crc: brak parametru = bez zmian, -1 = auto, 0 = wariant A, 1 = wariant B */
    int32_t crc = query_int(req, "crc", -2);
    if (crc != -2) {
        hyundai_mdps_set_crc_mode(crc);
    }
    /* mode: 0 = dodawanie, 1 = podloga, 2 = podloga ze znakiem.
     * "defaults=1" przywraca wszystkie wartosci fabryczne, lacznie z trybem. */
    bool defaults = query_int(req, "defaults", 0) > 0;
    int32_t auto_on = query_int(req, "auto", -1);
    if (auto_on >= 0) {
        bridge_auto_resume_set_mode(auto_on);
        mdps_save_nvs();
    }
    int32_t mode = query_int(req, "mode", -1);
    if (defaults) {
        mode = MDPS_DEFAULT_MODE;
    }
    if (mode >= 0) {
        hyundai_mdps_set_mode(mode);
        mdps_save_nvs();
    }

    int32_t add = query_int(req, "add", -1);
    int32_t db = query_int(req, "deadband", -1);
    int32_t to = query_int(req, "timeout", -1);
    int32_t pu = query_int(req, "pulse", -1);
    int32_t re = query_int(req, "rearm", -1);
    if (defaults) {
        add = SIMULATED_TORQUE_ADD;
        db = TORQUE_DEADBAND;
        to = (int32_t)HANDS_OFF_TIMEOUT_MS;
        pu = (int32_t)PULSE_DURATION_MS;
        re = (int32_t)PULSE_REARM_MS;
    }
    if (add >= 0 || db >= 0 || to >= 0 || pu >= 0 || re >= 0) {
        hyundai_mdps_tune(add, db, to, pu, re);
        mdps_save_nvs();
    }

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, hyundai_mdps_is_enabled() ? "{\"mdps_enabled\":true}"
                                                             : "{\"mdps_enabled\":false}");
}

/* Bufor wyjsciowy logu: formatujemy wiele linii i wysylamy jednym chunkiem.
 * Poprzednio kazda linia byla osobnym chunk-iem (do ~8192 wywolan send() na jedno
 * pobranie). Przy obciazonym mostku (worker CAN na prio 18) httpd nie wyrabial
 * w timeoucie wysylki, odpowiedz urywala sie w polowie i przegladarka pokazywala
 * pusty log. Teraz to ~200 chunktow po 4 KB zamiast ~8192 pojedynczych linii. */
#define LOG_TX_BUF_SIZE 4096

static esp_err_t log_send(httpd_req_t *req, const char *buf, size_t len)
{
    if (len == 0) {
        return ESP_OK;
    }
    return httpd_resp_send_chunk(req, buf, len);
}

static esp_err_t handle_log_get(httpd_req_t *req)
{
    char q[32] = {0};
    char ch_str[8] = {0};
    uint8_t ch = 0;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "ch", ch_str, sizeof(ch_str)) == ESP_OK) {
        if (ch_str[0] == '2') ch = 1;
    }

    /* Ile wpisow na jedno pobranie. Domyslnie 512 (~50 KB) - tyle wysyla sie
     * w ulamku sekundy. Wieksze porcje: ?n=8192 (caly pierscien). */
    int32_t limit = query_int(req, "n", 512);
    if (limit <= 0) {
        limit = 512;
    }
    if (limit > 8192) {
        limit = 8192;
    }
    size_t remaining = (size_t)limit;
    ESP_LOGI(TAG, "/api/log ch=%u limit=%" PRId32, ch, limit);

    httpd_resp_set_type(req, "text/plain; charset=utf-8");

    char *out = malloc(LOG_TX_BUF_SIZE);
    if (!out) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        return ESP_OK;
    }

    can_log_entry_t batch[32];
    char line[280];
    size_t out_len = 0;
    size_t sent_entries = 0;
    esp_err_t err = ESP_OK;

    while (err == ESP_OK && remaining > 0) {
        uint32_t dropped = 0;
        size_t want = remaining > 32 ? 32 : remaining;
        size_t n = bridge_logger_pop_batch(ch, batch, want, &dropped);
        if (dropped > 0) {
            int dl = snprintf(line, sizeof(line), "# dropped_entries=%" PRIu32 "\n", dropped);
            if (dl > 0) {
                if (out_len + (size_t)dl > LOG_TX_BUF_SIZE) {
                    err = log_send(req, out, out_len);
                    out_len = 0;
                }
                if (err == ESP_OK) {
                    memcpy(out + out_len, line, (size_t)dl);
                    out_len += (size_t)dl;
                }
            }
        }
        if (n == 0) {
            break;
        }

        for (size_t i = 0; i < n && err == ESP_OK; i++) {
            const can_log_entry_t *e = &batch[i];
            int pos = snprintf(line, sizeof(line),
                               "%" PRIu64 ",CAN%u,0x%" PRIX32 ",%u,0x%02X,",
                               e->ts_us, (unsigned)(e->ch + 1U), e->id, e->len, e->flags);
            for (uint8_t b = 0; b < e->len && pos < (int)sizeof(line) - 4; b++) {
                pos += snprintf(line + pos, sizeof(line) - pos, "%02X", e->data[b]);
            }
            if (pos > 0 && pos < (int)sizeof(line) - 2) {
                line[pos++] = '\n';
            }
            if (pos <= 0 || pos >= (int)sizeof(line)) {
                continue;
            }
            if (out_len + (size_t)pos > LOG_TX_BUF_SIZE) {
                err = log_send(req, out, out_len);
                out_len = 0;
                if (err != ESP_OK) {
                    break;
                }
            }
            memcpy(out + out_len, line, (size_t)pos);
            out_len += (size_t)pos;
        }
        remaining -= n;
        sent_entries += n;
    }

    if (err == ESP_OK) {
        err = log_send(req, out, out_len);
    }
    free(out);
    ESP_LOGI(TAG, "/api/log ch=%u -> %u wpisow, err=%s", ch,
             (unsigned)sent_entries, esp_err_to_name(err));

    if (err != ESP_OK) {
        return ESP_FAIL;
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t handle_log_clear(httpd_req_t *req)
{
    char q[32] = {0};
    char ch_str[8] = {0};
    uint8_t ch = 0;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "ch", ch_str, sizeof(ch_str)) == ESP_OK) {
        if (ch_str[0] == '2') ch = 1;
    }
    bridge_logger_clear(ch);
    return httpd_resp_sendstr(req, "OK");
}

/* Diagnostyka AP: kazde podejscie klienta i kazde zerwanie laduje w logu UART.
 * Bez tego "siec widoczna, nie laczy sie" jest nierozstrzygalne - nie wiadomo,
 * czy telefon w ogole dolatuje do AP, czy odpada na kluczu/PMF. */
static void wifi_ap_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base != WIFI_EVENT) {
        return;
    }
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *e = (wifi_event_ap_staconnected_t *)data;
        ESP_LOGI(TAG, "AP: klient dolaczyl %02x:%02x:%02x:%02x:%02x:%02x (aid=%d)",
                 e->mac[0], e->mac[1], e->mac[2], e->mac[3], e->mac[4], e->mac[5], e->aid);
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *e = (wifi_event_ap_stadisconnected_t *)data;
        ESP_LOGW(TAG, "AP: klient odszedl %02x:%02x:%02x:%02x:%02x:%02x (aid=%d, reason=%d)",
                 e->mac[0], e->mac[1], e->mac[2], e->mac[3], e->mac[4], e->mac[5],
                 e->aid, e->reason);
    }
}

/* Ile klientow widzi AP - gdy telefon "sie laczy" a tu jest 0, to znaczy ze
 * ramki asocjacji nie dochodza (RF/zasilanie), a nie ze klucz jest zly. */
static void ap_log_clients(const char *when)
{
    wifi_sta_list_t list = {0};
    uint8_t prim = 0;
    wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_ap_get_sta_list(&list) == ESP_OK) {
        esp_wifi_get_channel(&prim, &sec);
        ESP_LOGI(TAG, "AP: %s, klientow=%d, kanal=%u", when, (int)list.num, (unsigned)prim);
    }
}

static void telem_append(uint8_t extra_flags)
{
    bridge_web_snapshot_t snap = {0};
    if (g_cfg.get_snapshot) {
        g_cfg.get_snapshot(&snap, g_cfg.cb_ctx);
    }
    hyundai_mdps_status_t mdps = {0};
    hyundai_mdps_get_status(&mdps);

    telem_sample_t s = {0};
    s.t_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    s.raw = mdps.last_raw_torque;
    s.base = mdps.baseline;
    s.delta = mdps.delta;
    s.pulses = (uint16_t)mdps.spoof_pulses;
    s.applied = mdps.applied;
    s.gate = mdps.gate;
    s.flags = extra_flags;
    if (snap.halted) s.flags |= TELEM_F_HALTED;
    if (mdps.enabled) s.flags |= TELEM_F_ENABLED;
    s.can1_rx = snap.ch[0].rx;
    s.can2_drop = snap.ch[1].drop_full;
    s.can2_txfail = snap.ch[1].tx_failed;
    s.standstill = snap.scc.standstill;
    s.acc_mode = snap.scc.acc_mode;
    s.obj_sta = snap.scc.obj_sta;
    s.obj_dist_dm = snap.scc.obj_dist_dm;
    s.obj_rel_dm_s = snap.scc.obj_rel_dm_s;
    s.mdps_gaps = snap.mdps_gaps;
    s.res_count = res_sent;
    s.mode = (int16_t)mdps.mode;
    s.blk = res_blocked;

    portENTER_CRITICAL(&g_telem_lock);
    g_telem[g_telem_head] = s;
    g_telem_head = (g_telem_head + 1) % TELEM_SAMPLES;
    if (g_telem_count < TELEM_SAMPLES) {
        g_telem_count++;
    }
    portEXIT_CRITICAL(&g_telem_lock);
}

static void telem_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    while (true) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(1000));
        telem_append(0);
    }
}

/* POST /api/mark - znacznik w momencie zdarzenia (napis "trzymaj kierownice",
 * blad ADAS). Jeden przycisk, jedna linia w CSV oznaczona bitem 0. */
static esp_err_t handle_mark(httpd_req_t *req)
{
    telem_append(TELEM_F_MARK);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

void bridge_telemetry_mark_auto(void)
{
    telem_append(TELEM_F_MARK | TELEM_F_AUTO);
}

/* POST /api/res - reczne "nacisnij RES+" (podstawia CRUISE_BUTTONS=1 w najblizszej
 * przekazanej ramce 0x1CF). Sluzy do sprawdzenia, czy auto przyjmuje nasz przycisk. */
static esp_err_t handle_res(httpd_req_t *req)
{
    bridge_web_request_res();
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

/* GET /api/telemetry.csv - caly pierscien od najstarszej probki.
 * Content-Disposition sprawia, ze telefon zapisuje plik zamiast go wyswietlac. */
static int telem_row_to_csv(const telem_sample_t *s, char *line, size_t cap)
{
    return snprintf(line, cap,
                    "%" PRIu32 ",%u,%u,%" PRId32 ",%" PRId32 ",%" PRId32
                    ",%d,%u,%u,%u,%u,%d,%d,%" PRIu32 ",%" PRIu32 ",%" PRIu32
                    ",%" PRIu32 ",%" PRIu32 ",%d,%" PRIu32 "\n",
                    s->t_s, (unsigned)s->gate, (unsigned)s->flags,
                    s->raw, s->base, s->delta, (int)s->applied,
                    (unsigned)s->pulses, (unsigned)s->standstill, (unsigned)s->acc_mode,
                    (unsigned)s->obj_sta, (int)s->obj_dist_dm, (int)s->obj_rel_dm_s,
                    s->can1_rx, s->can2_drop, s->can2_txfail,
                    s->mdps_gaps, s->res_count, (int)s->mode, s->blk);
}

static esp_err_t handle_telemetry_csv(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/csv");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"telemetry.csv\"");

    char buf[2048];
    size_t out_len = 0;
    esp_err_t err = ESP_OK;

    int n = snprintf(buf, sizeof(buf),
        "# ioniq5 bridge - telemetria 1 Hz\n"
        "# gate: 0=DISABLED 1=CALIBRATING 2=HANDS_ON 3=WAITING 4=SPOOFING\n"
        "# flags: bit0=marker bit1=halted bit2=enabled\n"
        "# obj_dist w 0.1 m, obj_rel w 0.1 m/s (offset -164), acc_mode: 1=active 2=gas override\n"
        "t_s,gate,flags,raw,base,delta,applied,pulses,standstill,acc_mode,obj_sta,"
        "obj_dist_dm,obj_rel_dm_s,can1_rx,can2_drop,can2_txfail,mdps_gaps,res,mode,blk\n");
    if (n > 0) {
        out_len = (size_t)n;
    }

    size_t total;
    size_t start;
    portENTER_CRITICAL(&g_telem_lock);
    total = g_telem_count;
    start = (g_telem_head + TELEM_SAMPLES - total) % TELEM_SAMPLES;
    portEXIT_CRITICAL(&g_telem_lock);

    for (size_t i = 0; i < total && err == ESP_OK; i++) {
        telem_sample_t s;
        portENTER_CRITICAL(&g_telem_lock);
        s = g_telem[(start + i) % TELEM_SAMPLES];
        portEXIT_CRITICAL(&g_telem_lock);

        char line[192];
        int l = telem_row_to_csv(&s, line, sizeof(line));
        if (l <= 0) {
            continue;
        }
        if (out_len + (size_t)l > sizeof(buf)) {
            err = log_send(req, buf, out_len);
            out_len = 0;
            if (err != ESP_OK) {
                break;
            }
        }
        memcpy(buf + out_len, line, (size_t)l);
        out_len += (size_t)l;
    }

    if (err == ESP_OK && out_len > 0) {
        err = log_send(req, buf, out_len);
    }
    if (err != ESP_OK) {
        return ESP_FAIL;
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}


esp_err_t bridge_web_ota_start(const bridge_web_config_t *cfg)
{
    if (!cfg || !cfg->ap_ssid || !cfg->ap_pass) {
        return ESP_ERR_INVALID_ARG;
    }
    g_cfg = *cfg;

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    mdps_load_nvs();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_ap_event, NULL));

    /* ESP32-C5 jest dwupasmowy: przy WIFI_BAND_MODE_AUTO nie da sie ustawic protokolow
     * (esp_wifi_set_protocol zwraca ESP_ERR_NOT_SUPPORTED). Ograniczamy AP do 2.4 GHz -
     * lepszy zasieg i mniej niespodzianek z telefonami. Oba kroki sa opcjonalne:
     * jesli sie nie uda, logujemy i jedziemy dalej. */
    esp_err_t berr = esp_wifi_set_band_mode(WIFI_BAND_MODE_2G_ONLY);
    if (berr != ESP_OK) {
        ESP_LOGW(TAG, "Band mode 2G: %s", esp_err_to_name(berr));
    }

    wifi_config_t ap_cfg = {0};
    strlcpy((char *)ap_cfg.ap.ssid, cfg->ap_ssid, sizeof(ap_cfg.ap.ssid));
    strlcpy((char *)ap_cfg.ap.password, cfg->ap_pass, sizeof(ap_cfg.ap.password));
    ap_cfg.ap.max_connection = 4;
    ap_cfg.ap.authmode = strlen(cfg->ap_pass) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    ap_cfg.ap.channel = AP_CHANNEL;          /* staly kanal - mniej niespodzianek */
    ap_cfg.ap.pmf_cfg.required = false;      /* WPA2 bez wymuszonego PMF */

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));

    wifi_protocols_t protos = {
        .ghz_2g = WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N,
        .ghz_5g = 0,
    };
    esp_err_t perr = esp_wifi_set_protocols(WIFI_IF_AP, &protos);
    if (perr != ESP_OK) {
        ESP_LOGW(TAG, "Protokoly 11b/g/n: %s (zostaje domyslny)", esp_err_to_name(perr));
    }
    ESP_ERROR_CHECK(esp_wifi_start());

    uint8_t prim = 0;
    wifi_second_chan_t sec = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_get_channel(&prim, &sec) == ESP_OK) {
        ESP_LOGI(TAG, "AP: kanal=%u (secondary=%d)", prim, (int)sec);
    }

    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    /* 15: wyzej niz domyslne 5, zeby strona nie klusowala przy obciazonym CAN,
     * ale nadal nizej niz workery mostka (18) - mostek ma priorytet. */
    hcfg.task_priority = 15;
    hcfg.stack_size = 8192;
    hcfg.max_uri_handlers = 8;
    hcfg.send_wait_timeout = 20;
    hcfg.recv_wait_timeout = 20;
    /* Domyslne 7 gniazd minus 3 zarezerwowane = 4 dla klienta, a Chrome otwiera
     * do 6. Przy braku gniazd zapytania czekaly albo padaly - dlatego 1 na 3
     * pobrania logu sie nie udawalo. 10 + 3 zapas = 13 <= LWIP_MAX_SOCKETS (16). */
    hcfg.max_open_sockets = 10;
    /* lru_purge zamykal najstarsze polaczenie, czyli czesto pobieranie w toku. */
    hcfg.lru_purge_enable = false;
    hcfg.keep_alive_enable = true;
    hcfg.keep_alive_idle = 5;
    hcfg.keep_alive_interval = 5;
    hcfg.keep_alive_count = 3;

    ESP_ERROR_CHECK(httpd_start(&g_httpd, &hcfg));

    httpd_uri_t u_root = { .uri = "/", .method = HTTP_GET, .handler = handle_root };
    httpd_uri_t u_stats = { .uri = "/api/stats", .method = HTTP_GET, .handler = handle_stats };
    httpd_uri_t u_mdps = { .uri = "/api/mdps", .method = HTTP_POST, .handler = handle_mdps_post };
    httpd_uri_t u_log = { .uri = "/api/log", .method = HTTP_GET, .handler = handle_log_get };
    httpd_uri_t u_clear = { .uri = "/api/log/clear", .method = HTTP_POST, .handler = handle_log_clear };
    httpd_uri_t u_mark = { .uri = "/api/mark", .method = HTTP_POST, .handler = handle_mark };
    httpd_uri_t u_csv = { .uri = "/api/telemetry.csv", .method = HTTP_GET,
                          .handler = handle_telemetry_csv };
    httpd_uri_t u_res = { .uri = "/api/res", .method = HTTP_POST, .handler = handle_res };

    httpd_register_uri_handler(g_httpd, &u_root);
    httpd_register_uri_handler(g_httpd, &u_stats);
    httpd_register_uri_handler(g_httpd, &u_mdps);
    httpd_register_uri_handler(g_httpd, &u_log);
    httpd_register_uri_handler(g_httpd, &u_clear);
    httpd_register_uri_handler(g_httpd, &u_mark);
    httpd_register_uri_handler(g_httpd, &u_csv);
    httpd_register_uri_handler(g_httpd, &u_res);

    /* Probkuje 1 Hz niezaleznie od tego, czy ktos patrzy na strone. */
    BaseType_t t_ok = xTaskCreate(telem_task, "TELEM", 6144, NULL, 4, NULL);
    if (t_ok != pdPASS) {
        ESP_LOGW(TAG, "Nie udalo sie uruchomic zadania telemetrii");
    }

    ESP_LOGI(TAG, "AP '%s' and HTTP server started (no OTA)", cfg->ap_ssid);
    ap_log_clients("po starcie");
    return ESP_OK;
}
