/**
 * @file tcu_ap.c
 * @brief ESP32-S3 SoftAP ("Kilikawi-TCU-Logger" @ 192.168.4.1) with live telemetry UI,
 *        Start/Pause/Erase/Download controls, and Modbus ASCII Read/Write (0x03 / 0x06).
 */
#include "tcu_ap.h"
#include "tcu_ap_html.h"
#include "flash_log.h"
#include "windcon_modbus.h"

#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs_flash.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TAG      "TCU_AP"
#define AP_SSID  "Kilikawi-TCU-Logger"
#define AP_PASS  "kilikawi2026"

#define AP_RAW_MAX 219

static SemaphoreHandle_t s_state_mux = NULL;
static tcu_live_state_t  s_live      = {0};
static uint16_t          s_raw_regs[AP_RAW_MAX] = {0};
static uint8_t           s_raw_valid[28]        = {0};
static uint16_t          s_raw_base             = 0x1000;
static uint16_t          s_raw_count            = 0;
static uint32_t          s_raw_seq              = 0;
static volatile bool     s_logging   = true;
static volatile bool     s_reinit    = false;

void tcu_ap_update_live(const tcu_live_state_t *st)
{
    if (!st) return;
    if (s_state_mux) xSemaphoreTake(s_state_mux, portMAX_DELAY);
    s_live = *st;
    if (s_state_mux) xSemaphoreGive(s_state_mux);
}

void tcu_ap_update_raw_regs(uint16_t base_addr, const uint16_t *words,
                            const uint8_t *valid_mask, uint16_t count, uint32_t seq)
{
    if (!words || !valid_mask) return;
    if (count > AP_RAW_MAX) count = AP_RAW_MAX;
    if (s_state_mux) xSemaphoreTake(s_state_mux, portMAX_DELAY);
    s_raw_base  = base_addr;
    s_raw_count = count;
    s_raw_seq   = seq;
    memcpy(s_raw_regs, words, count * sizeof(uint16_t));
    memcpy(s_raw_valid, valid_mask, sizeof(s_raw_valid));
    if (s_state_mux) xSemaphoreGive(s_state_mux);
}

bool tcu_ap_is_logging_enabled(void)
{
    return s_logging;
}

bool tcu_ap_consume_reinit_flag(void)
{
    if (!s_reinit) return false;
    s_reinit = false;
    return true;
}

/* Embedded Web UI is defined in tcu_ap_html.h (INDEX_HTML). */

/* ------------------------------------------------------------- HTTP Handlers */

static esp_err_t handle_index(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_regs(httpd_req_t *req)
{
    uint16_t vals[AP_RAW_MAX];
    uint8_t  valid[28];
    uint16_t base = 0x1000, count = 0;
    uint32_t seq = 0;

    if (s_state_mux) xSemaphoreTake(s_state_mux, portMAX_DELAY);
    base  = s_raw_base;
    count = s_raw_count;
    seq   = s_raw_seq;
    memcpy(vals, s_raw_regs, sizeof(vals));
    memcpy(valid, s_raw_valid, sizeof(valid));
    if (s_state_mux) xSemaphoreGive(s_state_mux);

    char *buf = malloc(2048);
    if (!buf) return httpd_resp_send_500(req);
    int pos = snprintf(buf, 2048, "{\"base\":%u,\"count\":%u,\"seq\":%" PRIu32 ",\"vals\":[",
                       (unsigned)base, (unsigned)count, seq);
    for (uint16_t i = 0; i < count && pos < 1750; i++) {
        pos += snprintf(buf + pos, 2048 - pos, "%s%u", i ? "," : "", (unsigned)vals[i]);
    }
    pos += snprintf(buf + pos, 2048 - pos, "],\"valid\":[");
    for (size_t i = 0; i < sizeof(valid) && pos < 2030; i++) {
        pos += snprintf(buf + pos, 2048 - pos, "%s%u", i ? "," : "", (unsigned)valid[i]);
    }
    pos += snprintf(buf + pos, 2048 - pos, "]}");

    httpd_resp_set_type(req, "application/json");
    esp_err_t res = httpd_resp_send(req, buf, pos);
    free(buf);
    return res;
}

static esp_err_t handle_live(httpd_req_t *req)
{
    tcu_live_state_t st;
    if (s_state_mux) xSemaphoreTake(s_state_mux, portMAX_DELAY);
    st = s_live;
    if (s_state_mux) xSemaphoreGive(s_state_mux);

    char buf[512];
    int n = snprintf(buf, sizeof(buf),
        "{\"logging\":%s,\"online\":%s,\"seq\":%" PRIu32 ",\"boot_id\":%" PRIu32
        ",\"used_sec\":%" PRIu32 ",\"total_sec\":%" PRIu32
        ",\"vbus\":%.1f,\"soc\":%u,\"ibus\":%.1f,\"imot\":%.1f"
        ",\"iu\":%.1f,\"iv\":%.1f,\"iw\":%.1f"
        ",\"rpm\":%d,\"sref\":%d,\"kmh\":%.2f,\"thr\":%d,\"brk\":%d"
        ",\"ctemp\":%d,\"mtemp\":%d,\"stat\":%u,\"flt\":%u,\"io\":%u,\"odo\":%.1f,\"fails\":%u}",
        s_logging ? "true" : "false",
        st.controller_online ? "true" : "false",
        st.sample_seq, flash_log_boot_id(),
        flash_log_used_sectors(), flash_log_sector_count(),
        st.vbus_v, st.soc_pct, st.ibus_a, st.imot_a,
        st.iu_a, st.iv_a, st.iw_a,
        (int)st.rpm, (int)st.sref_rpm, st.kmh, (int)st.thr_mv, (int)st.brk_mv,
        (int)st.ctemp_c, (int)st.mtemp_c, st.work_status, st.fault_code, st.io_status,
        st.odo_km, st.failed_blocks);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, n);
}

static esp_err_t handle_control(httpd_req_t *req)
{
    char q[64] = {0}, act[16] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        httpd_query_key_value(q, "action", act, sizeof(act));
    }
    if (strcmp(act, "pause") == 0) {
        s_logging = false;
    } else if (strcmp(act, "start") == 0) {
        s_logging = true;
    }
    char rsp[64];
    int n = snprintf(rsp, sizeof(rsp), "{\"ok\":true,\"logging\":%s}", s_logging ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, rsp, n);
}

static esp_err_t handle_erase(httpd_req_t *req)
{
    bool prev = s_logging;
    s_logging = false;
    vTaskDelay(pdMS_TO_TICKS(50));
    uint32_t erased_sec = flash_log_used_sectors();
    esp_err_t err = flash_log_erase_used();
    if (err == ESP_OK) {
        s_reinit = true;
    }
    s_logging = prev;

    char rsp[128];
    int n = snprintf(rsp, sizeof(rsp),
                     "{\"ok\":%s,\"erased_sectors\":%" PRIu32 ",\"erased_kb\":%" PRIu32 ",\"err\":\"%s\"}",
                     err == ESP_OK ? "true" : "false", erased_sec, erased_sec * 4, esp_err_to_name(err));
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, rsp, n);
}

static esp_err_t handle_download(httpd_req_t *req)
{
    uint32_t used = flash_log_used_sectors();
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"datalog.bin\"");

    uint8_t *sec_buf = malloc(FL_SECTOR_SIZE);
    if (!sec_buf) {
        return httpd_resp_send_500(req);
    }
    for (uint32_t s = 0; s < used; s++) {
        if (flash_log_read_sector(s, sec_buf, FL_SECTOR_SIZE) != ESP_OK) break;
        if (httpd_resp_send_chunk(req, (const char *)sec_buf, FL_SECTOR_SIZE) != ESP_OK) {
            free(sec_buf);
            return ESP_FAIL;
        }
    }
    free(sec_buf);
    return httpd_resp_send_chunk(req, NULL, 0);
}

static bool parse_u16_arg(const char *s, uint16_t *out)
{
    if (!s || !s[0]) return false;
    char *end = NULL;
    long v = strtol(s, &end, 0);
    if (end == s || v < -32768 || v > 65535) return false;
    *out = (uint16_t)(v & 0xFFFF);
    return true;
}

static esp_err_t handle_reg_get(httpd_req_t *req)
{
    char q[64] = {0}, a_str[16] = {0};
    uint16_t addr = 0;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK ||
        httpd_query_key_value(q, "addr", a_str, sizeof(a_str)) != ESP_OK ||
        !parse_u16_arg(a_str, &addr)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Provide ?addr=0x107A");
    }

    uint16_t val = 0;
    wc_status_t st = wc_read_words(addr, 1, &val, 3);
    char rsp[160];
    int n = snprintf(rsp, sizeof(rsp),
                     "{\"ok\":%s,\"status\":%d,\"addr\":\"0x%04X\",\"raw_u16\":%u,\"raw_s16\":%d,\"hex\":\"0x%04X\"}",
                     st == WC_OK ? "true" : "false", (int)st, addr, (unsigned)val, (int)(int16_t)val, (unsigned)val);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, rsp, n);
}

static esp_err_t handle_reg_post(httpd_req_t *req)
{
    char q[96] = {0}, a_str[16] = {0}, v_str[16] = {0};
    uint16_t addr = 0, val = 0;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK ||
        httpd_query_key_value(q, "addr", a_str, sizeof(a_str)) != ESP_OK ||
        httpd_query_key_value(q, "val", v_str, sizeof(v_str)) != ESP_OK ||
        !parse_u16_arg(a_str, &addr) || !parse_u16_arg(v_str, &val)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Provide ?addr=0x107A&val=350");
    }

    wc_status_t st = wc_write_word(addr, val, 3);
    uint16_t rb = 0;
    bool rb_ok = false;
    if (st == WC_OK && addr != 0x1004) {
        rb_ok = (wc_read_words(addr, 1, &rb, 2) == WC_OK);
    }

    char rsp[192];
    int n = snprintf(rsp, sizeof(rsp),
                     "{\"ok\":%s,\"status\":%d,\"addr\":\"0x%04X\",\"written\":%u,\"readback_ok\":%s,\"readback\":%u}",
                     st == WC_OK ? "true" : "false", (int)st, addr, (unsigned)val,
                     rb_ok ? "true" : "false", (unsigned)rb);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, rsp, n);
}

/* ----------------------------------------------------------- AP + HTTP Init */

void tcu_ap_start(void)
{
    s_state_mux = xSemaphoreCreateMutex();

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "NVS init failed: %s", esp_err_to_name(ret));
        return;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t ap_cfg = {
        .ap = {
            .ssid           = AP_SSID,
            .ssid_len       = (uint8_t)strlen(AP_SSID),
            .password       = AP_PASS,
            .channel        = 1,
            .max_connection = 4,
            .authmode       = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    /* Cap SoftAP TX power to 8.5 dBm (34 * 0.25 dBm) to prevent USB brownout spikes */
    esp_wifi_set_max_tx_power(34);

    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    hcfg.stack_size = 6144;
    hcfg.max_uri_handlers = 10;
    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &hcfg) == ESP_OK) {
        static const httpd_uri_t uris[] = {
            { .uri = "/",             .method = HTTP_GET,  .handler = handle_index    },
            { .uri = "/api/live",     .method = HTTP_GET,  .handler = handle_live     },
            { .uri = "/api/regs",     .method = HTTP_GET,  .handler = handle_regs     },
            { .uri = "/api/control",  .method = HTTP_POST, .handler = handle_control  },
            { .uri = "/api/erase",    .method = HTTP_POST, .handler = handle_erase    },
            { .uri = "/api/download", .method = HTTP_GET,  .handler = handle_download },
            { .uri = "/api/reg",      .method = HTTP_GET,  .handler = handle_reg_get  },
            { .uri = "/api/reg",      .method = HTTP_POST, .handler = handle_reg_post },
        };
        for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
            httpd_register_uri_handler(srv, &uris[i]);
        }
        ESP_LOGI(TAG, "SoftAP '%s' (pass '%s') ready at http://192.168.4.1/", AP_SSID, AP_PASS);
    } else {
        ESP_LOGE(TAG, "HTTP server start failed");
    }
}
