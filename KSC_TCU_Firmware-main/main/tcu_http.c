/**
 * @file tcu_http.c
 * @brief Direct HTTP/HTTPS 5-second telemetry & self-provisioning via Quectel EG915N.
 */
#include "tcu_http.h"
#include "Quectel_gps.h"
#include "Quectel_mqtt.h"
#include "board_config.h"
#include "lsm6dsox.h"
#include "power_trike_ctrl.h"
#include "trike_sensors.h"
#include "windcon_ctrl.h"

#include "cJSON.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TAG "TCU_HTTP"
#define NVS_NS "tcu_http"
#define NVS_KEY_TOKEN "token"

extern char deviceSerial[13];

static char s_token[64] = {0};
static bool s_pdp_ok = false;
static char s_last_url[192] = {0};
static uint8_t s_consec_fail = 0;

static bool http_post_json(const char *path, const char *json_body, int *http_code_out,
                           char *resp_body, size_t resp_sz);

/* =========================================================================
 * OFFLINE TELEMETRY RING BUFFER (64 x 5s frames = >5 min cellular outage)
 * ========================================================================= */
#define OFFLINE_BUF_CAP   64
#define OFFLINE_MAX_JSON  768

typedef struct {
    int64_t captured_us;
    char    json[OFFLINE_MAX_JSON];
} offline_slot_t;

static offline_slot_t s_offline_buf[OFFLINE_BUF_CAP];
static uint16_t       s_off_head  = 0;
static uint16_t       s_off_count = 0;

static void offline_push(const char *json, int64_t captured_us)
{
    if (!json) return;
    uint16_t idx;
    if (s_off_count < OFFLINE_BUF_CAP) {
        idx = (s_off_head + s_off_count) % OFFLINE_BUF_CAP;
        s_off_count++;
    } else {
        /* Overwrite oldest frame when full */
        idx = s_off_head;
        s_off_head = (s_off_head + 1) % OFFLINE_BUF_CAP;
    }
    s_offline_buf[idx].captured_us = captured_us;
    strncpy(s_offline_buf[idx].json, json, OFFLINE_MAX_JSON - 1);
    s_offline_buf[idx].json[OFFLINE_MAX_JSON - 1] = '\0';
    ESP_LOGW(TAG, "Offline buffer stored frame (%u/%u queued)", s_off_count, OFFLINE_BUF_CAP);
}

static void offline_drain_batch(int max_drain)
{
    int sent = 0;
    while (s_off_count > 0 && sent < max_drain) {
        offline_slot_t *slot = &s_offline_buf[s_off_head];
        int64_t age_s = (esp_timer_get_time() - slot->captured_us) / 1000000LL;
        if (age_s < 0) age_s = 0;

        /* Inject current token + age_s + buffered=true before replaying */
        cJSON *obj = cJSON_Parse(slot->json);
        if (!obj) {
            s_off_head = (s_off_head + 1) % OFFLINE_BUF_CAP;
            s_off_count--;
            continue;
        }
        cJSON_ReplaceItemInObject(obj, "token", cJSON_CreateString(s_token));
        cJSON_AddBoolToObject(obj, "buffered", true);
        cJSON_AddNumberToObject(obj, "age_s", (double)age_s);
        char *body = cJSON_PrintUnformatted(obj);
        cJSON_Delete(obj);
        if (!body) break;

        int code = 0;
        bool ok = http_post_json("/api/tcu/telemetry", body, &code, NULL, 0);
        free(body);
        if (ok && code == 200) {
            s_off_head = (s_off_head + 1) % OFFLINE_BUF_CAP;
            s_off_count--;
            sent++;
            ESP_LOGI(TAG, "Offline buffer drained 1 frame (age=%llds, %u left)", (long long)age_s, s_off_count);
        } else {
            break; /* Still offline — retry next cycle */
        }
    }
}

static bool load_token(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    size_t len = sizeof(s_token);
    esp_err_t err = nvs_get_str(h, NVS_KEY_TOKEN, s_token, &len);
    nvs_close(h);
    return (err == ESP_OK && strlen(s_token) >= 8);
}

static void save_token(const char *tok)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, NVS_KEY_TOKEN, tok);
    nvs_commit(h);
    nvs_close(h);
}

static void clear_token(void)
{
    s_token[0] = '\0';
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_erase_key(h, NVS_KEY_TOKEN);
    nvs_commit(h);
    nvs_close(h);
}

/* Raw AT helper on BOARD_MODEM_UART_NUM */
static bool modem_at(const char *cmd, const char *expect, char *out, size_t out_sz, uint32_t timeout_ms)
{
    uart_flush_input(BOARD_MODEM_UART_NUM);
    uart_write_bytes(BOARD_MODEM_UART_NUM, cmd, strlen(cmd));
    uart_write_bytes(BOARD_MODEM_UART_NUM, "\r\n", 2);

    size_t n = 0;
    if (out && out_sz > 0) out[0] = '\0';
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    char local[512] = {0};
    char *buf = (out && out_sz > 0) ? out : local;
    size_t bsz = (out && out_sz > 0) ? out_sz : sizeof(local);

    while (esp_timer_get_time() < deadline && n < bsz - 1) {
        int r = uart_read_bytes(BOARD_MODEM_UART_NUM, (uint8_t *)buf + n, bsz - 1 - n, pdMS_TO_TICKS(10));
        if (r > 0) {
            n += (size_t)r;
            buf[n] = '\0';
            if (expect && strstr(buf, expect)) return true;
            if (strstr(buf, "ERROR")) return false;
        }
    }
    return (expect == NULL);
}

/* Raw payload write helper (no trailing CRLF) for QHTTPURL / QHTTPPOST data phase */
static bool modem_send_raw(const char *data, size_t len, const char *expect, char *out, size_t out_sz, uint32_t timeout_ms)
{
    uart_flush_input(BOARD_MODEM_UART_NUM);
    uart_write_bytes(BOARD_MODEM_UART_NUM, data, len);

    size_t n = 0;
    if (out && out_sz > 0) out[0] = '\0';
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    char local[512] = {0};
    char *buf = (out && out_sz > 0) ? out : local;
    size_t bsz = (out && out_sz > 0) ? out_sz : sizeof(local);

    while (esp_timer_get_time() < deadline && n < bsz - 1) {
        int r = uart_read_bytes(BOARD_MODEM_UART_NUM, (uint8_t *)buf + n, bsz - 1 - n, pdMS_TO_TICKS(10));
        if (r > 0) {
            n += (size_t)r;
            buf[n] = '\0';
            if (expect && strstr(buf, expect)) return true;
            if (strstr(buf, "ERROR")) return false;
        }
    }
    return (expect == NULL);
}

static size_t s_apn_idx = 0;

/* Ensure PDP context 1 is active with a valid IP; tries APNs in rotation */
static bool ensure_pdp_active(bool force_next_apn)
{
    char rsp[160] = {0};
    if (!force_next_apn &&
        modem_at("AT+QIACT?", "OK", rsp, sizeof(rsp), 3000) &&
        strstr(rsp, "+QIACT: 1,1,")) {
        return true;
    }

    const char *apns[] = { "safaricom", "internet", "iot.safaricom.com", "" };
    const size_t n_apns = sizeof(apns) / sizeof(apns[0]);
    if (force_next_apn) {
        s_apn_idx = (s_apn_idx + 1) % n_apns;
    }

    for (size_t k = 0; k < n_apns; k++) {
        const char *apn = apns[(s_apn_idx + k) % n_apns];
        char apn_cmd[96];
        snprintf(apn_cmd, sizeof(apn_cmd), "AT+QICSGP=1,1,\"%s\",\"\",\"\",1", apn);
        modem_at("AT+QIDEACT=1", "OK", NULL, 0, 5000);
        modem_at(apn_cmd, "OK", NULL, 0, 3000);
        memset(rsp, 0, sizeof(rsp));
        if (modem_at("AT+QIACT=1", "OK", rsp, sizeof(rsp), 15000)) {
            memset(rsp, 0, sizeof(rsp));
            if (modem_at("AT+QIACT?", "OK", rsp, sizeof(rsp), 3000) && strstr(rsp, "+QIACT: 1,1,")) {
                s_apn_idx = (s_apn_idx + k) % n_apns;
                ESP_LOGI(TAG, "PDP active (APN='%s'): %s", apn, rsp);
                return true;
            }
        }
        ESP_LOGW(TAG, "PDP activate failed for APN='%s' (%s)", apn, rsp);
    }
    return false;
}

static bool http_post_json(const char *path, const char *json_body, int *http_code_out,
                           char *resp_body, size_t resp_sz)
{
    if (uart_modem_mutex && xSemaphoreTake(uart_modem_mutex, pdMS_TO_TICKS(10000)) != pdTRUE) {
        ESP_LOGW(TAG, "Modem mutex timeout");
        return false;
    }

    bool result = false;
    if (!s_pdp_ok) {
        if (!ensure_pdp_active(false)) {
            ESP_LOGW(TAG, "No active PDP context — skipping HTTP POST");
            goto done;
        }
        s_pdp_ok = true;
    }

    char url[192];
    snprintf(url, sizeof(url), "%s%s", TCU_HTTP_BASE_URL, path);

    char cmd[64];
    char err_rsp[128] = {0};

    /* Cache AT+QHTTPURL on the modem — only re-send when URL changes or after an error */
    if (strcmp(s_last_url, url) != 0) {
        snprintf(cmd, sizeof(cmd), "AT+QHTTPURL=%u,30", (unsigned)strlen(url));
        if (!modem_at(cmd, "CONNECT", err_rsp, sizeof(err_rsp), 5000)) {
            ESP_LOGW(TAG, "QHTTPURL failed: %s", err_rsp);
            s_pdp_ok = false;
            goto done;
        }
        if (!modem_send_raw(url, strlen(url), "OK", err_rsp, sizeof(err_rsp), 5000)) {
            ESP_LOGW(TAG, "URL send failed: %s", err_rsp);
            s_pdp_ok = false;
            goto done;
        }
        strncpy(s_last_url, url, sizeof(s_last_url) - 1);
        s_last_url[sizeof(s_last_url) - 1] = '\0';
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    snprintf(cmd, sizeof(cmd), "AT+QHTTPPOST=%u,20,20", (unsigned)strlen(json_body));
    if (!modem_at(cmd, "CONNECT", err_rsp, sizeof(err_rsp), 20000)) {
        ESP_LOGW(TAG, "QHTTPPOST connect failed: %s", err_rsp);
        s_last_url[0] = '\0';
        s_pdp_ok = false;
        if (++s_consec_fail >= 3) {
            /* After 3 consecutive failures, probe raw TCP:443 to detect APN firewall & rotate APN */
            char d[160] = {0};
            modem_at("AT+QIOPEN=1,0,\"TCP\",\"216.24.57.16\",443,0,0", "+QIOPEN:", d, sizeof(d), 8000);
            ESP_LOGW(TAG, "Raw TCP 216.24.57.16:443 -> %s", d);
            modem_at("AT+QICLOSE=0", "OK", NULL, 0, 2000);
            s_pdp_ok = ensure_pdp_active(true);
            s_consec_fail = 0;
        }
        goto done;
    }

    char post_rsp[256] = {0};
    if (!modem_send_raw(json_body, strlen(json_body), "+QHTTPPOST:", post_rsp, sizeof(post_rsp), 20000)) {
        ESP_LOGW(TAG, "QHTTPPOST timeout/err: %s", post_rsp);
        s_last_url[0] = '\0';
        goto done;
    }

    /* +QHTTPPOST: <err>,<httprspcode>,<content_length> */
    int err = -1, code = 0;
    char *p = strstr(post_rsp, "+QHTTPPOST:");
    if (p) sscanf(p, "+QHTTPPOST: %d,%d", &err, &code);
    if (http_code_out) *http_code_out = code;
    if (err != 0) {
        ESP_LOGW(TAG, "QHTTPPOST err=%d code=%d", err, code);
        s_last_url[0] = '\0';
        s_pdp_ok = false;
        goto done;
    }

    s_consec_fail = 0;

    if (resp_body && resp_sz > 0) {
        resp_body[0] = '\0';
        modem_at("AT+QHTTPREAD=10", "+QHTTPREAD:", resp_body, resp_sz, 3000);
    }
    result = true;

done:
    if (uart_modem_mutex) xSemaphoreGive(uart_modem_mutex);
    return result;
}

static bool do_provision(void)
{
    char dev_name[32];
    snprintf(dev_name, sizeof(dev_name), "TCU_%s", deviceSerial[0] ? deviceSerial : "UNKNOWN");

    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "deviceName", dev_name);
    cJSON_AddStringToObject(root, "provisionDeviceKey", PROVISION_KEY);
    cJSON_AddStringToObject(root, "provisionDeviceSecret", PROVISION_SECRET);
    char *body = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!body) return false;

    int code = 0;
    char rsp[512] = {0};
    bool ok = http_post_json("/api/tcu/provision", body, &code, rsp, sizeof(rsp));
    free(body);

    if (!ok || code != 200) {
        ESP_LOGW(TAG, "Provision failed (http=%d)", code);
        return false;
    }

    char *js = strchr(rsp, '{');
    if (!js) return false;
    cJSON *parsed = cJSON_Parse(js);
    if (!parsed) return false;

    cJSON *tok = cJSON_GetObjectItem(parsed, "token");
    bool saved = false;
    if (cJSON_IsString(tok) && tok->valuestring && strlen(tok->valuestring) >= 8) {
        strncpy(s_token, tok->valuestring, sizeof(s_token) - 1);
        save_token(s_token);
        ESP_LOGI(TAG, "Provisioned OK as %s", dev_name);
        saved = true;
    }
    cJSON_Delete(parsed);
    return saved;
}

static void tcu_http_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(5000)); /* Let modem & WINDCON initialize */

    /* Configure PDP APN + DNS + Quectel HTTP + TLS 1.2 under uart_modem_mutex */
    if (!uart_modem_mutex || xSemaphoreTake(uart_modem_mutex, pdMS_TO_TICKS(10000)) == pdTRUE) {
        ensure_pdp_active(false);
        const char *cfg_cmds[] = {
            "AT+QIDNSCFG=1,\"8.8.8.8\",\"1.1.1.1\"",
            "AT+QHTTPCFG=\"contextid\",1",
            "AT+QHTTPCFG=\"contenttype\",4",
            "AT+QHTTPCFG=\"sslctxid\",1",
            "AT+QSSLCFG=\"sslversion\",1,3",
            "AT+QSSLCFG=\"ciphersuite\",1,0xFFFF",
            "AT+QSSLCFG=\"seclevel\",1,0",
            "AT+QSSLCFG=\"sni\",1,1",
            "AT+QSSLCFG=\"ignorelocaltime\",1,1",
        };
        for (size_t i = 0; i < sizeof(cfg_cmds) / sizeof(cfg_cmds[0]); i++) {
            char cfg_rsp[64] = {0};
            bool ok = modem_at(cfg_cmds[i], "OK", cfg_rsp, sizeof(cfg_rsp), 2000);
            ESP_LOGI(TAG, "CFG [%s] -> %s", cfg_cmds[i], ok ? "OK" : cfg_rsp);
        }
        if (uart_modem_mutex) xSemaphoreGive(uart_modem_mutex);
    }

    load_token();

    for (;;) {
        int64_t t0 = esp_timer_get_time();

        if (!s_token[0]) {
            if (!do_provision()) {
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }
        }

        cJSON *root = cJSON_CreateObject();
        cJSON_AddStringToObject(root, "token", s_token);
        cJSON_AddStringToObject(root, "1", deviceSerial);
        cJSON_AddBoolToObject(root, "11", trike_ctrl_get_power_confirmation());

        trike_sensor_data_t sensors;
        if (trike_sensors_read_all(&sensors) == ESP_OK && sensors.valid) {
            cJSON_AddNumberToObject(root, "13", sensors.voltage_v);
            cJSON_AddNumberToObject(root, "14", sensors.current_a);
            cJSON_AddNumberToObject(root, "16", sensors.temperature_c);
        }

        gps_position_t gps;
        if (gps_get_latest_position(&gps) == ESP_OK && gps.valid) {
            cJSON_AddNumberToObject(root, "4", gps.latitude);
            cJSON_AddNumberToObject(root, "5", gps.longitude);
            cJSON_AddNumberToObject(root, "6", gps.altitude);
            cJSON_AddNumberToObject(root, "7", gps.satellites);
            cJSON_AddNumberToObject(root, "8", gps.speed_kmh);
            cJSON_AddNumberToObject(root, "9", gps.fix);
        }

        lsm6dsox_publish_stats_t imu_stats;
        if (lsm6dsox_get_snapshot_rms(&imu_stats, 5) == ESP_OK && imu_stats.windows_captured > 0) {
            cJSON_AddNumberToObject(root, "17", imu_stats.x_rms60_mg);
            cJSON_AddNumberToObject(root, "18", imu_stats.y_rms60_mg);
            cJSON_AddNumberToObject(root, "19", imu_stats.z_rms60_mg);
            cJSON_AddNumberToObject(root, "20", imu_stats.magnitude_rms60_mg);
            cJSON_AddNumberToObject(root, "21", imu_stats.x_peak_signed_mg);
            cJSON_AddNumberToObject(root, "22", imu_stats.y_peak_signed_mg);
            cJSON_AddNumberToObject(root, "23", imu_stats.z_peak_signed_mg);
            cJSON_AddNumberToObject(root, "24", lsm6dsox_check_clear_impact() ? 1 : 0);
            cJSON_AddBoolToObject(root,   "25", lsm6dsox_is_in_motion());
            cJSON_AddNumberToObject(root, "imu_gx", imu_stats.gx_rms_dps);
            cJSON_AddNumberToObject(root, "imu_gy", imu_stats.gy_rms_dps);
            cJSON_AddNumberToObject(root, "imu_gz", imu_stats.gz_rms_dps);
        }

        windcon_telemetry_t wc;
        if (windcon_ctrl_get_latest(&wc)) {
            cJSON_AddNumberToObject(root, "12", wc.battery_soc_pct);
            cJSON_AddNumberToObject(root, "wc_rpm", wc.motor_rpm);
            cJSON_AddNumberToObject(root, "wc_kmh", wc.road_speed_kmh);
            cJSON_AddNumberToObject(root, "wc_vbus", wc.bus_voltage_v);
            cJSON_AddNumberToObject(root, "wc_ibus", wc.bus_current_a);
            cJSON_AddNumberToObject(root, "wc_imot", wc.motor_current_a);
            cJSON_AddNumberToObject(root, "wc_iu", wc.phase_u_a);
            cJSON_AddNumberToObject(root, "wc_iv", wc.phase_v_a);
            cJSON_AddNumberToObject(root, "wc_iw", wc.phase_w_a);
            cJSON_AddNumberToObject(root, "wc_sref", wc.speed_ref_rpm);
            cJSON_AddNumberToObject(root, "wc_pos", wc.position_pulses);
            cJSON_AddNumberToObject(root, "wc_wmode", wc.work_mode);
            cJSON_AddNumberToObject(root, "wc_rmode", wc.run_mode);
            cJSON_AddNumberToObject(root, "wc_mux", wc.mux_ch);
            cJSON_AddNumberToObject(root, "wc_pwr", wc.dc_power_w);
            cJSON_AddNumberToObject(root, "wc_soc", wc.battery_soc_pct);
            cJSON_AddNumberToObject(root, "wc_thr_mv", wc.throttle_mv);
            cJSON_AddNumberToObject(root, "wc_thr_pct", wc.throttle_pct);
            cJSON_AddNumberToObject(root, "wc_brk_mv", wc.brake_mv);
            cJSON_AddNumberToObject(root, "wc_tctrl", wc.controller_temp_c);
            cJSON_AddNumberToObject(root, "wc_tmot", wc.motor_temp_c);
            cJSON_AddNumberToObject(root, "wc_odo", wc.odometer_km);
            cJSON_AddNumberToObject(root, "wc_stat", wc.work_status);
            cJSON_AddNumberToObject(root, "wc_flt", wc.fault_code);
            cJSON_AddNumberToObject(root, "wc_io", wc.io_input_status);
            cJSON_AddBoolToObject(root, "wc_lock", wc.is_locked);
            cJSON_AddStringToObject(root, "wc_gear", windcon_drive_state_str(wc.drive_state));
            cJSON_AddBoolToObject(root, "wc_park", wc.is_park_btn);
            cJSON_AddBoolToObject(root, "wc_neut", wc.is_neutral);
            cJSON_AddBoolToObject(root, "wc_fwd", wc.is_forward_sw);
            cJSON_AddBoolToObject(root, "wc_rev", wc.is_reverse_sw);
            cJSON_AddBoolToObject(root, "wc_brk_sw", wc.is_brake_sw);
        }

        char *body = cJSON_PrintUnformatted(root);
        cJSON_Delete(root);

        if (body) {
            int code = 0;
            char rsp[512] = {0};
            bool ok = http_post_json("/api/tcu/telemetry", body, &code, rsp, sizeof(rsp));

            if (code == 401) {
                ESP_LOGW(TAG, "HTTP 401 — clearing token to re-provision");
                clear_token();
                offline_push(body, t0);
            } else if (ok && code == 200) {
                ESP_LOGI(TAG, "Telemetry POST OK (http=200) -> Render (buf=%u)", s_off_count);
                char *js = strchr(rsp, '{');
                if (js) {
                    cJSON *parsed = cJSON_Parse(js);
                    if (parsed) {
                        cJSON *cmd = cJSON_GetObjectItem(parsed, "cmd");
                        if (cJSON_IsObject(cmd)) {
                            cJSON *tc = cJSON_GetObjectItem(cmd, "trike_ctrl");
                            if (cJSON_IsNumber(tc)) {
                                ESP_LOGW(TAG, "Remote HTTP command: trike_ctrl=%d", tc->valueint);
                                trike_ctrl_handle_command(tc->valueint);
                            }
                        }
                        cJSON_Delete(parsed);
                    }
                }
                /* Drain 1 buffered offline frame per cycle so live updates stay snappy */
                if (s_off_count > 0) {
                    offline_drain_batch(1);
                }
            } else {
                /* Link down or server unreachable — keep frame in offline ring buffer */
                offline_push(body, t0);
            }
            free(body);
        }

        int64_t elapsed_ms = (esp_timer_get_time() - t0) / 1000LL;
        int64_t rem_ms = TCU_HTTP_POST_INTERVAL_MS - elapsed_ms;
        if (rem_ms < 100LL) rem_ms = 100LL;
        vTaskDelay(pdMS_TO_TICKS((uint32_t)rem_ms));
    }
}

void tcu_http_start(void)
{
    xTaskCreate(tcu_http_task, "tcu_http", 6144, NULL, 4, NULL);
}
