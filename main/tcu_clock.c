/**
 * @file tcu_clock.c
 * @brief Time anchors from the Quectel EG915N (GPS -> network time -> modem RTC).
 */
#include "tcu_clock.h"
#include "board_pins.h"
#include "flash_log.h"

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TAG "TCU_CLOCK"

#define SYNC_FAST_MS   5000    /* until the first sync   */
#define SYNC_SLOW_MS   60000   /* afterwards             */
#define MIN_VALID_YEAR 2025

typedef struct __attribute__((packed)) {
    uint64_t epoch_ms;
    uint64_t uptime_us;
    uint8_t  source;
    uint8_t  nsat;
    uint16_t reserved;
    int32_t  lat_e5;
    int32_t  lon_e5;
} time_rec_t;

static volatile clk_source_t s_last_src = CLK_SRC_NONE;

/* ---------------------------------------------------------------- AT layer */

static bool at_cmd(const char *cmd, char *resp, size_t rsz, uint32_t timeout_ms)
{
    uart_flush_input(MODEM_UART_NUM);
    uart_write_bytes(MODEM_UART_NUM, cmd, strlen(cmd));
    uart_write_bytes(MODEM_UART_NUM, "\r", 1);

    size_t  n        = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    resp[0] = '\0';

    while (esp_timer_get_time() < deadline && n < rsz - 1) {
        int r = uart_read_bytes(MODEM_UART_NUM, (uint8_t *)resp + n, rsz - 1 - n, pdMS_TO_TICKS(20));
        if (r > 0) {
            n += (size_t)r;
            resp[n] = '\0';
            if (strstr(resp, "\r\nOK\r\n") || strstr(resp, "ERROR")) break;
        }
    }
    return strstr(resp, "\r\nOK\r\n") != NULL;
}

/* -------------------------------------------------------------- time maths */

static int64_t days_from_civil(int y, int m, int d)
{
    y -= (m <= 2);
    const int era = (y >= 0 ? y : y - 399) / 400;
    const int yoe = y - era * 400;
    const int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (int64_t)era * 146097 + doe - 719468;
}

static int64_t utc_to_epoch_ms(int y, int mo, int d, int h, int mi, int s, int ms)
{
    return (days_from_civil(y, mo, d) * 86400LL + h * 3600LL + mi * 60LL + s) * 1000LL + ms;
}

static bool plausible(int y, int mo, int d, int h, int mi, int s)
{
    return y >= MIN_VALID_YEAR && y <= 2099 && mo >= 1 && mo <= 12 && d >= 1 && d <= 31 &&
           h >= 0 && h < 24 && mi >= 0 && mi < 60 && s >= 0 && s <= 60;
}

/* "...\"2026/12/02,07:46:20+12,0\"" or "...\"26/12/02,10:46:20+12\"" */
static bool parse_quoted_datetime(const char *p, int64_t *epoch_ms_out, bool apply_tz)
{
    p = strchr(p, '"');
    if (!p) return false;
    p++;

    int y, mo, d, h, mi, s, tz = 0;
    int n = sscanf(p, "%d/%d/%d,%d:%d:%d%d", &y, &mo, &d, &h, &mi, &s, &tz);
    if (n < 6) {
        n = sscanf(p, "%d-%d-%d,%d:%d:%d%d", &y, &mo, &d, &h, &mi, &s, &tz);
        if (n < 6) return false;
    }
    if (y < 100) y += 2000;
    if (n < 7) tz = 0;
    if (!plausible(y, mo, d, h, mi, s)) return false;

    int64_t ms = utc_to_epoch_ms(y, mo, d, h, mi, s, 0);
    if (apply_tz) {
        ms -= (int64_t)tz * 15 * 60 * 1000; /* tz is in quarter hours */
    }
    *epoch_ms_out = ms;
    return true;
}

/* -------------------------------------------------------------- sync paths */

/* +QGPSLOC: 061951.000,31.22252,121.35402,1.0,35.5,3,0.00,0.0,0.0,020126,09 */
static int try_gps(time_rec_t *rec, bool *gps_session_lost)
{
    char r[256];
    *gps_session_lost = false;
    bool ok = at_cmd("AT+QGPSLOC=2", r, sizeof(r), 1500);
    if (!ok) {
        if (strstr(r, "505")) *gps_session_lost = true; /* session not active */
        return 0;
    }
    char *p = strstr(r, "+QGPSLOC:");
    if (!p) return 0;
    p += 9;
    while (*p == ' ') p++;

    char line[160];
    size_t i = 0;
    while (p[i] && p[i] != '\r' && p[i] != '\n' && i < sizeof(line) - 1) {
        line[i] = p[i];
        i++;
    }
    line[i] = '\0';

    char *f[11] = {0};
    int   nf = 0;
    for (char *tok = line; nf < 11;) {
        f[nf++] = tok;
        char *c = strchr(tok, ',');
        if (!c) break;
        *c  = '\0';
        tok = c + 1;
    }
    if (nf < 10 || strlen(f[0]) < 6 || strlen(f[9]) < 6) return 0;

    int hh = (f[0][0] - '0') * 10 + (f[0][1] - '0');
    int mm = (f[0][2] - '0') * 10 + (f[0][3] - '0');
    int ss = (f[0][4] - '0') * 10 + (f[0][5] - '0');
    int ms = 0;
    if (f[0][6] == '.') {
        int mult = 100;
        for (const char *q = &f[0][7]; *q >= '0' && *q <= '9' && mult > 0; q++, mult /= 10) {
            ms += (*q - '0') * mult;
        }
    }
    int dd = (f[9][0] - '0') * 10 + (f[9][1] - '0');
    int mo = (f[9][2] - '0') * 10 + (f[9][3] - '0');
    int yy = 2000 + (f[9][4] - '0') * 10 + (f[9][5] - '0');
    if (!plausible(yy, mo, dd, hh, mm, ss)) return 0;

    rec->epoch_ms = (uint64_t)utc_to_epoch_ms(yy, mo, dd, hh, mm, ss, ms);
    rec->lat_e5   = (int32_t)lround(atof(f[1]) * 1e5);
    rec->lon_e5   = (int32_t)lround(atof(f[2]) * 1e5);
    rec->nsat     = (nf >= 11) ? (uint8_t)atoi(f[10]) : 0;
    rec->source   = CLK_SRC_GPS;
    return 1;
}

static int try_net_time(time_rec_t *rec)
{
    char    r[200];
    int64_t ms;
    if (at_cmd("AT+QLTS=2", r, sizeof(r), 1500)) {
        char *p = strstr(r, "+QLTS:");
        if (p && parse_quoted_datetime(p, &ms, false)) {
            rec->epoch_ms = (uint64_t)ms;
            rec->source   = CLK_SRC_NET;
            return 1;
        }
    }
    if (at_cmd("AT+CCLK?", r, sizeof(r), 1000)) {
        char *p = strstr(r, "+CCLK:");
        if (p && parse_quoted_datetime(p, &ms, true)) {
            rec->epoch_ms = (uint64_t)ms;
            rec->source   = CLK_SRC_CCLK;
            return 1;
        }
    }
    return 0;
}

/* -------------------------------------------------------------------- task */

static void clock_task(void *arg)
{
    (void)arg;
    const uart_config_t cfg = {
        .baud_rate  = MODEM_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(MODEM_UART_NUM, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(MODEM_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(MODEM_UART_NUM, MODEM_TX_PIN, MODEM_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    vTaskDelay(pdMS_TO_TICKS(3000)); /* let the modem boot */

    char resp[128];
    bool echo_off    = false;
    bool gps_started = false;
    bool synced      = false;

    for (;;) {
        if (!at_cmd("AT", resp, sizeof(resp), 600)) {
            echo_off = gps_started = false;
            vTaskDelay(pdMS_TO_TICKS(3000));
            continue;
        }
        if (!echo_off) {
            at_cmd("ATE0", resp, sizeof(resp), 600);
            echo_off = true;
        }
        if (!gps_started) {
            at_cmd("AT+QGPS=1", resp, sizeof(resp), 1500); /* "already on" error is fine */
            gps_started = true;
        }

        time_rec_t rec;
        memset(&rec, 0, sizeof(rec));
        int64_t t0 = esp_timer_get_time();

        bool lost = false;
        int  ok   = try_gps(&rec, &lost);
        if (lost) gps_started = false;
        if (!ok) ok = try_net_time(&rec);

        if (ok) {
            int64_t t1    = esp_timer_get_time();
            rec.uptime_us = (uint64_t)((t0 + t1) / 2);
            flash_log_append(FL_REC_TIME, &rec, sizeof(rec));
            s_last_src = (clk_source_t)rec.source;
            synced     = true;
            ESP_LOGI(TAG, "anchor src=%u epoch_ms=%" PRIu64 " uptime=%.3fs", rec.source, rec.epoch_ms,
                     (double)rec.uptime_us / 1e6);
        }

        vTaskDelay(pdMS_TO_TICKS(synced ? SYNC_SLOW_MS : SYNC_FAST_MS));
    }
}

void tcu_clock_start(void)
{
    xTaskCreate(clock_task, "tcu_clock", 6144, NULL, 2, NULL);
}

clk_source_t tcu_clock_last_source(void)
{
    return s_last_src;
}
