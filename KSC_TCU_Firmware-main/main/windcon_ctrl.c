/**
 * @file windcon_ctrl.c
 * @brief WINDCON EV Motor Controller — Read-Only 2 Hz Modbus ASCII (7E1) Poller
 *        Synced with rs485-unit-test (RX pull-up, CH3-first auto-scan, clipped/slipped recovery).
 */
#include "windcon_ctrl.h"
#include "board_config.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

#define TAG "WINDCON_CTRL"

#define WC_STATION_ADDR     0x01
#define WC_FUNC_READ        0x03
#define WC_Q13_SCALE        0.0001220703125f

/* WINDCON Register Map */
#define REG_WORK_MODE       0x1007
#define REG_RUN_MODE        0x1008
#define REG_SPEED_REF_PU    0x1009
#define REG_BUS_VOLTAGE     0x100D
#define REG_BATTERY_SOC     0x100E
#define REG_DRIVER_TEMP     0x1010
#define REG_MOTOR_TEMP      0x1011
#define REG_THROTTLE_MV     0x1012
#define REG_FAULT_CODE      0x1013
#define REG_WORK_STATUS     0x1014
#define REG_IO_INPUT_STATUS 0x1015
#define REG_BRAKE_MV        0x1017
#define REG_POSITION_FDB    0x1018
#define REG_ROAD_SPEED      0x101C
#define REG_ODOMETER        0x101D
#define REG_ACC_MAX_MV      0x1038
#define REG_ACC_MIN_MV      0x1039
#define REG_PHASE_IU        0x1048
#define REG_PHASE_IV        0x104B
#define REG_PHASE_IW        0x104E
#define REG_BUS_CURRENT     0x1051
#define REG_SPEED_FEEDBACK  0x10BC
#define REG_SPEED_REF_RPM   0x10BD
#define REG_CURRENT_FDB     0x10BE

typedef struct {
    uint8_t     ch_num;
    uint8_t     sel_a;
    uint8_t     sel_b;
    const char *label;
} wc_mux_t;

static const wc_mux_t s_mux[3] = {
    {1, 0, 0, "CH1 (A=0,B=0)"},
    {2, 1, 0, "CH2 (A=1,B=0)"},
    {3, 0, 1, "CH3 (A=0,B=1)"},
};

static SemaphoreHandle_t   s_lock;
static windcon_telemetry_t s_latest;

/* ----------------------------------------------------- Modbus ASCII helpers */

static uint8_t lrc8(const uint8_t *d, size_t n)
{
    uint32_t s = 0;
    for (size_t i = 0; i < n; i++) s += d[i];
    return (uint8_t)((0x100U - (s & 0xFFU)) & 0xFFU);
}

static int hex_nib(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool hex_byte(char hi, char lo, uint8_t *out)
{
    int h = hex_nib(hi), l = hex_nib(lo);
    if (h < 0 || l < 0) return false;
    *out = (uint8_t)((h << 4) | l);
    return true;
}

static bool recover_slipped(const uint8_t *rx, int rx_len, size_t expected_chars,
                            char *out, size_t out_size)
{
    if (expected_chars + 1 > out_size) return false;
    int start = -1, missing = 0;

    for (int i = 0; i <= rx_len - (int)expected_chars; i++) {
        if ((rx[i] & 0x7F) == 0x02 && (rx[i + 1] & 0x7F) == 0x0A &&
            (rx[i + 2] & 0x7F) == 0x02 && (rx[i + 3] & 0x7F) == 0x1A) {
            start = i; missing = 0; break;
        }
    }
    if (start < 0) {
        for (int i = 0; i <= rx_len - ((int)expected_chars - 1); i++) {
            if ((rx[i] & 0x7F) == 0x0A && (rx[i + 1] & 0x7F) == 0x02 &&
                (rx[i + 2] & 0x7F) == 0x1A) {
                start = i; missing = 1; break;
            }
        }
    }
    if (start < 0) {
        for (int i = 0; i <= rx_len - ((int)expected_chars - 2); i++) {
            if ((rx[i] & 0x7F) == 0x02 && (rx[i + 1] & 0x7F) == 0x1A) {
                start = i; missing = 2; break;
            }
        }
    }
    if (start < 0) return false;

    int c = 0;
    bool prev_letter = false;
    if (missing >= 1) out[c++] = '0';
    if (missing >= 2) out[c++] = '1';

    int avail = rx_len - start;
    for (int i = 0; i < avail && c < (int)expected_chars; i++) {
        uint8_t cur  = rx[start + i] & 0x7F;
        uint8_t next = (start + i + 1 < rx_len) ? (rx[start + i + 1] & 0x7F) : 0x35;
        uint8_t low  = prev_letter ? ((cur >> 2) & 0x0F) : ((cur >> 3) & 0x0F);
        bool cur_letter = ((next & 0x01) != 0);
        if (cur_letter) {
            if (low < 1 || low > 6) return false;
            out[c++] = (char)('A' + low - 1);
        } else {
            if (low > 9) return false;
            out[c++] = (char)('0' + low);
        }
        prev_letter = cur_letter;
    }
    out[c] = '\0';
    return c == (int)expected_chars;
}

static bool try_parse_ascii(const char *hex, size_t avail, uint8_t qty, uint32_t *out)
{
    size_t nbytes = 3 + (size_t)qty * 2 + 1;
    size_t nchars = nbytes * 2;
    if (avail < nchars || nbytes > 16) return false;

    uint8_t dec[16] = {0};
    for (size_t i = 0; i < nbytes; i++) {
        if (!hex_byte(hex[i * 2], hex[i * 2 + 1], &dec[i])) return false;
    }
    if (dec[0] != WC_STATION_ADDR || dec[1] != WC_FUNC_READ || dec[2] != (uint8_t)(qty * 2)) {
        return false;
    }
    if (dec[3 + dec[2]] != lrc8(dec, 3 + dec[2])) return false;

    if (qty == 1) {
        *out = ((uint32_t)dec[3] << 8) | dec[4];
    } else {
        *out = ((uint32_t)dec[3] << 24) | ((uint32_t)dec[4] << 16) |
               ((uint32_t)dec[5] << 8)  | dec[6];
    }
    return true;
}

static bool parse_resp(const uint8_t *rx, int rx_len, uint8_t qty, uint32_t *out)
{
    if (rx_len < 10) return false;
    char clean[96] = {0};
    int cl = (rx_len < (int)sizeof(clean) - 1) ? rx_len : ((int)sizeof(clean) - 1);
    for (int i = 0; i < cl; i++) {
        uint8_t b = rx[i] & 0x7F;
        clean[i]  = b ? (char)b : '.';
    }
    size_t nchars = (3 + (size_t)qty * 2 + 1) * 2;
    char fx[24] = {0};

    for (int i = 0; i <= cl - (int)nchars; i++) {
        if (clean[i] == '0' && clean[i + 1] == '1' && clean[i + 2] == '0' && clean[i + 3] == '3' &&
            try_parse_ascii(&clean[i], (size_t)(cl - i), qty, out)) return true;
    }
    for (int i = 0; i <= cl - ((int)nchars - 1); i++) {
        if (clean[i] == '1' && clean[i + 1] == '0' && clean[i + 2] == '3') {
            fx[0] = '0';
            memcpy(&fx[1], &clean[i], nchars - 1);
            if (try_parse_ascii(fx, nchars, qty, out)) return true;
        }
    }
    for (int i = 0; i <= cl - ((int)nchars - 2); i++) {
        if (clean[i] == '0' && clean[i + 1] == '3') {
            fx[0] = '0'; fx[1] = '1';
            memcpy(&fx[2], &clean[i], nchars - 2);
            if (try_parse_ascii(fx, nchars, qty, out)) return true;
        }
    }
    if (recover_slipped(rx, rx_len, nchars, fx, sizeof(fx))) {
        return try_parse_ascii(fx, nchars, qty, out);
    }
    return false;
}

static bool read_raw(uint16_t reg, uint8_t words, uint32_t *out)
{
    uint8_t body[6] = {WC_STATION_ADDR, WC_FUNC_READ, (uint8_t)(reg >> 8), (uint8_t)reg, 0, words};
    char tx[24];
    int tx_len = snprintf(tx, sizeof(tx), ":%02X%02X%04X%04X%02X\r\n",
                          body[0], body[1], reg, (unsigned)words, lrc8(body, 6));
    uint8_t rx[64];

    for (int a = 0; a < 3; a++) {
        uart_flush_input(BOARD_RS485_UART_NUM);
        uart_write_bytes(BOARD_RS485_UART_NUM, tx, (size_t)tx_len);
        uart_wait_tx_done(BOARD_RS485_UART_NUM, pdMS_TO_TICKS(20));

        int total = 0;
        int64_t deadline = esp_timer_get_time() + 45000LL;
        while (esp_timer_get_time() < deadline && total < (int)sizeof(rx) - 1) {
            uint8_t b = 0;
            if (uart_read_bytes(BOARD_RS485_UART_NUM, &b, 1, pdMS_TO_TICKS(5)) > 0) {
                rx[total++] = b;
                if (total >= 10 && (b & 0x7F) == '\n') {
                    uint8_t prev = rx[total - 2] & 0x7F;
                    if (prev == '\r' || prev == 0x35) break;
                }
            }
        }
        if (total > 0 && parse_resp(rx, total, words, out)) return true;
    }
    return false;
}

static bool read_u16(uint16_t reg, uint16_t *out)
{
    uint32_t v = 0;
    if (!read_raw(reg, 1, &v)) return false;
    *out = (uint16_t)(v & 0xFFFFU);
    return true;
}

static bool read_s16(uint16_t reg, int16_t *out)
{
    uint32_t v = 0;
    if (!read_raw(reg, 1, &v)) return false;
    *out = (int16_t)(v & 0xFFFFU);
    return true;
}

static bool read_s32(uint16_t reg, int32_t *out)
{
    uint32_t v = 0;
    if (!read_raw(reg, 2, &v)) return false;
    *out = (int32_t)v;
    return true;
}

/* ------------------------------------------------------------- hardware/mux */

static void mux_select(int idx)
{
    gpio_set_level(BOARD_MUX_SEL_A_PIN, 1);
    gpio_set_level(BOARD_MUX_SEL_B_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(5));
    gpio_set_level(BOARD_MUX_SEL_A_PIN, s_mux[idx].sel_a);
    gpio_set_level(BOARD_MUX_SEL_B_PIN, s_mux[idx].sel_b);
    vTaskDelay(pdMS_TO_TICKS(15));
}

static void rs485_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << BOARD_MUX_SEL_A_PIN) | (1ULL << BOARD_MUX_SEL_B_PIN),
        .mode         = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(BOARD_MUX_SEL_A_PIN, 1);
    gpio_set_level(BOARD_MUX_SEL_B_PIN, 1);

    uart_config_t cfg = {
        .baud_rate  = BOARD_RS485_BAUD_RATE,
        .data_bits  = UART_DATA_7_BITS,
        .parity     = UART_PARITY_EVEN,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(BOARD_RS485_UART_NUM, 2048, 0, 0, NULL, 0);
    uart_param_config(BOARD_RS485_UART_NUM, &cfg);
    uart_set_pin(BOARD_RS485_UART_NUM, BOARD_RS485_TX_PIN, BOARD_RS485_RX_PIN,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    gpio_set_pull_mode(BOARD_RS485_RX_PIN, GPIO_PULLUP_ONLY);
    gpio_pullup_en(BOARD_RS485_RX_PIN);
}

/* -------------------------------------------------------------- polling task */

static int poll_once(windcon_telemetry_t *t, int16_t acc_min, int16_t acc_max)
{
    int ok = 0;
    uint16_t u16 = 0;
    int16_t  s16 = 0;

    if (read_s16(REG_THROTTLE_MV, &t->throttle_mv)) {
        ok++;
        float span = (float)(acc_max - acc_min);
        float pct  = (span > 10.0f) ? (((float)(t->throttle_mv - acc_min) / span) * 100.0f) : 0.0f;
        if (pct < 0.0f) pct = 0.0f;
        if (pct > 100.0f) pct = 100.0f;
        t->throttle_pct = pct;
    }
    if (read_s16(REG_BRAKE_MV, &t->brake_mv))            ok++;
    if (read_s16(REG_SPEED_REF_RPM, &t->speed_ref_rpm))  ok++;
    if (read_u16(REG_SPEED_REF_PU, &u16)) { ok++; t->speed_ref_pu = (float)((int16_t)u16) * WC_Q13_SCALE; }
    if (read_s16(REG_SPEED_FEEDBACK, &t->motor_rpm))     ok++;
    if (read_u16(REG_ROAD_SPEED, &u16))   { ok++; t->road_speed_kmh = u16 * 0.01f; }
    if (read_u16(REG_ODOMETER, &u16))     { ok++; t->odometer_km    = u16 * 0.1f;  }
    if (read_s32(REG_POSITION_FDB, &t->position_pulses)) ok++;

    if (read_u16(REG_WORK_MODE, &t->work_mode))          ok++;
    if (read_u16(REG_RUN_MODE, &t->run_mode))            ok++;
    if (read_u16(REG_WORK_STATUS, &t->work_status))      ok++;
    if (read_u16(REG_FAULT_CODE, &t->fault_code))        ok++;
    if (read_u16(REG_IO_INPUT_STATUS, &t->io_input_status)) {
        ok++;
        uint16_t io = t->io_input_status;
        t->is_brake_sw   = (io & 0x0004U) != 0;
        t->is_reverse_sw = (io & 0x0008U) != 0;
        t->is_forward_sw = (io & 0x0010U) != 0;
        t->gear_bits     = (uint8_t)((io >> 5) & 0x03U);
        t->is_park_btn   = (io & 0x0300U) != 0;
        t->is_locked     = (io & 0x0800U) != 0;
        t->is_neutral    = !t->is_park_btn && (t->is_forward_sw == t->is_reverse_sw);
        t->drive_state   = t->is_park_btn ? WC_DRIVE_PARK
                         : (t->is_neutral ? WC_DRIVE_NEUTRAL
                         : (t->is_reverse_sw ? WC_DRIVE_REVERSE : WC_DRIVE_FORWARD));
    }

    if (read_u16(REG_BUS_VOLTAGE, &u16))  { ok++; t->bus_voltage_v   = u16 * 0.1f; }
    if (read_u16(REG_BATTERY_SOC, &t->battery_soc_pct)) ok++;
    if (read_s16(REG_BUS_CURRENT, &s16))  { ok++; t->bus_current_a   = s16 * 0.1f; }
    t->dc_power_w = t->bus_voltage_v * t->bus_current_a;
    if (read_s16(REG_CURRENT_FDB, &s16))  { ok++; t->motor_current_a = s16 * 0.1f; }
    if (read_s16(REG_PHASE_IU, &s16))     { ok++; t->phase_u_a       = s16 * 0.1f; }
    if (read_s16(REG_PHASE_IV, &s16))     { ok++; t->phase_v_a       = s16 * 0.1f; }
    if (read_s16(REG_PHASE_IW, &s16))     { ok++; t->phase_w_a       = s16 * 0.1f; }
    if (read_s16(REG_DRIVER_TEMP, &t->controller_temp_c)) ok++;
    if (read_s16(REG_MOTOR_TEMP, &t->motor_temp_c))       ok++;
    return ok;
}

static void windcon_task(void *arg)
{
    (void)arg;
    rs485_init();

    int  mux_idx = 2; /* Default to line 2 (CH3: SEL_A=0, SEL_B=1) */
    bool locked  = false;
    bool cal_ok  = false;
    int16_t acc_min = 1200, acc_max = 3450;
    windcon_telemetry_t local = {0};

    mux_select(mux_idx);

    for (;;) {
        int64_t t0 = esp_timer_get_time();

        if (!cal_ok) {
            int16_t mn = 0, mx = 0;
            if (read_s16(REG_ACC_MIN_MV, &mn) && read_s16(REG_ACC_MAX_MV, &mx) && mx > mn && mn >= 0) {
                acc_min = mn; acc_max = mx; cal_ok = true;
            }
        }

        if (poll_once(&local, acc_min, acc_max) > 0) {
            local.valid  = true;
            local.mux_ch = s_mux[mux_idx].ch_num;
            local.sample_count++;
            if (!locked) {
                locked = true;
                ESP_LOGI(TAG, "Locked onto WINDCON on %s", s_mux[mux_idx].label);
            }
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_latest = local;
            xSemaphoreGive(s_lock);
        } else {
            if (!locked) {
                mux_idx = (mux_idx + 1) % 3;
                mux_select(mux_idx);
            }
        }

        int64_t rem_ms = 500LL - ((esp_timer_get_time() - t0) / 1000LL);
        vTaskDelay(pdMS_TO_TICKS((uint32_t)(rem_ms < 50LL ? 50LL : rem_ms)));
    }
}

void windcon_ctrl_start(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    xTaskCreate(windcon_task, "windcon_ctrl", 4096, NULL, 4, NULL);
}

bool windcon_ctrl_get_latest(windcon_telemetry_t *out)
{
    if (!out || !s_lock) return false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_latest;
    xSemaphoreGive(s_lock);
    return out->valid;
}

const char *windcon_drive_state_str(windcon_drive_state_t state)
{
    switch (state) {
        case WC_DRIVE_PARK:    return "PARK";
        case WC_DRIVE_NEUTRAL: return "NEUTRAL";
        case WC_DRIVE_FORWARD: return "FWD";
        case WC_DRIVE_REVERSE: return "REV";
        default:               return "UNKNOWN";
    }
}
