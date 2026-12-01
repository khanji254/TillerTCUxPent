/**
 * @file windcon_motor.c
 * @brief WINDCON Motor Controller Modbus ASCII Driver Implementation
 */

#include "windcon_motor.h"
#include "bms_rs485_mux.h"
#include "board_config.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stddef.h>
#include <string.h>

#define TAG "WINDCON"

#define WINDCON_BUS_LOCK_TIMEOUT_MS   2000U
#define WINDCON_INTER_FRAME_DELAY_MS  5U
#define WINDCON_SILENT_ABORT_STREAK   2U

/* =========================================================================
 * REGISTER TABLE
 * ========================================================================= */

typedef struct {
    uint16_t            addr;
    const char         *name;
    const char         *unit;
    float               scale;
    windcon_valid_bit_t valid_bit;
    size_t              field_offset;
} windcon_reg_def_t;

static const windcon_reg_def_t WINDCON_REGISTERS[] = {
    { WINDCON_REG_DRIVER_TEMP,      "Driver temp",      "C",    1.0f,  WINDCON_VALID_DRIVER_TEMP,      offsetof(windcon_telemetry_t, driver_temp_c) },
    { WINDCON_REG_MOTOR_TEMP,       "Motor temp",       "C",    1.0f,  WINDCON_VALID_MOTOR_TEMP,       offsetof(windcon_telemetry_t, motor_temp_c) },
    { WINDCON_REG_SPEED_FEEDBACK,   "Speed feedback",   "rpm",  1.0f,  WINDCON_VALID_SPEED_FEEDBACK,   offsetof(windcon_telemetry_t, speed_rpm) },
    { WINDCON_REG_CURRENT_FEEDBACK, "Current feedback", "A",    1.0f,  WINDCON_VALID_CURRENT_FEEDBACK, offsetof(windcon_telemetry_t, current_feedback_a) },
    { WINDCON_REG_BUS_VOLTAGE,      "Bus voltage",      "V",    1.0f,  WINDCON_VALID_BUS_VOLTAGE,      offsetof(windcon_telemetry_t, bus_voltage_v) },
    { WINDCON_REG_BATTERY_SOC,      "Battery SOC",      "%",    1.0f,  WINDCON_VALID_BATTERY_SOC,      offsetof(windcon_telemetry_t, battery_soc_pct) },
    { WINDCON_REG_BUS_CURRENT,      "Bus current",      "A",    1.0f,  WINDCON_VALID_BUS_CURRENT,      offsetof(windcon_telemetry_t, bus_current_a) },
    { WINDCON_REG_ROAD_SPEED,       "Road speed",       "km/h", 0.01f, WINDCON_VALID_ROAD_SPEED,       offsetof(windcon_telemetry_t, road_speed_kmh) },
};

/* =========================================================================
 * MODULE STATE
 * ========================================================================= */

static SemaphoreHandle_t  s_cache_mutex = NULL;
static windcon_telemetry_t s_cached_telemetry = {0};
static bool               s_has_ever_updated = false;

/* =========================================================================
 * PURE MODBUS ASCII HELPERS
 * ========================================================================= */

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return 10 + (c - 'A');
    }
    if (c >= 'a' && c <= 'f') {
        return 10 + (c - 'a');
    }
    return -1;
}

uint8_t windcon_modbus_lrc(const uint8_t *data, size_t len)
{
    if (!data || len == 0) {
        return 0;
    }
    uint32_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return (uint8_t)((0x100U - (sum & 0xFFU)) & 0xFFU);
}

int windcon_modbus_build_read_frame(uint8_t station,
                                    uint16_t reg_addr,
                                    uint16_t qty,
                                    char *out_buf,
                                    size_t out_buf_size)
{
    static const char HEX_DIGITS[] = "0123456789ABCDEF";

    if (!out_buf || out_buf_size < (WINDCON_ASCII_REQ_FRAME_LEN + 1U)) {
        return -1;
    }

    uint8_t body[7];
    body[0] = station;
    body[1] = WINDCON_FUNC_READ_HOLDING;
    body[2] = (uint8_t)((reg_addr >> 8) & 0xFFU);
    body[3] = (uint8_t)(reg_addr & 0xFFU);
    body[4] = (uint8_t)((qty >> 8) & 0xFFU);
    body[5] = (uint8_t)(qty & 0xFFU);
    body[6] = windcon_modbus_lrc(body, 6U);

    size_t pos = 0;
    out_buf[pos++] = ':';
    for (size_t i = 0; i < sizeof(body); i++) {
        out_buf[pos++] = HEX_DIGITS[(body[i] >> 4) & 0x0FU];
        out_buf[pos++] = HEX_DIGITS[body[i] & 0x0FU];
    }
    out_buf[pos++] = '\r';
    out_buf[pos++] = '\n';
    out_buf[pos] = '\0';

    return (int)pos;
}

esp_err_t windcon_modbus_parse_read_response(const char *frame,
                                             size_t frame_len,
                                             uint8_t expected_station,
                                             uint16_t expected_qty,
                                             int16_t *out_values,
                                             uint8_t *out_exception_code)
{
    if (out_exception_code) {
        *out_exception_code = 0;
    }
    if (!frame || !out_values || expected_qty == 0 || expected_qty > WINDCON_MAX_READ_QTY) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Minimum Modbus ASCII response is an exception: ":SS83EELL\r\n" (11 chars) */
    if (frame_len < 11U || frame_len > WINDCON_ASCII_MAX_FRAME_LEN) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (frame[0] != ':' || frame[frame_len - 2U] != '\r' || frame[frame_len - 1U] != '\n') {
        return ESP_ERR_INVALID_ARG;
    }

    size_t hex_len = frame_len - 3U;
    if ((hex_len & 1U) != 0U) {
        return ESP_ERR_INVALID_SIZE;
    }

    size_t raw_len = hex_len / 2U;
    if (raw_len < 4U || raw_len > WINDCON_MAX_RAW_FRAME_BYTES) {
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t raw[WINDCON_MAX_RAW_FRAME_BYTES];
    for (size_t i = 0; i < raw_len; i++) {
        int hi = hex_nibble(frame[1U + (2U * i)]);
        int lo = hex_nibble(frame[2U + (2U * i)]);
        if (hi < 0 || lo < 0) {
            return ESP_ERR_INVALID_ARG;
        }
        raw[i] = (uint8_t)((hi << 4) | lo);
    }

    uint8_t calc_lrc = windcon_modbus_lrc(raw, raw_len - 1U);
    uint8_t recv_lrc = raw[raw_len - 1U];
    if (calc_lrc != recv_lrc) {
        ESP_LOGW(TAG, "LRC mismatch (got 0x%02X, expected 0x%02X)", recv_lrc, calc_lrc);
        return ESP_ERR_INVALID_CRC;
    }

    if (raw[0] != expected_station) {
        ESP_LOGW(TAG, "Station mismatch (got 0x%02X, expected 0x%02X)", raw[0], expected_station);
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint8_t func = raw[1];
    if (func == (uint8_t)(WINDCON_FUNC_READ_HOLDING | WINDCON_MODBUS_EXCEPTION_BIT)) {
        if (raw_len != 4U) {
            return ESP_ERR_INVALID_SIZE;
        }
        if (out_exception_code) {
            *out_exception_code = raw[2];
        }
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (func != WINDCON_FUNC_READ_HOLDING) {
        ESP_LOGW(TAG, "Unexpected Modbus function 0x%02X", func);
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (raw_len < 6U) {
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t byte_count = raw[2];
    if (byte_count != (uint8_t)(expected_qty * 2U) ||
        raw_len != (size_t)(3U + byte_count + 1U)) {
        ESP_LOGW(TAG, "Length mismatch (byte_count=%u, raw_len=%u, qty=%u)",
                 byte_count, (unsigned)raw_len, expected_qty);
        return ESP_ERR_INVALID_SIZE;
    }

    for (uint16_t i = 0; i < expected_qty; i++) {
        uint16_t uval = ((uint16_t)raw[3U + (2U * i)] << 8) |
                        (uint16_t)raw[4U + (2U * i)];
        out_values[i] = (int16_t)uval;
    }

    return ESP_OK;
}

/* =========================================================================
 * INTERNAL UART / RS-485 TRANSACTION HELPERS
 * ========================================================================= */

static esp_err_t uart_set_motor_framing(void)
{
    uart_wait_tx_done(BOARD_RS485_UART_NUM, pdMS_TO_TICKS(100));

    esp_err_t err = uart_set_word_length(BOARD_RS485_UART_NUM, UART_DATA_7_BITS);
    if (err != ESP_OK) {
        return err;
    }
    err = uart_set_parity(BOARD_RS485_UART_NUM, WINDCON_UART_PARITY);
    if (err != ESP_OK) {
        return err;
    }
    err = uart_set_stop_bits(BOARD_RS485_UART_NUM, UART_STOP_BITS_1);
    if (err != ESP_OK) {
        return err;
    }

    uart_flush_input(BOARD_RS485_UART_NUM);
    vTaskDelay(pdMS_TO_TICKS(5));
    return ESP_OK;
}

static void uart_restore_bms_framing(void)
{
    uart_wait_tx_done(BOARD_RS485_UART_NUM, pdMS_TO_TICKS(100));
    uart_set_word_length(BOARD_RS485_UART_NUM, UART_DATA_8_BITS);
    uart_set_parity(BOARD_RS485_UART_NUM, UART_PARITY_DISABLE);
    uart_set_stop_bits(BOARD_RS485_UART_NUM, UART_STOP_BITS_1);
    uart_flush_input(BOARD_RS485_UART_NUM);
}

static esp_err_t read_ascii_frame(char *buf,
                                  size_t buf_size,
                                  uint32_t timeout_ms,
                                  size_t *out_len,
                                  bool *out_any_byte_rx)
{
    if (out_len) {
        *out_len = 0;
    }
    if (out_any_byte_rx) {
        *out_any_byte_rx = false;
    }
    if (!buf || buf_size < 12U) {
        return ESP_ERR_INVALID_ARG;
    }

    int64_t deadline_us = esp_timer_get_time() + ((int64_t)timeout_ms * 1000LL);
    size_t idx = 0;
    bool started = false;

    while (true) {
        int64_t rem_us = deadline_us - esp_timer_get_time();
        if (rem_us <= 0) {
            return ESP_ERR_TIMEOUT;
        }

        uint32_t rem_ms = (uint32_t)((rem_us + 999LL) / 1000LL);
        uint32_t wait_ms = (rem_ms > 20U) ? 20U : rem_ms;
        TickType_t wait_ticks = pdMS_TO_TICKS(wait_ms);
        if (wait_ticks == 0) {
            wait_ticks = 1;
        }

        uint8_t ch = 0;
        int rx = uart_read_bytes(BOARD_RS485_UART_NUM, &ch, 1U, wait_ticks);
        if (rx <= 0) {
            continue;
        }

        if (out_any_byte_rx) {
            *out_any_byte_rx = true;
        }
        ch &= 0x7FU;

        if (ch == ':') {
            buf[0] = ':';
            idx = 1U;
            started = true;
            continue;
        }

        if (!started) {
            continue;
        }

        if (idx >= (buf_size - 1U)) {
            /* Frame exceeded max buffer; drop and wait for next ':' */
            started = false;
            idx = 0U;
            continue;
        }

        buf[idx++] = (char)ch;
        if (ch == '\n') {
            buf[idx] = '\0';
            if (out_len) {
                *out_len = idx;
            }
            return ESP_OK;
        }
    }
}

static esp_err_t read_register_unlocked(uint16_t reg_addr,
                                        int16_t *out_raw,
                                        uint8_t *out_exception_code,
                                        bool *out_any_byte_rx)
{
    char tx_frame[WINDCON_ASCII_REQ_FRAME_LEN + 1U];
    int tx_len = windcon_modbus_build_read_frame(
        WINDCON_STATION_ADDR, reg_addr, 1U, tx_frame, sizeof(tx_frame));
    if (tx_len != (int)WINDCON_ASCII_REQ_FRAME_LEN) {
        return ESP_ERR_INVALID_ARG;
    }

    uart_flush_input(BOARD_RS485_UART_NUM);
    int written = uart_write_bytes(BOARD_RS485_UART_NUM, tx_frame, (size_t)tx_len);
    if (written != tx_len) {
        return ESP_FAIL;
    }
    uart_wait_tx_done(BOARD_RS485_UART_NUM, pdMS_TO_TICKS(100));

    char rx_frame[WINDCON_ASCII_MAX_FRAME_LEN + 8U];
    size_t rx_len = 0;
    esp_err_t err = read_ascii_frame(
        rx_frame, sizeof(rx_frame), WINDCON_READ_TIMEOUT_MS, &rx_len, out_any_byte_rx);
    if (err != ESP_OK) {
        return err;
    }

    return windcon_modbus_parse_read_response(
        rx_frame, rx_len, WINDCON_STATION_ADDR, 1U, out_raw, out_exception_code);
}

/* =========================================================================
 * PUBLIC API
 * ========================================================================= */

esp_err_t windcon_motor_init(void)
{
    if (s_cache_mutex == NULL) {
        s_cache_mutex = xSemaphoreCreateMutex();
        if (s_cache_mutex == NULL) {
            ESP_LOGE(TAG, "Failed to create telemetry cache mutex");
            return ESP_ERR_NO_MEM;
        }
    }

    xSemaphoreTake(s_cache_mutex, portMAX_DELAY);
    memset(&s_cached_telemetry, 0, sizeof(s_cached_telemetry));
    s_has_ever_updated = false;
    xSemaphoreGive(s_cache_mutex);

    ESP_LOGI(TAG, "WINDCON motor driver initialised (station=0x%02X, mux_ch=%d, 7%s1 @ %d baud)",
             WINDCON_STATION_ADDR,
             MOTOR_CTRL_CHANNEL,
             (WINDCON_UART_PARITY == UART_PARITY_EVEN) ? "E" :
             (WINDCON_UART_PARITY == UART_PARITY_ODD)  ? "O" : "N",
             BOARD_RS485_BAUD_RATE);
    return ESP_OK;
}

esp_err_t windcon_motor_read_register(uint16_t reg_addr,
                                      int16_t *out_raw,
                                      uint8_t *out_exception_code)
{
    if (!out_raw) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!uart_is_driver_installed(BOARD_RS485_UART_NUM)) {
        ESP_LOGE(TAG, "RS-485 UART%d driver not installed", BOARD_RS485_UART_NUM);
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t lock_err = bms_rs485_bus_lock(pdMS_TO_TICKS(WINDCON_BUS_LOCK_TIMEOUT_MS));
    if (lock_err != ESP_OK) {
        ESP_LOGW(TAG, "RS-485 bus busy (lock failed: %s)", esp_err_to_name(lock_err));
        return lock_err;
    }

    esp_err_t ret = ESP_FAIL;
    bool mux_selected = false;
    bool uart_reconfigured = false;

    do {
        if (bms_rs485_switch_to_motor() != ESP_OK) {
            ret = ESP_FAIL;
            break;
        }
        mux_selected = true;

        if (uart_set_motor_framing() != ESP_OK) {
            ret = ESP_FAIL;
            break;
        }
        uart_reconfigured = true;

        bool any_rx = false;
        ret = read_register_unlocked(reg_addr, out_raw, out_exception_code, &any_rx);
    } while (0);

    if (uart_reconfigured) {
        uart_restore_bms_framing();
    }
    if (mux_selected) {
        bms_rs485_disable_all();
    }
    bms_rs485_bus_unlock();

    return ret;
}

esp_err_t windcon_motor_poll(windcon_telemetry_t *out_telemetry)
{
    if (s_cache_mutex == NULL) {
        esp_err_t init_err = windcon_motor_init();
        if (init_err != ESP_OK) {
            return init_err;
        }
    }
    if (!uart_is_driver_installed(BOARD_RS485_UART_NUM)) {
        ESP_LOGE(TAG, "RS-485 UART%d driver not installed", BOARD_RS485_UART_NUM);
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t lock_err = bms_rs485_bus_lock(pdMS_TO_TICKS(WINDCON_BUS_LOCK_TIMEOUT_MS));
    if (lock_err != ESP_OK) {
        ESP_LOGW(TAG, "RS-485 bus lock timeout during WINDCON poll");
        return lock_err;
    }

    windcon_telemetry_t snap;
    xSemaphoreTake(s_cache_mutex, portMAX_DELAY);
    snap = s_cached_telemetry;
    xSemaphoreGive(s_cache_mutex);

    snap.poll_count++;
    snap.online = false;
    snap.valid_mask = 0;

    esp_err_t ret = ESP_ERR_TIMEOUT;
    bool mux_selected = false;
    bool uart_reconfigured = false;
    size_t ok_regs = 0;
    size_t silent_streak = 0;

    do {
        if (bms_rs485_switch_to_motor() != ESP_OK) {
            ret = ESP_FAIL;
            break;
        }
        mux_selected = true;

        if (uart_set_motor_framing() != ESP_OK) {
            ret = ESP_FAIL;
            break;
        }
        uart_reconfigured = true;

        const size_t num_regs = sizeof(WINDCON_REGISTERS) / sizeof(WINDCON_REGISTERS[0]);
        for (size_t i = 0; i < num_regs; i++) {
            const windcon_reg_def_t *reg = &WINDCON_REGISTERS[i];
            int16_t raw_val = 0;
            uint8_t exc_code = 0;
            bool any_rx = false;

            esp_err_t r_err = read_register_unlocked(reg->addr, &raw_val, &exc_code, &any_rx);
            if (r_err == ESP_OK) {
                float scaled = (float)raw_val * reg->scale;
                float *dst = (float *)((uint8_t *)&snap + reg->field_offset);
                *dst = scaled;
                snap.valid_mask |= reg->valid_bit;
                ok_regs++;
                silent_streak = 0;
            } else if (r_err == ESP_ERR_TIMEOUT) {
                snap.timeout_count++;
                if (!any_rx) {
                    silent_streak++;
                    if (ok_regs == 0 && silent_streak >= WINDCON_SILENT_ABORT_STREAK) {
                        ESP_LOGD(TAG, "Controller unresponsive (%u silent timeouts) — aborting sweep",
                                 (unsigned)silent_streak);
                        break;
                    }
                } else {
                    silent_streak = 0;
                }
            } else if (r_err == ESP_ERR_INVALID_CRC) {
                snap.lrc_error_count++;
                silent_streak = 0;
            } else if (r_err == ESP_ERR_NOT_SUPPORTED) {
                snap.exception_count++;
                silent_streak = 0;
                ESP_LOGW(TAG, "Modbus exception 0x%02X reading %s (0x%04X)",
                         exc_code, reg->name, reg->addr);
            } else {
                silent_streak = 0;
                ESP_LOGD(TAG, "Read %s (0x%04X) failed: %s",
                         reg->name, reg->addr, esp_err_to_name(r_err));
            }

            if ((i + 1U) < num_regs) {
                vTaskDelay(pdMS_TO_TICKS(WINDCON_INTER_FRAME_DELAY_MS));
            }
        }
    } while (0);

    /* Always restore 8N1 and deselect MUX before releasing the bus mutex */
    if (uart_reconfigured) {
        uart_restore_bms_framing();
    }
    if (mux_selected) {
        bms_rs485_disable_all();
    }
    bms_rs485_bus_unlock();

    if (ok_regs > 0) {
        snap.online = true;
        snap.ok_count++;
        snap.last_update_ms = esp_timer_get_time() / 1000LL;
        ret = ESP_OK;
    }

    xSemaphoreTake(s_cache_mutex, portMAX_DELAY);
    s_cached_telemetry = snap;
    if (ok_regs > 0) {
        s_has_ever_updated = true;
    }
    xSemaphoreGive(s_cache_mutex);

    if (out_telemetry) {
        *out_telemetry = snap;
    }

    return ret;
}

bool windcon_motor_get_telemetry(windcon_telemetry_t *out_telemetry,
                                 bool *out_is_fresh)
{
    if (out_is_fresh) {
        *out_is_fresh = false;
    }
    if (!out_telemetry) {
        return false;
    }
    if (s_cache_mutex == NULL) {
        memset(out_telemetry, 0, sizeof(*out_telemetry));
        return false;
    }

    xSemaphoreTake(s_cache_mutex, portMAX_DELAY);
    *out_telemetry = s_cached_telemetry;
    bool has_data = s_has_ever_updated;
    xSemaphoreGive(s_cache_mutex);

    if (out_is_fresh && has_data && out_telemetry->online) {
        int64_t age_ms = (esp_timer_get_time() / 1000LL) - out_telemetry->last_update_ms;
        *out_is_fresh = (age_ms >= 0 && age_ms <= WINDCON_STALE_TIMEOUT_MS);
    }

    return has_data;
}

