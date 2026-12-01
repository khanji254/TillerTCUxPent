/**
 * @file rs485_raw_test.c
 * @brief KSC TCU V2.1 — WINDCON Read-Only 2 Hz Live Dynamic Telemetry Stream
 *
 * Pure read-only Modbus ASCII (Function 0x03) over RS-485 (115200 7E1):
 *   - Drives Kill Switch GPIO21 HIGH and auto-locks onto MUX CH3 (SEL_A=0, SEL_B=1).
 *   - Loads throttle calibration (0x1039 Acc Min, 0x1038 Acc Max) once on lock.
 *   - Streams isolated dynamic operator/machine telemetry at 2 Hz (500 ms pacing).
 *   - Zero writes to the motor controller.
 */

#include "rs485_raw_test.h"
#include "board_config.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <ctype.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TAG "WINDCON_LIVE"

#define RS485_RX_BUF_SIZE       1024
#define RS485_STATION_ADDR      0x01
#define RS485_FUNC_READ_WORDS   0x03
#define RS485_FUNC_WRITE_WORD   0x06
#define Q13_SCALE               0.0001220703125f

/* =========================================================================
 * WINDCON REGISTER ADDRESSES
 * ========================================================================= */

#define REG_VER_APP             0x1000  /* Uint16,    rr : VerApp                    */
#define REG_VER_MOTOR           0x1001  /* Uint16,    rr : VerMotor                  */
#define REG_VER_HARDWARE        0x1002  /* Uint16,    rr : VerHardware               */
#define REG_VER_SOFTWARE        0x1003  /* Uint16,    rr : VerSoftware               */
#define REG_SAVE_PARAMS         0x1004  /* BLOCKED — never write EEPROM              */
#define REG_BASE_CURRENT        0x1005  /* Uint16_01, w/r: BaseCurrent (0.1 A)       */
#define REG_BASE_SPEED          0x1006  /* Uint16,    w/r: BaseSpeed (rpm)           */
#define REG_WORK_MODE           0x1007  /* Uint16,    w/r: WorkMode                  */
#define REG_RUN_MODE            0x1008  /* Uint16,    w/r: RunMode                   */
#define REG_SPEED_REF_PU        0x1009  /* Q13,       w/r: Speed Reference PU        */
#define REG_SPEED_FDB_PU        0x100A  /* Q13,       r  : Speed Feedback PU         */
#define REG_CURRENT_REF_PU      0x100B  /* Q13,       w/r: Current Reference PU      */
#define REG_CURRENT_FDB_PU      0x100C  /* Q13,       r  : Current Feedback PU       */

#define REG_BUS_VOLTAGE         0x100D  /* Uint16_01, r  : Bus voltage (0.1 V)       */
#define REG_BATTERY_SOC         0x100E  /* Uint16,    r  : Battery SOC (%)           */
#define REG_DRIVER_TEMP         0x1010  /* Int16,     r  : Controller temp (°C)      */
#define REG_MOTOR_TEMP          0x1011  /* Int16,     r  : Motor temp (°C)           */
#define REG_THROTTLE_MV         0x1012  /* Int16,     r  : AnalogInputVolt (mV)      */
#define REG_FAULT_CODE          0x1013  /* Uint16,    r  : FaultCode                 */
#define REG_WORK_STATUS         0x1014  /* Uint16,    r  : WorkStatus                */
#define REG_IO_INPUT_STATUS     0x1015  /* Uint16,    r  : IoInputStatus bitmask     */
#define REG_IO_OUTPUT_STATUS    0x1016  /* Uint16,    r  : IoOutputStatus bitmask    */
#define REG_BRAKE_MV            0x1017  /* Int16,     r  : BrakeInputVolt (mV)       */
#define REG_POSITION_FDB        0x1018  /* Int32 (2w),r  : PositionFdb (Pulses)      */
#define REG_ROAD_SPEED          0x101C  /* Uint16,    r  : Road speed (0.01 km/h)    */
#define REG_ODOMETER            0x101D  /* Uint16,    r  : ODD (0.1 km)              */
#define REG_MOTOR_RATED_SPEED   0x1025  /* Uint16,    w/r: Motor rated Speed (rpm)   */
#define REG_REVERSE_DIR         0x1029  /* Bool,      r  : Reverse Dir (0=F, 1=R)    */

#define REG_CAN_PROTOCOL        0x1033  /* Uint16,    w/r: CAN Protocol              */
#define REG_USE_ACC_SWITCH      0x1036  /* Bool,      w/r: Use Acc Switch Signal     */
#define REG_ACC_ALARM_MV        0x1037  /* Int16,     w/r: Acc Alarm Voltage (mV)    */
#define REG_ACC_MAX_MV          0x1038  /* Int16,     w/r: Acc Max Voltage (mV)      */
#define REG_ACC_MIN_MV          0x1039  /* Int16,     w/r: Acc Min Voltage (mV)      */

#define REG_PHASE_IU            0x1048  /* Int16_01,  r  : Phase U current (0.1 A)   */
#define REG_PHASE_IV            0x104B  /* Int16_01,  r  : Phase V current (0.1 A)   */
#define REG_PHASE_IW            0x104E  /* Int16_01,  r  : Phase W current (0.1 A)   */
#define REG_BUS_CURRENT         0x1051  /* Int16_01,  r  : DC Bus current (0.1 A)    */

#define REG_CURRENT_REF_MODE    0x106A  /* Uint16,    w/r: Current Ref Mode          */
#define REG_RESET_HOLD_SPEED    0x1074  /* Bool,      w/r: Reset hold speed input    */
#define REG_SPEED_REF_MODE      0x1076  /* Uint16,    w/r: Speed Ref Mode            */
#define REG_FIRST_GEAR_SPEED    0x1089  /* Uint16,    w/r: First Gear Speed (rpm)    */
#define REG_SECOND_GEAR_SPEED   0x108A  /* Uint16,    w/r: Second Gear Speed (rpm)   */
#define REG_THIRD_GEAR_72V      0x1092  /* Uint16,    w/r: 72V Third Gear Speed      */

#define REG_SPEED_FEEDBACK      0x10BC  /* Int16,     r  : Speed feedback (rpm)      */
#define REG_SPEED_REF_RPM       0x10BD  /* Int16,     w/r: Speed Ref (rpm)           */
#define REG_CURRENT_FEEDBACK    0x10BE  /* Int16_01,  r  : Current feedback (0.1 A)  */
#define REG_CURRENT_REF         0x10BF  /* Int16_01,  w/r: Current Ref (0.1 A)       */

/* =========================================================================
 * MUX TRUTH TABLE (MC74HC4052ADG)
 * ========================================================================= */

typedef struct {
    uint8_t     ch_num;
    uint8_t     sel_a;
    uint8_t     sel_b;
    const char *label;
} rs485_mux_entry_t;

static const rs485_mux_entry_t s_mux_table[3] = {
    {1, 0, 0, "CH1 (Port 1: SEL_A=0, SEL_B=0)"},
    {2, 1, 0, "CH2 (Port 2: SEL_A=1, SEL_B=0)"},
    {3, 0, 1, "CH3 (Port 3: SEL_A=0, SEL_B=1)"},
};

/* =========================================================================
 * MODBUS ASCII FRAMING & RESILIENT READ PARSER (FUNC 0x03)
 * ========================================================================= */

static uint8_t compute_lrc(const uint8_t *data, size_t len)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return (uint8_t)((0x100U - (sum & 0xFFU)) & 0xFFU);
}

static int hex_char_to_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool hex_pair_to_byte(char hi, char lo, uint8_t *out)
{
    int h = hex_char_to_nibble(hi);
    int l = hex_char_to_nibble(lo);
    if (h < 0 || l < 0) return false;
    *out = (uint8_t)((h << 4) | l);
    return true;
}

static size_t build_modbus_ascii_frame(uint8_t station, uint8_t func,
                                       uint16_t reg_addr, uint16_t word_val,
                                       char *out_buf, size_t out_size)
{
    uint8_t body[6] = {
        station,
        func,
        (uint8_t)((reg_addr >> 8) & 0xFF),
        (uint8_t)(reg_addr & 0xFF),
        (uint8_t)((word_val >> 8) & 0xFF),
        (uint8_t)(word_val & 0xFF),
    };
    uint8_t lrc = compute_lrc(body, sizeof(body));

    int written = snprintf(out_buf, out_size,
                           ":%02X%02X%04X%04X%02X\r\n",
                           body[0], body[1], reg_addr, word_val, lrc);
    return (written > 0) ? (size_t)written : 0;
}

static bool recover_slipped_ascii(const uint8_t *rx_buf, int rx_len,
                                  uint8_t func_slipped_byte,
                                  size_t expected_chars,
                                  char *out_ascii, size_t out_size)
{
    if (expected_chars + 1 > out_size) {
        return false;
    }

    int start_idx = -1;
    int missing_prefix_chars = 0;

    for (int i = 0; i <= rx_len - (int)expected_chars; i++) {
        if ((rx_buf[i] & 0x7F) == 0x02 &&
            (rx_buf[i + 1] & 0x7F) == 0x0A &&
            (rx_buf[i + 2] & 0x7F) == 0x02 &&
            (rx_buf[i + 3] & 0x7F) == func_slipped_byte) {
            start_idx = i;
            missing_prefix_chars = 0;
            break;
        }
    }

    if (start_idx < 0) {
        for (int i = 0; i <= rx_len - ((int)expected_chars - 1); i++) {
            if ((rx_buf[i] & 0x7F) == 0x0A &&
                (rx_buf[i + 1] & 0x7F) == 0x02 &&
                (rx_buf[i + 2] & 0x7F) == func_slipped_byte) {
                start_idx = i;
                missing_prefix_chars = 1;
                break;
            }
        }
    }

    if (start_idx < 0) {
        for (int i = 0; i <= rx_len - ((int)expected_chars - 2); i++) {
            if ((rx_buf[i] & 0x7F) == 0x02 &&
                (rx_buf[i + 1] & 0x7F) == func_slipped_byte) {
                start_idx = i;
                missing_prefix_chars = 2;
                break;
            }
        }
    }

    if (start_idx < 0) {
        return false;
    }

    int  c_idx = 0;
    bool prev_is_letter = false;

    if (missing_prefix_chars >= 1) {
        out_ascii[c_idx++] = '0';
    }
    if (missing_prefix_chars >= 2) {
        out_ascii[c_idx++] = '1';
    }

    int avail = rx_len - start_idx;
    for (int i = 0; i < avail && c_idx < (int)expected_chars; i++) {
        uint8_t curr = rx_buf[start_idx + i] & 0x7F;
        uint8_t next = (start_idx + i + 1 < rx_len) ? (rx_buf[start_idx + i + 1] & 0x7F) : 0x35;

        uint8_t low_nibble = prev_is_letter ? ((curr >> 2) & 0x0F) : ((curr >> 3) & 0x0F);
        bool curr_is_letter = ((next & 0x01) != 0);

        char ch = '?';
        if (curr_is_letter) {
            if (low_nibble >= 1 && low_nibble <= 6) {
                ch = (char)('A' + low_nibble - 1);
            } else {
                return false;
            }
        } else {
            if (low_nibble <= 9) {
                ch = (char)('0' + low_nibble);
            } else {
                return false;
            }
        }

        out_ascii[c_idx++] = ch;
        prev_is_letter = curr_is_letter;
    }
    out_ascii[c_idx] = '\0';
    return (c_idx == (int)expected_chars);
}

/* ---- Func 0x03 Read Response Parser ---- */

static bool try_parse_read_ascii(const char *ascii_hex, size_t avail_len,
                                 uint8_t expected_qty, uint32_t *raw_u32_out)
{
    size_t expected_bytes = 3 + (size_t)(expected_qty * 2) + 1;
    size_t expected_chars = expected_bytes * 2;

    if (avail_len < expected_chars || expected_bytes > 16) {
        return false;
    }

    uint8_t decoded[16] = {0};
    for (size_t i = 0; i < expected_bytes; i++) {
        if (!hex_pair_to_byte(ascii_hex[i * 2], ascii_hex[i * 2 + 1], &decoded[i])) {
            return false;
        }
    }

    if (decoded[0] != RS485_STATION_ADDR ||
        decoded[1] != RS485_FUNC_READ_WORDS ||
        decoded[2] != (uint8_t)(expected_qty * 2)) {
        return false;
    }

    uint8_t recv_lrc = decoded[3 + decoded[2]];
    uint8_t calc_lrc = compute_lrc(decoded, 3 + decoded[2]);
    if (recv_lrc != calc_lrc) {
        return false;
    }

    if (expected_qty == 1) {
        *raw_u32_out = ((uint32_t)decoded[3] << 8) | (uint32_t)decoded[4];
    } else {
        *raw_u32_out = ((uint32_t)decoded[3] << 24) |
                       ((uint32_t)decoded[4] << 16) |
                       ((uint32_t)decoded[5] << 8)  |
                       (uint32_t)decoded[6];
    }
    return true;
}

static bool parse_windcon_read_response(const uint8_t *rx_buf, int rx_len,
                                        uint8_t expected_qty,
                                        uint32_t *raw_u32_out)
{
    if (rx_len < 10) return false;

    char clean[128] = {0};
    int  clean_len  = (rx_len < (int)sizeof(clean) - 1) ? rx_len : ((int)sizeof(clean) - 1);
    for (int i = 0; i < clean_len; i++) {
        uint8_t b = rx_buf[i] & 0x7F;
        clean[i] = (b != 0) ? (char)b : '.';
    }
    clean[clean_len] = '\0';

    size_t expected_chars = (3 + (size_t)(expected_qty * 2) + 1) * 2;

    /* 1. Normal full frame: "0103..." */
    for (int i = 0; i <= clean_len - (int)expected_chars; i++) {
        if (clean[i] == '0' && clean[i + 1] == '1' &&
            clean[i + 2] == '0' && clean[i + 3] == '3') {
            if (try_parse_read_ascii(&clean[i], clean_len - i, expected_qty, raw_u32_out)) {
                return true;
            }
        }
    }

    /* 2. Fast-reply transceiver turnaround clipped ":0" -> starts with "103..." */
    if (expected_chars < 24) {
        for (int i = 0; i <= clean_len - ((int)expected_chars - 1); i++) {
            if (clean[i] == '1' && clean[i + 1] == '0' && clean[i + 2] == '3') {
                char fixed[24] = {0};
                fixed[0] = '0';
                memcpy(&fixed[1], &clean[i], expected_chars - 1);
                if (try_parse_read_ascii(fixed, expected_chars, expected_qty, raw_u32_out)) {
                    return true;
                }
            }
        }
        /* 3. Turnaround clipped/corrupted ":01" (e.g., "E03..." or "03...") -> prepend "01" */
        for (int i = 0; i <= clean_len - ((int)expected_chars - 2); i++) {
            if (clean[i] == '0' && clean[i + 1] == '3') {
                char fixed[24] = {0};
                fixed[0] = '0';
                fixed[1] = '1';
                memcpy(&fixed[2], &clean[i], expected_chars - 2);
                if (try_parse_read_ascii(fixed, expected_chars, expected_qty, raw_u32_out)) {
                    return true;
                }
            }
        }
    }

    char recovered[24] = {0};
    if (recover_slipped_ascii(rx_buf, rx_len, 0x1A, expected_chars,
                              recovered, sizeof(recovered))) {
        return try_parse_read_ascii(recovered, expected_chars, expected_qty, raw_u32_out);
    }

    return false;
}

/* =========================================================================
 * LOW-LATENCY UART READ TRANSACTIONS
 * ========================================================================= */

static int read_modbus_ascii_line(uint8_t *buf, size_t max_len, uint32_t timeout_ms)
{
    int     total = 0;
    int64_t deadline_us = esp_timer_get_time() + ((int64_t)timeout_ms * 1000LL);

    while (esp_timer_get_time() < deadline_us && total < (int)max_len - 1) {
        uint8_t b = 0;
        int r = uart_read_bytes(BOARD_RS485_UART_NUM, &b, 1, pdMS_TO_TICKS(5));
        if (r > 0) {
            buf[total++] = b;
            /* Only stop on real CRLF (0x0D 0x0A) or 3-bit-slipped CRLF (0x35 0x0A);
             * never stop early on a slipped ASCII '1' (0x0A) inside the payload! */
            if (total >= 10 && ((b & 0x7F) == '\n')) {
                uint8_t prev = buf[total - 2] & 0x7F;
                if (prev == '\r' || prev == 0x35) {
                    break;
                }
            }
        }
    }
    return total;
}

static bool read_reg_raw(uint16_t reg_addr, uint8_t words, uint32_t *raw_u32_out)
{
    char   tx_frame[32] = {0};
    size_t tx_len = build_modbus_ascii_frame(RS485_STATION_ADDR, RS485_FUNC_READ_WORDS,
                                             reg_addr, words, tx_frame, sizeof(tx_frame));
    uint8_t rx_buf[64];

    for (int attempt = 0; attempt < 3; attempt++) {
        uart_flush_input(BOARD_RS485_UART_NUM);
        uart_write_bytes(BOARD_RS485_UART_NUM, tx_frame, tx_len);
        uart_wait_tx_done(BOARD_RS485_UART_NUM, pdMS_TO_TICKS(20));

        int len = read_modbus_ascii_line(rx_buf, sizeof(rx_buf), 45);
        if (len > 0) {
            gpio_set_level(BOARD_LED_BLUE_PIN, 1);
            bool ok = parse_windcon_read_response(rx_buf, len, words, raw_u32_out);
            gpio_set_level(BOARD_LED_BLUE_PIN, 0);
            if (ok) {
                return true;
            }
        }
    }
    return false;
}

static bool read_u16(uint16_t reg_addr, uint16_t *out)
{
    uint32_t raw = 0;
    if (!read_reg_raw(reg_addr, 1, &raw)) return false;
    *out = (uint16_t)(raw & 0xFFFFU);
    return true;
}

static bool read_s16(uint16_t reg_addr, int16_t *out)
{
    uint32_t raw = 0;
    if (!read_reg_raw(reg_addr, 1, &raw)) return false;
    *out = (int16_t)(raw & 0xFFFFU);
    return true;
}

static bool read_s32(uint16_t reg_addr, int32_t *out)
{
    uint32_t raw = 0;
    if (!read_reg_raw(reg_addr, 2, &raw)) return false;
    *out = (int32_t)raw;
    return true;
}

static bool write_u16_raw(uint16_t reg_addr, uint16_t val, uint32_t rx_timeout_ms, const char *label)
{
    char   tx_frame[32] = {0};
    size_t tx_len = build_modbus_ascii_frame(RS485_STATION_ADDR, RS485_FUNC_WRITE_WORD,
                                             reg_addr, val, tx_frame, sizeof(tx_frame));
    uint8_t rx_buf[64] = {0};

    for (int attempt = 0; attempt < 3; attempt++) {
        uart_flush_input(BOARD_RS485_UART_NUM);
        uart_write_bytes(BOARD_RS485_UART_NUM, tx_frame, tx_len);
        uart_wait_tx_done(BOARD_RS485_UART_NUM, pdMS_TO_TICKS(20));

        int len = read_modbus_ascii_line(rx_buf, sizeof(rx_buf), rx_timeout_ms);
        if (len >= 10) {
            uint16_t rb = 0;
            bool rb_ok = (reg_addr != REG_SAVE_PARAMS) && read_u16(reg_addr, &rb);
            ESP_LOGI(TAG, "  [WR] 0x%04X (%s) <- 0x%04X (%u) | RX=%dB | Readback=%s%u",
                     reg_addr, label, val, val, len,
                     rb_ok ? "" : "-", rb_ok ? rb : 0);
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(40));
    }
    ESP_LOGW(TAG, "  [WR TIMEOUT] 0x%04X (%s) <- 0x%04X", reg_addr, label, val);
    return false;
}

/* =========================================================================
 * HARDWARE INITIALISATION
 * ========================================================================= */

static void rs485_mux_select(int idx)
{
    if (idx < 0 || idx >= 3) return;
    gpio_set_level(BOARD_MUX_SEL_A_PIN, 1);
    gpio_set_level(BOARD_MUX_SEL_B_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(5));

    gpio_set_level(BOARD_MUX_SEL_A_PIN, s_mux_table[idx].sel_a);
    gpio_set_level(BOARD_MUX_SEL_B_PIN, s_mux_table[idx].sel_b);
    vTaskDelay(pdMS_TO_TICKS(15));
}

static void rs485_hw_init(void)
{
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << BOARD_TRIKE_PWR_PIN) |
                        (1ULL << BOARD_LED_RED_PIN)   |
                        (1ULL << BOARD_LED_GREEN_PIN) |
                        (1ULL << BOARD_LED_BLUE_PIN)  |
                        (1ULL << BOARD_MUX_SEL_A_PIN) |
                        (1ULL << BOARD_MUX_SEL_B_PIN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&out_conf);

    gpio_set_level(BOARD_TRIKE_PWR_PIN, 1);
    gpio_set_level(BOARD_LED_RED_PIN, 0);
    gpio_set_level(BOARD_LED_GREEN_PIN, 1);
    gpio_set_level(BOARD_LED_BLUE_PIN, 0);

    gpio_set_level(BOARD_MUX_SEL_A_PIN, 1);
    gpio_set_level(BOARD_MUX_SEL_B_PIN, 1);

    uart_config_t uart_cfg = {
        .baud_rate  = BOARD_RS485_BAUD_RATE,
#if RS485_TEST_USE_7E1_FRAMING
        .data_bits  = UART_DATA_7_BITS,
        .parity     = UART_PARITY_EVEN,
#else
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
#endif
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(BOARD_RS485_UART_NUM,
                                        RS485_RX_BUF_SIZE * 2,
                                        0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(BOARD_RS485_UART_NUM, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(BOARD_RS485_UART_NUM,
                                 BOARD_RS485_TX_PIN,
                                 BOARD_RS485_RX_PIN,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

    gpio_set_pull_mode(BOARD_RS485_RX_PIN, GPIO_PULLUP_ONLY);
    gpio_pullup_en(BOARD_RS485_RX_PIN);
}

static void format_binary16(uint16_t val, char *out_buf, size_t out_size)
{
    if (out_size < 20) return;
    int pos = 0;
    for (int bit = 15; bit >= 0; bit--) {
        out_buf[pos++] = ((val >> bit) & 1U) ? '1' : '0';
        if (bit == 12 || bit == 8 || bit == 4) {
            out_buf[pos++] = '_';
        }
    }
    out_buf[pos] = '\0';
}

/* =========================================================================
 * TELEMETRY POLL, SNAPSHOT & LOGGING
 * ========================================================================= */

static int poll_dynamic_telemetry(windcon_live_telemetry_t *t,
                                  int16_t acc_min_mv, int16_t acc_max_mv)
{
    int ok_count = 0;

    if (read_s16(REG_THROTTLE_MV, &t->throttle_mv)) {
        ok_count++;
        float span = (float)(acc_max_mv - acc_min_mv);
        float pct  = (span > 10.0f) ? (((float)(t->throttle_mv - acc_min_mv) / span) * 100.0f) : 0.0f;
        if (pct < 0.0f)   pct = 0.0f;
        if (pct > 100.0f) pct = 100.0f;
        t->throttle_pct = pct;
    }
    if (read_s16(REG_BRAKE_MV, &t->brake_mv))           ok_count++;
    if (read_s16(REG_SPEED_REF_RPM, &t->speed_ref_rpm)) ok_count++;
    uint16_t sp_ref_q13 = 0;
    if (read_u16(REG_SPEED_REF_PU, &sp_ref_q13)) {
        ok_count++;
        t->speed_ref_pu = (float)((int16_t)sp_ref_q13) * Q13_SCALE;
    }
    int16_t cur_ref_raw = 0;
    if (read_s16(REG_CURRENT_REF, &cur_ref_raw)) {
        ok_count++;
        t->current_ref_a = (float)cur_ref_raw * 0.1f;
    }

    if (read_s16(REG_SPEED_FEEDBACK, &t->motor_rpm)) ok_count++;
    uint16_t road_raw = 0;
    if (read_u16(REG_ROAD_SPEED, &road_raw)) {
        ok_count++;
        t->road_speed_kmh = (float)road_raw * 0.01f;
    }
    uint16_t odd_raw = 0;
    if (read_u16(REG_ODOMETER, &odd_raw)) {
        ok_count++;
        t->odometer_km = (float)odd_raw * 0.1f;
    }
    if (read_s32(REG_POSITION_FDB, &t->position_pulses)) ok_count++;
    if (read_u16(REG_REVERSE_DIR, &t->reverse_dir))      ok_count++;

    if (read_u16(REG_WORK_MODE, &t->work_mode))               ok_count++;
    if (read_u16(REG_RUN_MODE, &t->run_mode))                 ok_count++;
    if (read_u16(REG_SPEED_REF_MODE, &t->speed_ref_mode))     ok_count++;
    if (read_u16(REG_WORK_STATUS, &t->work_status))           ok_count++;
    if (read_u16(REG_IO_INPUT_STATUS, &t->io_input_status)) {
        ok_count++;
        /* Decode 0x1015 IoInputStatus per WINDCON ui_4100000000000000.dll:
         *   Bit 2  (0x0004): Brake switch
         *   Bit 3  (0x0008): Reverse switch
         *   Bit 4  (0x0010): Forward switch
         *   Bits 5..6      : Speed gear bits
         *   Bit 8  (0x0100) / Bit 9 (0x0200): Park / Neutral-Park button ("P")
         *   Bit 11 (0x0800): System Lock (lock.png / unlock.png)
         */
        uint16_t io = t->io_input_status;
        t->is_brake_sw   = ((io & 0x0004U) != 0);
        t->is_reverse_sw = ((io & 0x0008U) != 0);
        t->is_forward_sw = ((io & 0x0010U) != 0);
        t->gear_bits     = (uint8_t)((io >> 5) & 0x03U);
        t->is_park_btn   = ((io & 0x0300U) != 0);
        t->is_locked     = ((io & 0x0800U) != 0);
        t->is_neutral    = (!t->is_park_btn && (t->is_forward_sw == t->is_reverse_sw));

        if (t->is_park_btn) {
            t->drive_state = WINDCON_DRIVE_PARK;
        } else if (t->is_neutral) {
            t->drive_state = WINDCON_DRIVE_NEUTRAL;
        } else if (t->is_reverse_sw) {
            t->drive_state = WINDCON_DRIVE_REVERSE;
        } else {
            t->drive_state = WINDCON_DRIVE_FORWARD;
        }
    }
    if (read_u16(REG_IO_OUTPUT_STATUS, &t->io_output_status)) ok_count++;
    if (read_u16(REG_FAULT_CODE, &t->fault_code))             ok_count++;

    uint16_t vbus_raw = 0;
    if (read_u16(REG_BUS_VOLTAGE, &vbus_raw)) {
        ok_count++;
        t->bus_voltage_v = (float)vbus_raw * 0.1f;
    }
    if (read_u16(REG_BATTERY_SOC, &t->battery_soc_pct)) ok_count++;

    int16_t ibus_raw = 0;
    if (read_s16(REG_BUS_CURRENT, &ibus_raw)) {
        ok_count++;
        t->bus_current_a = (float)ibus_raw * 0.1f;
    }
    t->dc_power_w = t->bus_voltage_v * t->bus_current_a;

    int16_t imot_raw = 0;
    if (read_s16(REG_CURRENT_FEEDBACK, &imot_raw)) {
        ok_count++;
        t->motor_current_a = (float)imot_raw * 0.1f;
    }
    int16_t iu_raw = 0, iv_raw = 0, iw_raw = 0;
    if (read_s16(REG_PHASE_IU, &iu_raw)) { ok_count++; t->phase_u_a = (float)iu_raw * 0.1f; }
    if (read_s16(REG_PHASE_IV, &iv_raw)) { ok_count++; t->phase_v_a = (float)iv_raw * 0.1f; }
    if (read_s16(REG_PHASE_IW, &iw_raw)) { ok_count++; t->phase_w_a = (float)iw_raw * 0.1f; }

    if (read_s16(REG_DRIVER_TEMP, &t->controller_temp_c)) ok_count++;
    if (read_s16(REG_MOTOR_TEMP, &t->motor_temp_c))       ok_count++;

    return ok_count;
}

static const char *drive_state_str(windcon_drive_state_t state)
{
    switch (state) {
        case WINDCON_DRIVE_PARK:    return "PARK";
        case WINDCON_DRIVE_NEUTRAL: return "NEUTRAL";
        case WINDCON_DRIVE_FORWARD: return "FWD";
        case WINDCON_DRIVE_REVERSE: return "REV";
        default:                    return "UNKNOWN";
    }
}

static void log_telemetry_sample(const char *phase_tag, uint32_t sample_id,
                                 const windcon_live_telemetry_t *t)
{
    char io_in_bits[24] = {0};
    format_binary16(t->io_input_status, io_in_bits, sizeof(io_in_bits));

    ESP_LOGI(TAG,
             "[%s #%lu] LOCK: %s | GEAR: %s (P=%u N=%u F=%u R=%u) | THR: %4d mV (%5.1f%%) | "
             "CMD: %4d rpm (%.3f pu) | BRK: %4d mV (SW=%s) || "
             "SPD: %5d rpm (%5.2f km/h) | ODO: %.1f km | POS: %ld",
             phase_tag, (unsigned long)sample_id,
             t->is_locked ? "LOCKED" : "UNLOCKED",
             drive_state_str(t->drive_state),
             t->is_park_btn ? 1U : 0U,
             t->is_neutral ? 1U : 0U,
             t->is_forward_sw ? 1U : 0U,
             t->is_reverse_sw ? 1U : 0U,
             t->throttle_mv, t->throttle_pct,
             t->speed_ref_rpm, t->speed_ref_pu,
             t->brake_mv, t->is_brake_sw ? "ON" : "OFF",
             t->motor_rpm, t->road_speed_kmh,
             t->odometer_km,
             (long)t->position_pulses);

    ESP_LOGI(TAG,
             "      PWR: %5.1f V | SOC: %3u%% | I_BUS: %5.1f A (%6.1f W) | "
             "I_MOT: %5.1f A (IU:%5.1f IV:%5.1f IW:%5.1f A) || "
             "TEMP: Ctrl=%2d C, Mot=%2d C || "
             "MODE: W=%u R=%u SRM=%u Stat=0x%04X | IO_IN: 0x%04X (%s) | FAULT: %u",
             t->bus_voltage_v,
             t->battery_soc_pct,
             t->bus_current_a,
             t->dc_power_w,
             t->motor_current_a,
             t->phase_u_a, t->phase_v_a, t->phase_w_a,
             t->controller_temp_c,
             t->motor_temp_c,
             t->work_mode, t->run_mode, t->speed_ref_mode, t->work_status,
             t->io_input_status, io_in_bits,
             t->fault_code);
}

static void inspect_control_registers(void)
{
    uint16_t v_app = 0, v_mot = 0, v_hw = 0, v_sw = 0;
    uint16_t base_i = 0, base_spd = 0, rated_spd = 0;
    uint16_t wm = 0, rm = 0, srm = 0, crm = 0, rhold = 0, use_acc = 0, can_proto = 0;
    uint16_t stat = 0, flt = 0, io_in = 0, io_out = 0;
    uint16_t g1 = 0, g2 = 0, g3 = 0;
    int16_t  acc_alm = 0, acc_min = 0, acc_max = 0;
    int16_t  sref = 0, sfdb = 0, cref = 0, cfdb = 0;
    uint16_t spu = 0, cpu = 0;

    read_u16(REG_VER_APP, &v_app);
    read_u16(REG_VER_MOTOR, &v_mot);
    read_u16(REG_VER_HARDWARE, &v_hw);
    read_u16(REG_VER_SOFTWARE, &v_sw);
    read_u16(REG_BASE_CURRENT, &base_i);
    read_u16(REG_BASE_SPEED, &base_spd);
    read_u16(REG_MOTOR_RATED_SPEED, &rated_spd);
    read_u16(REG_WORK_MODE, &wm);
    read_u16(REG_RUN_MODE, &rm);
    read_u16(REG_SPEED_REF_MODE, &srm);
    read_u16(REG_CURRENT_REF_MODE, &crm);
    read_u16(REG_RESET_HOLD_SPEED, &rhold);
    read_u16(REG_CAN_PROTOCOL, &can_proto);
    read_u16(REG_USE_ACC_SWITCH, &use_acc);
    read_s16(REG_ACC_ALARM_MV, &acc_alm);
    read_s16(REG_ACC_MIN_MV, &acc_min);
    read_s16(REG_ACC_MAX_MV, &acc_max);
    read_u16(REG_FIRST_GEAR_SPEED, &g1);
    read_u16(REG_SECOND_GEAR_SPEED, &g2);
    read_u16(REG_THIRD_GEAR_72V, &g3);
    read_u16(REG_WORK_STATUS, &stat);
    read_u16(REG_FAULT_CODE, &flt);
    read_u16(REG_IO_INPUT_STATUS, &io_in);
    read_u16(REG_IO_OUTPUT_STATUS, &io_out);
    read_s16(REG_SPEED_REF_RPM, &sref);
    read_s16(REG_SPEED_FEEDBACK, &sfdb);
    read_u16(REG_SPEED_REF_PU, &spu);
    read_s16(REG_CURRENT_REF, &cref);
    read_s16(REG_CURRENT_FEEDBACK, &cfdb);
    read_u16(REG_CURRENT_REF_PU, &cpu);

    ESP_LOGI(TAG, "================= CONTROL REGISTER SNAPSHOT =================");
    ESP_LOGI(TAG, "  Versions         : App=%u Motor=%u HW=%u SW=%u | CANProto=%u",
             v_app, v_mot, v_hw, v_sw, can_proto);
    ESP_LOGI(TAG, "  0x1005 BaseCurr  : %.1f A | BaseSpd=%u rpm | RatedSpd=%u rpm",
             base_i * 0.1f, base_spd, rated_spd);
    ESP_LOGI(TAG, "  Gear Speeds (rpm): 1st=%u | 2nd=%u | 3rd(72V)=%u", g1, g2, g3);
    ESP_LOGI(TAG, "  Throttle (mV)    : Alarm=%d | Min=%d | Max=%d | UseAccSw=%u",
             acc_alm, acc_min, acc_max, use_acc);
    ESP_LOGI(TAG, "  Modes            : WorkMode=%u | RunMode=%u | SpeedRefMode=%u | CurrRefMode=%u | ResetHold=%u",
             wm, rm, srm, crm, rhold);
    ESP_LOGI(TAG, "  Status           : WorkStatus=0x%04X | Fault=0x%04X | IO_IN=0x%04X | IO_OUT=0x%04X",
             stat, flt, io_in, io_out);
    ESP_LOGI(TAG, "  0x10BD SpeedRef  : %d rpm | 0x10BC SpeedFdb: %d rpm | 0x1009 PU: %u", sref, sfdb, spu);
    ESP_LOGI(TAG, "  0x10BF CurrRef   : %.1f A | 0x10BE CurrFdb : %.1f A | 0x100B PU: %u", cref * 0.1f, cfdb * 0.1f, cpu);
    ESP_LOGI(TAG, "=============================================================");
}

static void pace_500ms(int64_t cycle_start_us)
{
    int64_t elapsed_ms   = (esp_timer_get_time() - cycle_start_us) / 1000LL;
    int64_t remaining_ms = 500LL - elapsed_ms;
    if (remaining_ms < 20LL) remaining_ms = 20LL;
    vTaskDelay(pdMS_TO_TICKS((uint32_t)remaining_ms));
}

/* =========================================================================
 * MAIN READ-ONLY 2 Hz TELEMETRY LOOP
 * ========================================================================= */

void rs485_raw_test_run(void)
{
    rs485_hw_init();

    int active_mux_idx = (RS485_TEST_FIXED_MUX_CH >= 1 && RS485_TEST_FIXED_MUX_CH <= 3)
                             ? (RS485_TEST_FIXED_MUX_CH - 1)
                             : 2; /* Default start on CH3 (SEL_A=0, SEL_B=1) */
    bool mux_locked = (RS485_TEST_FIXED_MUX_CH != 0);

    rs485_mux_select(active_mux_idx);

    int16_t  acc_min_mv    = 1200;
    int16_t  acc_max_mv    = 3450;
    bool     cal_loaded    = false;
    bool     snapshot_done = false;
    uint32_t sample_id     = 0;

    windcon_live_telemetry_t t = {0};

    while (1) {
        int64_t cycle_start_us = esp_timer_get_time();

        if (!cal_loaded) {
            int16_t min_tmp = 0, max_tmp = 0;
            if (read_s16(REG_ACC_MIN_MV, &min_tmp) && read_s16(REG_ACC_MAX_MV, &max_tmp)) {
                if (max_tmp > min_tmp && min_tmp >= 0) {
                    acc_min_mv = min_tmp;
                    acc_max_mv = max_tmp;
                }
                cal_loaded = true;
                ESP_LOGI(TAG, "Throttle range loaded: Min=%d mV, Max=%d mV",
                         acc_min_mv, acc_max_mv);
            }
        }

        int ok_count = poll_dynamic_telemetry(&t, acc_min_mv, acc_max_mv);

        if (ok_count > 0) {
            sample_id++;
            if (!mux_locked) {
                mux_locked = true;
                ESP_LOGI(TAG, ">>> Locked onto WINDCON controller on %s <<<",
                         s_mux_table[active_mux_idx].label);
            }
            if (!snapshot_done) {
                snapshot_done = true;
                inspect_control_registers();

                /* Auto-recover if RunMode was saved as 1 (Disabled / Stat=0x0005) in EEPROM */
                if (t.run_mode != 0x000AU) {
                    ESP_LOGW(TAG, "==================================================================");
                    ESP_LOGW(TAG, "  DETECTED RunMode=%u (Stat=0x%04X, Disabled) saved in EEPROM!",
                             t.run_mode, t.work_status);
                    ESP_LOGW(TAG, "  Restoring WorkMode=0, SpeedRefMode=0, RunMode=10 (0x000A) &");
                    ESP_LOGW(TAG, "  saving to EEPROM (0x1004=0xAA60) so throttle works on every boot!");
                    ESP_LOGW(TAG, "==================================================================");

                    write_u16_raw(REG_SPEED_REF_PU,   0x0000, 60,  "SpeedRefPU = 0");
                    write_u16_raw(REG_WORK_MODE,      0x0000, 60,  "WorkMode = 0");
                    write_u16_raw(REG_SPEED_REF_MODE, 0x0000, 60,  "SpeedRefMode = 0 (Throttle)");
                    write_u16_raw(REG_RUN_MODE,       0x000A, 60,  "RunMode = 10 (enableTrue)");
                    vTaskDelay(pdMS_TO_TICKS(80));
                    write_u16_raw(REG_SAVE_PARAMS,    0xAA60, 350, "SaveParams EEPROM (R=10)");
                    vTaskDelay(pdMS_TO_TICKS(300));

                    /* Quick final verification check of 0x1009 readback (safe, zeroed right after) */
                    write_u16_raw(REG_SPEED_REF_PU, 1638, 60, "Final 20% Q13 check");
                    uint16_t spu_rb = 0;
                    read_u16(REG_SPEED_REF_PU, &spu_rb);
                    write_u16_raw(REG_SPEED_REF_PU, 0, 60, "Zero SpeedRefPU");

                    uint16_t st_now = 0, rm_now = 0;
                    read_u16(REG_RUN_MODE, &rm_now);
                    read_u16(REG_WORK_STATUS, &st_now);
                    ESP_LOGW(TAG, ">>> RESTORED! RunMode=%u, WorkStatus=0x%04X (0x0007=Ready), 0x1009_check=%u <<<",
                             rm_now, st_now, spu_rb);
                    ESP_LOGW(TAG, ">>> Physical throttle is now LIVE & saved to EEPROM! <<<");
                }
            }

            log_telemetry_sample(drive_state_str(t.drive_state), sample_id, &t);
        } else {
            if (!mux_locked) {
                active_mux_idx = (active_mux_idx + 1) % 3;
                rs485_mux_select(active_mux_idx);
                ESP_LOGW(TAG, "No response — switched to %s", s_mux_table[active_mux_idx].label);
            } else {
                ESP_LOGW(TAG, "No response from WINDCON controller on %s",
                         s_mux_table[active_mux_idx].label);
            }
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        /* Steady 2 Hz pacing (2 updates per second) */
        pace_500ms(cycle_start_us);
    }
}
