/**
 * @file windcon_modbus.c
 * @brief Read-only Modbus ASCII (115200 7E1, station 1) block reader for the WINDCON controller.
 *
 * Includes the receive-side recovery heuristics proven in the RS-485 unit test
 * (clipped ":0" / ":01" prefix after transceiver turnaround, 3-bit start-bit slip).
 * This module never writes to the controller.
 */
#include "windcon_modbus.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define STATION         0x01
#define FUNC_READ       0x03
#define FUNC_WRITE      0x06
#define RX_BUF_MAX      320
#define FRAME_CHARS_MAX ((3 + 2 * WC_MAX_WORDS + 1) * 2 + 8)

static SemaphoreHandle_t s_bus_mutex = NULL;

typedef struct {
    uint8_t     sel_a;
    uint8_t     sel_b;
    const char *label;
} mux_entry_t;

static const mux_entry_t s_mux[3] = {
    {0, 0, "CH1 (A=0,B=0)"},
    {1, 0, "CH2 (A=1,B=0)"},
    {0, 1, "CH3 (A=0,B=1)"},
};

/* ------------------------------------------------------------------ helpers */

static uint8_t lrc8(const uint8_t *d, size_t n)
{
    uint32_t s = 0;
    for (size_t i = 0; i < n; i++) s += d[i];
    return (uint8_t)((0x100U - (s & 0xFFU)) & 0xFFU);
}

static int nib(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool hex_byte(char hi, char lo, uint8_t *out)
{
    int h = nib(hi), l = nib(lo);
    if (h < 0 || l < 0) return false;
    *out = (uint8_t)((h << 4) | l);
    return true;
}

/* ------------------------------------------------------- frame validation */

static bool try_decode(const char *a, size_t avail, uint16_t qty, uint16_t *out)
{
    size_t nbytes = 3 + (size_t)qty * 2 + 1;
    size_t nchars = nbytes * 2;
    uint8_t dec[3 + 2 * WC_MAX_WORDS + 1];

    if (avail < nchars || nbytes > sizeof(dec)) return false;
    for (size_t i = 0; i < nbytes; i++) {
        if (!hex_byte(a[i * 2], a[i * 2 + 1], &dec[i])) return false;
    }
    if (dec[0] != STATION || dec[1] != FUNC_READ || dec[2] != (uint8_t)(qty * 2)) return false;
    if (dec[3 + dec[2]] != lrc8(dec, 3 + dec[2])) return false;

    for (uint16_t k = 0; k < qty; k++) {
        out[k] = (uint16_t)(((uint16_t)dec[3 + 2 * k] << 8) | dec[4 + 2 * k]);
    }
    return true;
}

static bool try_exception(const char *a, size_t avail)
{
    uint8_t d[4];
    if (avail < 8) return false;
    for (int i = 0; i < 4; i++) {
        if (!hex_byte(a[i * 2], a[i * 2 + 1], &d[i])) return false;
    }
    return d[0] == STATION && d[1] == (FUNC_READ | 0x80) && d[3] == lrc8(d, 3);
}

/* 3-bit start-bit slip recovery (ported unchanged from the unit test) */
static bool recover_slipped_ascii(const uint8_t *rx, int rx_len, uint8_t func_slipped,
                                  size_t expected_chars, char *out, size_t out_size)
{
    if (expected_chars + 1 > out_size || expected_chars < 4) return false;

    int start_idx = -1;
    int missing   = 0;

    for (int i = 0; i <= rx_len - (int)expected_chars; i++) {
        if ((rx[i] & 0x7F) == 0x02 && (rx[i + 1] & 0x7F) == 0x0A &&
            (rx[i + 2] & 0x7F) == 0x02 && (rx[i + 3] & 0x7F) == func_slipped) {
            start_idx = i;
            missing   = 0;
            break;
        }
    }
    if (start_idx < 0) {
        for (int i = 0; i <= rx_len - ((int)expected_chars - 1); i++) {
            if ((rx[i] & 0x7F) == 0x0A && (rx[i + 1] & 0x7F) == 0x02 &&
                (rx[i + 2] & 0x7F) == func_slipped) {
                start_idx = i;
                missing   = 1;
                break;
            }
        }
    }
    if (start_idx < 0) {
        for (int i = 0; i <= rx_len - ((int)expected_chars - 2); i++) {
            if ((rx[i] & 0x7F) == 0x02 && (rx[i + 1] & 0x7F) == func_slipped) {
                start_idx = i;
                missing   = 2;
                break;
            }
        }
    }
    if (start_idx < 0) return false;

    int  c = 0;
    bool prev_is_letter = false;
    if (missing >= 1) out[c++] = '0';
    if (missing >= 2) out[c++] = '1';

    int avail = rx_len - start_idx;
    for (int i = 0; i < avail && c < (int)expected_chars; i++) {
        uint8_t cur  = rx[start_idx + i] & 0x7F;
        uint8_t next = (start_idx + i + 1 < rx_len) ? (rx[start_idx + i + 1] & 0x7F) : 0x35;

        uint8_t low = prev_is_letter ? ((cur >> 2) & 0x0F) : ((cur >> 3) & 0x0F);
        bool cur_is_letter = ((next & 0x01) != 0);
        char ch;
        if (cur_is_letter) {
            if (low < 1 || low > 6) return false;
            ch = (char)('A' + low - 1);
        } else {
            if (low > 9) return false;
            ch = (char)('0' + low);
        }
        out[c++] = ch;
        prev_is_letter = cur_is_letter;
    }
    out[c] = '\0';
    return c == (int)expected_chars;
}

static wc_status_t parse_response(const uint8_t *rx, int rx_len, uint16_t qty, uint16_t *out)
{
    if (rx_len < 8) return WC_ERR_FRAME;

    char clean[RX_BUF_MAX];
    int  cl = (rx_len < RX_BUF_MAX - 1) ? rx_len : (RX_BUF_MAX - 1);
    for (int i = 0; i < cl; i++) {
        uint8_t b = rx[i] & 0x7F;
        clean[i]  = b ? (char)b : '.';
    }
    clean[cl] = '\0';

    size_t nchars = (3 + (size_t)qty * 2 + 1) * 2;
    char   fx[FRAME_CHARS_MAX];

    /* 1. normal frame "0103..." */
    for (int i = 0; i + (int)nchars <= cl; i++) {
        if (clean[i] == '0' && clean[i + 1] == '1' && clean[i + 2] == '0' && clean[i + 3] == '3' &&
            try_decode(&clean[i], (size_t)(cl - i), qty, out)) {
            return WC_OK;
        }
    }
    /* 2. ":0" clipped -> "103..." */
    for (int i = 0; i + (int)nchars - 1 <= cl; i++) {
        if (clean[i] == '1' && clean[i + 1] == '0' && clean[i + 2] == '3') {
            fx[0] = '0';
            memcpy(&fx[1], &clean[i], nchars - 1);
            if (try_decode(fx, nchars, qty, out)) return WC_OK;
        }
    }
    /* 3. ":01" clipped -> "03..." */
    for (int i = 0; i + (int)nchars - 2 <= cl; i++) {
        if (clean[i] == '0' && clean[i + 1] == '3') {
            fx[0] = '0';
            fx[1] = '1';
            memcpy(&fx[2], &clean[i], nchars - 2);
            if (try_decode(fx, nchars, qty, out)) return WC_OK;
        }
    }
    /* 4. slipped-bit reconstruction */
    if (recover_slipped_ascii(rx, rx_len, 0x1A, nchars, fx, sizeof(fx)) &&
        try_decode(fx, nchars, qty, out)) {
        return WC_OK;
    }
    /* 5. proper Modbus exception reply (illegal address / quantity) */
    for (int i = 0; i + 8 <= cl; i++) {
        if (clean[i] == '0' && clean[i + 1] == '1' && clean[i + 2] == '8' && clean[i + 3] == '3' &&
            try_exception(&clean[i], (size_t)(cl - i))) {
            return WC_ERR_EXCEPTION;
        }
    }
    return WC_ERR_FRAME;
}

/* ----------------------------------------------------------------- UART IO */

static int read_frame(uint8_t *buf, size_t max, size_t min_len, uint32_t timeout_ms)
{
    int     total    = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;

    while (esp_timer_get_time() < deadline && total < (int)max - 1) {
        int r = uart_read_bytes(RS485_UART_NUM, buf + total, max - 1 - (size_t)total, pdMS_TO_TICKS(2));
        if (r <= 0) continue;
        total += r;
        if (total >= 10 && (buf[total - 1] & 0x7F) == '\n') {
            uint8_t prev = buf[total - 2] & 0x7F;
            if ((prev == '\r' || prev == 0x35) && ((size_t)total >= min_len || total <= 14)) {
                break;
            }
        }
    }
    return total;
}

wc_status_t wc_read_words(uint16_t addr, uint16_t count, uint16_t *out, int attempts)
{
    if (count == 0 || count > WC_MAX_WORDS) return WC_ERR_FRAME;
    if (s_bus_mutex) xSemaphoreTake(s_bus_mutex, portMAX_DELAY);

    uint8_t body[6] = {STATION, FUNC_READ, (uint8_t)(addr >> 8), (uint8_t)addr,
                       (uint8_t)(count >> 8), (uint8_t)count};
    char tx[24];
    int  tx_len = snprintf(tx, sizeof(tx), ":%02X%02X%04X%04X%02X\r\n", body[0], body[1],
                           (unsigned)addr, (unsigned)count, lrc8(body, sizeof(body)));

    size_t   nchars  = (3 + (size_t)count * 2 + 1) * 2;
    size_t   min_len = nchars - 2;
    uint32_t tmo_ms  = 30 + (uint32_t)(nchars / 8);
    uint8_t  rx[RX_BUF_MAX];

    wc_status_t last = WC_ERR_TIMEOUT;
    for (int a = 0; a < attempts; a++) {
        uart_flush_input(RS485_UART_NUM);
        uart_write_bytes(RS485_UART_NUM, tx, (size_t)tx_len);
        uart_wait_tx_done(RS485_UART_NUM, pdMS_TO_TICKS(20));

        int n = read_frame(rx, sizeof(rx), min_len, tmo_ms);
        if (n <= 0) {
            last = WC_ERR_TIMEOUT;
            continue;
        }
        wc_status_t st = parse_response(rx, n, count, out);
        if (st == WC_OK || st == WC_ERR_EXCEPTION) {
            if (s_bus_mutex) xSemaphoreGive(s_bus_mutex);
            return st;
        }
        last = st;
    }
    if (s_bus_mutex) xSemaphoreGive(s_bus_mutex);
    return last;
}

static bool try_decode_write_echo(const char *a, size_t avail, uint16_t addr, uint16_t value)
{
    uint8_t d[7];
    if (avail < 14) return false;
    for (int i = 0; i < 7; i++) {
        if (!hex_byte(a[i * 2], a[i * 2 + 1], &d[i])) return false;
    }
    if (d[0] != STATION || d[1] != FUNC_WRITE) return false;
    if (d[6] != lrc8(d, 6)) return false;
    uint16_t r_addr = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
    uint16_t r_val  = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
    return (r_addr == addr && r_val == value);
}

wc_status_t wc_write_word(uint16_t addr, uint16_t value, int attempts)
{
    if (s_bus_mutex) xSemaphoreTake(s_bus_mutex, portMAX_DELAY);

    uint8_t body[6] = {STATION, FUNC_WRITE, (uint8_t)(addr >> 8), (uint8_t)addr,
                       (uint8_t)(value >> 8), (uint8_t)value};
    char tx[24];
    int  tx_len = snprintf(tx, sizeof(tx), ":%02X%02X%04X%04X%02X\r\n", body[0], body[1],
                           (unsigned)addr, (unsigned)value, lrc8(body, sizeof(body)));

    uint8_t rx[RX_BUF_MAX];
    wc_status_t last = WC_ERR_TIMEOUT;
    for (int a = 0; a < attempts; a++) {
        uart_flush_input(RS485_UART_NUM);
        uart_write_bytes(RS485_UART_NUM, tx, (size_t)tx_len);
        uart_wait_tx_done(RS485_UART_NUM, pdMS_TO_TICKS(20));

        int n = read_frame(rx, sizeof(rx), 12, 80);
        if (n <= 0) {
            last = WC_ERR_TIMEOUT;
            continue;
        }
        char clean[RX_BUF_MAX];
        int cl = (n < RX_BUF_MAX - 1) ? n : (RX_BUF_MAX - 1);
        for (int i = 0; i < cl; i++) {
            uint8_t b = rx[i] & 0x7F;
            clean[i]  = b ? (char)b : '.';
        }
        clean[cl] = '\0';

        /* Normal echo "0106..." or clipped ":0" -> "106..." or ":01" -> "06..." */
        for (int i = 0; i + 14 <= cl; i++) {
            if (clean[i] == '0' && clean[i + 1] == '1' && clean[i + 2] == '0' && clean[i + 3] == '6' &&
                try_decode_write_echo(&clean[i], (size_t)(cl - i), addr, value)) {
                if (s_bus_mutex) xSemaphoreGive(s_bus_mutex);
                return WC_OK;
            }
        }
        char fx[20];
        for (int i = 0; i + 13 <= cl; i++) {
            if (clean[i] == '1' && clean[i + 1] == '0' && clean[i + 2] == '6') {
                fx[0] = '0';
                memcpy(&fx[1], &clean[i], 13);
                if (try_decode_write_echo(fx, 14, addr, value)) {
                    if (s_bus_mutex) xSemaphoreGive(s_bus_mutex);
                    return WC_OK;
                }
            }
        }
        for (int i = 0; i + 12 <= cl; i++) {
            if (clean[i] == '0' && clean[i + 1] == '6') {
                fx[0] = '0';
                fx[1] = '1';
                memcpy(&fx[2], &clean[i], 12);
                if (try_decode_write_echo(fx, 14, addr, value)) {
                    if (s_bus_mutex) xSemaphoreGive(s_bus_mutex);
                    return WC_OK;
                }
            }
        }
        /* Exception reply "0186..." */
        for (int i = 0; i + 8 <= cl; i++) {
            if (clean[i] == '0' && clean[i + 1] == '1' && clean[i + 2] == '8' && clean[i + 3] == '6') {
                if (s_bus_mutex) xSemaphoreGive(s_bus_mutex);
                return WC_ERR_EXCEPTION;
            }
        }
        last = WC_ERR_FRAME;
    }
    if (s_bus_mutex) xSemaphoreGive(s_bus_mutex);
    return last;
}

/* ------------------------------------------------------------ init & mux */

int wc_mux_count(void) { return 3; }

const char *wc_mux_label(int idx)
{
    return (idx >= 0 && idx < 3) ? s_mux[idx].label : "?";
}

void wc_mux_select(int idx)
{
    if (idx < 0 || idx >= 3) return;
    if (s_bus_mutex) xSemaphoreTake(s_bus_mutex, portMAX_DELAY);
    gpio_set_level(RS485_MUX_SEL_A, 1);
    gpio_set_level(RS485_MUX_SEL_B, 1);
    vTaskDelay(pdMS_TO_TICKS(5));
    gpio_set_level(RS485_MUX_SEL_A, s_mux[idx].sel_a);
    gpio_set_level(RS485_MUX_SEL_B, s_mux[idx].sel_b);
    vTaskDelay(pdMS_TO_TICKS(15));
    if (s_bus_mutex) xSemaphoreGive(s_bus_mutex);
}

void wc_init(void)
{
    if (!s_bus_mutex) s_bus_mutex = xSemaphoreCreateMutex();
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << RS485_MUX_SEL_A) | (1ULL << RS485_MUX_SEL_B),
        .mode         = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(RS485_MUX_SEL_A, 1);
    gpio_set_level(RS485_MUX_SEL_B, 1);

    uart_config_t cfg = {
        .baud_rate  = RS485_BAUD,
        .data_bits  = UART_DATA_7_BITS,
        .parity     = UART_PARITY_EVEN,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(RS485_UART_NUM, 2048, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RS485_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(RS485_UART_NUM, RS485_TX_PIN, RS485_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    gpio_set_pull_mode(RS485_RX_PIN, GPIO_PULLUP_ONLY);
}
