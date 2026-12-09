/**
 * @file windcon_modbus.h
 * @brief Read-only Modbus ASCII (func 0x03) access to the WINDCON controller over RS-485.
 */
#pragma once

#include <stdint.h>

#define WC_MAX_WORDS 64

typedef enum {
    WC_OK = 0,
    WC_ERR_TIMEOUT,    /**< no reply                                  */
    WC_ERR_EXCEPTION,  /**< valid Modbus exception reply (bad address) */
    WC_ERR_FRAME,      /**< garbled reply / LRC mismatch               */
} wc_status_t;

void        wc_init(void);
void        wc_mux_select(int idx);        /* 0..2 = CH1..CH3 */
int         wc_mux_count(void);
const char *wc_mux_label(int idx);

/** Read `count` (1..WC_MAX_WORDS) holding registers starting at `addr` (func 0x03). */
wc_status_t wc_read_words(uint16_t addr, uint16_t count, uint16_t *out, int attempts);

/** Write a single holding register `addr` = `value` (func 0x06, thread-safe). */
wc_status_t wc_write_word(uint16_t addr, uint16_t value, int attempts);
