/**
 * @file tcu_clock.h
 * @brief Wall-clock anchors for the data log.
 *
 * Every record in the log carries the TCU's own monotonic counter (esp_timer, us since boot).
 * A background task periodically asks the Quectel modem for real time
 * (GPS first, then network time) and logs an anchor {epoch_ms, uptime_us, source}.
 * The CSV extractor uses those anchors to turn uptime into exact UTC.
 */
#pragma once

#include <stdint.h>

typedef enum {
    CLK_SRC_NONE = 0,
    CLK_SRC_GPS  = 1,  /**< AT+QGPSLOC (ms resolution UTC)      */
    CLK_SRC_NET  = 2,  /**< AT+QLTS=2 network UTC (1 s)          */
    CLK_SRC_CCLK = 3,  /**< AT+CCLK? modem RTC + tz (1 s)        */
} clk_source_t;

/** Start the background time-sync task (non-blocking). */
void tcu_clock_start(void);

/** Last good sync source (CLK_SRC_NONE until the first sync). */
clk_source_t tcu_clock_last_source(void);
