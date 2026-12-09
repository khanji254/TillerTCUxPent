/**
 * @file main.c
 * @brief KSC TCU V2.1 - WINDCON RS-485 CSV data logger with Wi-Fi AP dashboard.
 */
#include "board_pins.h"
#include "flash_log.h"
#include "tcu_clock.h"
#include "web_ap.h"
#include "windcon_modbus.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#define TAG "DATALOGGER"

#define SAMPLE_PERIOD_MS     200
#define SCAN_FIRST_ADDR      0x1000
#define SCAN_LAST_ADDR       0x11FF
#define MAX_BLOCKS           128
#define BITMAP_BYTES         (MAX_BLOCKS / 8)
#define LOST_AFTER_CYCLES    8
#define STATUS_EVERY_CYCLES  25
#define STREAM_LIVE_SERIAL   1

typedef struct __attribute__((packed)) {
    uint16_t addr;
    uint16_t count;
} block_t;

#define SAMPLE_HDR_BYTES (8 + 4 + BITMAP_BYTES)

static block_t s_blocks[MAX_BLOCKS];
static int     s_nblocks;
static int     s_total_words;
static uint8_t s_sample[SAMPLE_HDR_BYTES + 2 * (SCAN_LAST_ADDR - SCAN_FIRST_ADDR + 1)] __attribute__((aligned(4)));

/* --------------------------------------------------------------------- LEDs */
static void leds_init(void)
{
    /* Hold key switch (PIN_TRIKE_PWR / GPIO21) ON by default without boot glitch */
    gpio_hold_dis(PIN_TRIKE_PWR);
    gpio_set_level(PIN_TRIKE_PWR, 1);
    gpio_config_t pwr_io = {
        .pin_bit_mask = (1ULL << PIN_TRIKE_PWR),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&pwr_io);
    gpio_set_level(PIN_TRIKE_PWR, 1);
    gpio_hold_en(PIN_TRIKE_PWR);

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_LED_RED) | (1ULL << PIN_LED_GREEN) | (1ULL << PIN_LED_BLUE),
        .mode         = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(PIN_LED_RED, 1);
    gpio_set_level(PIN_LED_GREEN, 0);
    gpio_set_level(PIN_LED_BLUE, 0);
}

/* ------------------------------------------------------ controller discovery */
static int find_controller(void)
{
    uint16_t v;
    int round = 0;

    fl_live_data_t offline = {0};
    offline.controller_connected = false;
    strncpy(offline.mux_label, "Searching...", sizeof(offline.mux_label) - 1);
    strncpy(offline.gear, "N/A", sizeof(offline.gear) - 1);
    flash_log_update_live(&offline);

    for (;;) {
        for (int idx = 0; idx < wc_mux_count(); idx++) {
            wc_mux_select(idx);
            gpio_set_level(PIN_LED_BLUE, 1);
            wc_status_t st = wc_read_words(SCAN_FIRST_ADDR, 1, &v, 3);
            gpio_set_level(PIN_LED_BLUE, 0);
            if (st == WC_OK) {
                ESP_LOGI(TAG, "WINDCON found on %s (VerApp=0x%04X)", wc_mux_label(idx), v);
                return idx;
            }
        }
        if ((++round % 5) == 1) {
            ESP_LOGW(TAG, "no WINDCON controller answering on any mux channel (round %d)", round);
        }
        gpio_set_level(PIN_LED_GREEN, round & 1);
    }
}

static void add_block(uint16_t addr, uint16_t count)
{
    if (s_nblocks >= MAX_BLOCKS) return;
    s_blocks[s_nblocks].addr  = addr;
    s_blocks[s_nblocks].count = count;
    s_nblocks++;
    s_total_words += count;
}

static void probe_range(uint16_t addr, uint16_t count)
{
    uint16_t tmp[WC_MAX_WORDS];
    if (wc_read_words(addr, count, tmp, 2) == WC_OK) {
        add_block(addr, count);
        return;
    }
    if (count == 1) return;
    uint16_t h = count / 2;
    probe_range(addr, h);
    probe_range((uint16_t)(addr + h), (uint16_t)(count - h));
}

static void discover_layout(int mux_idx)
{
    s_nblocks     = 0;
    s_total_words = 0;
    for (uint32_t a = SCAN_FIRST_ADDR; a <= SCAN_LAST_ADDR; a += WC_MAX_WORDS) {
        uint32_t rem = SCAN_LAST_ADDR - a + 1;
        probe_range((uint16_t)a, (uint16_t)(rem < WC_MAX_WORDS ? rem : WC_MAX_WORDS));
    }

    struct __attribute__((packed)) {
        uint8_t  mux_idx;
        uint8_t  reserved;
        uint16_t nblocks;
        block_t  blocks[MAX_BLOCKS];
    } lay = {
        .mux_idx  = (uint8_t)mux_idx,
        .reserved = 0,
        .nblocks  = (uint16_t)s_nblocks,
    };
    memcpy(lay.blocks, s_blocks, sizeof(block_t) * (size_t)s_nblocks);
    flash_log_append(FL_REC_LAYOUT, &lay, (uint16_t)(4 + sizeof(block_t) * (size_t)s_nblocks));

    ESP_LOGI(TAG, "layout: %d blocks, %d words on %s", s_nblocks, s_total_words, wc_mux_label(mux_idx));
}

/* ---------------------------------------------------------------- sampling */
static int sample_cycle(void)
{
    int64_t   t0     = esp_timer_get_time();
    uint8_t  *bitmap = &s_sample[12];
    uint16_t *words  = (uint16_t *)&s_sample[SAMPLE_HDR_BYTES];
    int       fails = 0, idx = 0;

    memset(bitmap, 0, BITMAP_BYTES);
    for (int b = 0; b < s_nblocks; b++) {
        uint16_t cnt = s_blocks[b].count;
        if (wc_read_words(s_blocks[b].addr, cnt, &words[idx], 2) != WC_OK) {
            memset(&words[idx], 0, 2u * cnt);
            bitmap[b / 8] |= (uint8_t)(1u << (b % 8));
            fails++;
        }
        idx += cnt;
    }

    uint32_t dur = (uint32_t)(esp_timer_get_time() - t0);
    memcpy(&s_sample[0], &t0, 8);
    memcpy(&s_sample[8], &dur, 4);
    return fails;
}

static bool sample_get_word(uint16_t addr, uint16_t *out)
{
    const uint8_t  *bitmap = &s_sample[12];
    const uint16_t *words  = (const uint16_t *)&s_sample[SAMPLE_HDR_BYTES];
    int idx = 0;
    for (int b = 0; b < s_nblocks; b++) {
        uint16_t start = s_blocks[b].addr;
        uint16_t cnt   = s_blocks[b].count;
        if (addr >= start && addr < (uint16_t)(start + cnt)) {
            if ((bitmap[b / 8] >> (b % 8)) & 1u) return false;
            *out = words[idx + (addr - start)];
            return true;
        }
        idx += cnt;
    }
    return false;
}

static void publish_live(int mux_idx, uint32_t seq, int fails)
{
    uint64_t up_us = 0;
    memcpy(&up_us, &s_sample[0], 8);

    uint16_t vbus = 0, soc = 0, ctemp = 0, mtemp = 0, thr = 0, brk = 0;
    uint16_t flt = 0, stat = 0, io = 0, road = 0, ibus = 0, spd = 0, imot = 0;

    sample_get_word(0x100D, &vbus);
    sample_get_word(0x100E, &soc);
    sample_get_word(0x1010, &ctemp);
    sample_get_word(0x1011, &mtemp);
    sample_get_word(0x1012, &thr);
    sample_get_word(0x1013, &flt);
    sample_get_word(0x1014, &stat);
    sample_get_word(0x1015, &io);
    sample_get_word(0x1017, &brk);
    sample_get_word(0x101C, &road);
    sample_get_word(0x1051, &ibus);
    sample_get_word(0x10BC, &spd);
    sample_get_word(0x10BE, &imot);

    bool locked = (io & 0x0800u) != 0;
    bool park   = (io & 0x0300u) != 0;
    bool fwd    = (io & 0x0010u) != 0;
    bool rev    = (io & 0x0008u) != 0;
    const char *gear = park ? "PARK" : ((fwd == rev) ? "NEUT" : (rev ? "REV" : "FWD"));

    fl_live_data_t live = {0};
    live.controller_connected = true;
    strncpy(live.mux_label, wc_mux_label(mux_idx), sizeof(live.mux_label) - 1);
    live.nblocks     = s_nblocks;
    live.total_words = s_total_words;
    live.seq         = seq;
    live.fails       = fails;
    live.uptime_us   = up_us;
    live.vbus_v      = vbus * 0.1f;
    live.soc_pct     = soc;
    live.ctemp_c     = (int16_t)ctemp;
    live.mtemp_c     = (int16_t)mtemp;
    live.thr_mv      = (int16_t)thr;
    live.brk_mv      = (int16_t)brk;
    live.spd_rpm     = (int16_t)spd;
    live.road_kmh    = road * 0.01f;
    live.ibus_a      = (int16_t)ibus * 0.1f;
    live.imot_a      = (int16_t)imot * 0.1f;
    live.stat        = stat;
    live.io          = io;
    live.flt         = flt;
    live.locked      = locked;
    strncpy(live.gear, gear, sizeof(live.gear) - 1);

    flash_log_update_live(&live);

#if STREAM_LIVE_SERIAL
    ESP_LOGI(TAG,
             "[#%" PRIu32 " %.2fs] %s/%s | THR:%dmV BRK:%dmV | SPD:%drpm(%.2fkm/h) | "
             "V:%.1fV SOC:%u%% Ib:%.1fA Im:%.1fA | T:%d/%dC | Stat:0x%04X IO:0x%04X FLT:%u (fail=%d)",
             seq, (double)up_us / 1e6, locked ? "LOCK" : "UNLK", gear,
             live.thr_mv, live.brk_mv, live.spd_rpm, live.road_kmh,
             live.vbus_v, live.soc_pct, live.ibus_a, live.imot_a,
             live.ctemp_c, live.mtemp_c, live.stat, live.io, live.flt, fails);
#endif
}

void app_main(void)
{
    leds_init();

    if (flash_log_init() != ESP_OK) {
        for (;;) {
            gpio_set_level(PIN_LED_RED, 0);
            vTaskDelay(pdMS_TO_TICKS(150));
            gpio_set_level(PIN_LED_RED, 1);
            vTaskDelay(pdMS_TO_TICKS(150));
        }
    }

    /* Start Wi-Fi AP & web dashboard first so logs are always accessible */
    web_ap_start();

    wc_init();
    tcu_clock_start();

    for (;;) {
        gpio_set_level(PIN_LED_GREEN, 0);
        int mux = find_controller();
        discover_layout(mux);
        if (s_nblocks == 0) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        uint32_t cycles = 0, dead_streak = 0;
        int64_t  next   = esp_timer_get_time();

        for (;;) {
            int      fails   = sample_cycle();
            uint16_t payload = (uint16_t)(SAMPLE_HDR_BYTES + 2 * s_total_words);

            if (fails >= s_nblocks) {
                if (++dead_streak >= LOST_AFTER_CYCLES) {
                    ESP_LOGW(TAG, "controller lost after %" PRIu32 " dead cycles - re-scanning", dead_streak);
                    break;
                }
            } else {
                dead_streak = 0;
                flash_log_append(FL_REC_SAMPLE, s_sample, payload);
                publish_live(mux, cycles + 1, fails);
            }

            cycles++;
            if ((cycles % 5) == 0) {
                gpio_set_level(PIN_LED_GREEN, (cycles / 5) & 1);
            }
            if ((cycles % STATUS_EVERY_CYCLES) == 0) {
                uint64_t fbytes = 0, free_b = 0, total_b = 0;
                uint32_t samp = 0, bid = 0;
                flash_log_get_storage(&fbytes, &free_b, &total_b, &samp, &bid);
                ESP_LOGI(TAG, "logged=%" PRIu32 " samples (%" PRIu64 " KB) | free=%" PRIu64 " KB | clk_src=%d",
                         samp, fbytes / 1024, free_b / 1024, (int)tcu_clock_last_source());
            }

            next += (int64_t)SAMPLE_PERIOD_MS * 1000;
            int64_t now = esp_timer_get_time();
            if (next > now) {
                vTaskDelay(pdMS_TO_TICKS((uint32_t)((next - now) / 1000)));
            } else {
                vTaskDelay(1);
                next = esp_timer_get_time();
            }
        }
    }
}
