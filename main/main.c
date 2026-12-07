/**
 * @file main.c
 * @brief KSC TCU V2.1 - WINDCON raw register data logger.
 *
 * Every SAMPLE_PERIOD_MS the whole readable register space of the WINDCON controller
 * (0x1000..0x10FF, discovered at start-up) is read with Modbus block reads and stored
 * UNPROCESSED in the "datalog" flash partition, tagged with the TCU uptime counter.
 * tcu_clock.c separately logs {epoch, uptime} anchors from GPS / network time.
 * Extract with tools/extract_datalog.py.
 */
#include "board_pins.h"
#include "flash_log.h"
#include "tcu_clock.h"
#include "windcon_modbus.h"

#include "driver/gpio.h"
#include "esp_flash.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define TAG "DATALOGGER"

/* ------------------------------------------------------------ configuration */
#define SAMPLE_PERIOD_MS     200
#define SCAN_FIRST_ADDR      0x1000
#define SCAN_LAST_ADDR       0x11FF   /* whole controller space; unreadable addresses are skipped at probe */
#define MAX_BLOCKS           128
#define BITMAP_BYTES         (MAX_BLOCKS / 8)
#define LOST_AFTER_CYCLES    8      /* consecutive all-fail cycles => re-discover */
#define STATUS_EVERY_CYCLES  25
#define STREAM_LIVE_DATA     1      /* 1 = print each stored sample live on serial */
#define FW_FORMAT_VERSION    1

typedef struct __attribute__((packed)) {
    uint32_t boot_id;
    uint32_t reset_reason;
    uint32_t flash_size;
    uint32_t partition_size;
    uint32_t period_ms;
    uint16_t format_version;
    uint16_t reserved;
} boot_rec_t;

typedef struct __attribute__((packed)) {
    uint16_t addr;
    uint16_t count;
} block_t;

#define SAMPLE_HDR_BYTES (8 + 4 + BITMAP_BYTES)

static block_t  s_blocks[MAX_BLOCKS];
static int      s_nblocks;
static int      s_total_words;
static uint8_t  s_sample[SAMPLE_HDR_BYTES + 2 * (SCAN_LAST_ADDR - SCAN_FIRST_ADDR + 1)] __attribute__((aligned(4)));

/* --------------------------------------------------------------------- LEDs */
static void leds_init(void)
{
    /* Hold key switch (PIN_TRIKE_PWR / GPIO21) ON by default without boot glitch */
    gpio_hold_dis(PIN_TRIKE_PWR);
    gpio_set_level(PIN_TRIKE_PWR, 1);
    gpio_config_t pwr_io = {
        .pin_bit_mask = (1ULL << PIN_TRIKE_PWR),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&pwr_io);
    gpio_set_level(PIN_TRIKE_PWR, 1);
    gpio_hold_en(PIN_TRIKE_PWR);

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_LED_RED) | (1ULL << PIN_LED_GREEN) | (1ULL << PIN_LED_BLUE),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(PIN_LED_RED, 1);
    gpio_set_level(PIN_LED_GREEN, 0);
    gpio_set_level(PIN_LED_BLUE, 0);
}

static void note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void note(const char *fmt, ...)
{
    char    buf[120];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
    flash_log_append(FL_REC_NOTE, buf, (uint16_t)n);
    ESP_LOGI(TAG, "NOTE: %s", buf);
}

/* ------------------------------------------------------ controller discovery */

static int find_controller(void)
{
    uint16_t v;
    int      round = 0;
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
    if (s_nblocks >= MAX_BLOCKS) {
        ESP_LOGE(TAG, "too many blocks - 0x%04X dropped", addr);
        return;
    }
    s_blocks[s_nblocks].addr  = addr;
    s_blocks[s_nblocks].count = count;
    s_nblocks++;
    s_total_words += count;
}

static void probe_range(uint16_t addr, uint16_t count)
{
    uint16_t    tmp[WC_MAX_WORDS];
    wc_status_t st = wc_read_words(addr, count, tmp, 2);
    if (st == WC_OK) {
        add_block(addr, count);
        return;
    }
    if (count == 1) return; /* unreadable address */
    uint16_t h = count / 2;
    probe_range(addr, h);
    probe_range((uint16_t)(addr + h), (uint16_t)(count - h));
}

static void discover_layout(int mux_idx)
{
    s_nblocks     = 0;
    s_total_words = 0;
    int64_t t0 = esp_timer_get_time();

    for (uint32_t a = SCAN_FIRST_ADDR; a <= SCAN_LAST_ADDR; a += WC_MAX_WORDS) {
        uint32_t remaining = SCAN_LAST_ADDR - a + 1;
        probe_range((uint16_t)a, (uint16_t)(remaining < WC_MAX_WORDS ? remaining : WC_MAX_WORDS));
    }

    struct __attribute__((packed)) {
        uint8_t  mux_idx;
        uint8_t  reserved;
        uint16_t nblocks;
        block_t  blocks[MAX_BLOCKS];
    } lay;
    lay.mux_idx  = (uint8_t)mux_idx;
    lay.reserved = 0;
    lay.nblocks  = (uint16_t)s_nblocks;
    memcpy(lay.blocks, s_blocks, sizeof(block_t) * (size_t)s_nblocks);
    flash_log_append(FL_REC_LAYOUT, &lay, (uint16_t)(4 + sizeof(block_t) * (size_t)s_nblocks));

    uint32_t rec_bytes = 8 + SAMPLE_HDR_BYTES + 2 * (uint32_t)s_total_words;
    double   rate      = (double)rec_bytes * (1000.0 / SAMPLE_PERIOD_MS);
    double   usable    = (double)flash_log_partition_size() * (FL_SECTOR_SIZE - 16) / FL_SECTOR_SIZE;
    ESP_LOGI(TAG, "layout: %d blocks, %d words in %.1f s | record=%" PRIu32 " B | %.0f B/s | capacity ~%.2f h",
             s_nblocks, s_total_words, (double)(esp_timer_get_time() - t0) / 1e6, rec_bytes, rate,
             rate > 0 ? usable / rate / 3600.0 : 0.0);
    for (int i = 0; i < s_nblocks; i++) {
        ESP_LOGI(TAG, "  block %3d: 0x%04X x %u", i, s_blocks[i].addr, s_blocks[i].count);
    }
    note("layout mux=%d blocks=%d words=%d", mux_idx, s_nblocks, s_total_words);
}

/* ---------------------------------------------------------------- sampling */

/** @return number of blocks that failed this cycle. */
static int sample_cycle(void)
{
    int64_t  t0 = esp_timer_get_time();
    uint8_t *bitmap = &s_sample[12];
    uint16_t *words = (uint16_t *)&s_sample[SAMPLE_HDR_BYTES];
    int      fails = 0, idx = 0;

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

#if STREAM_LIVE_DATA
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

static void stream_sample(uint32_t seq, int fails)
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

    ESP_LOGI(TAG,
             "[#%" PRIu32 " %.2fs] %s/%s | THR:%dmV BRK:%dmV | SPD:%drpm(%.2fkm/h) | "
             "V:%.1fV SOC:%u%% Ib:%.1fA Im:%.1fA | T:%d/%dC | Stat:0x%04X IO:0x%04X FLT:%u (fail=%d)",
             seq, (double)up_us / 1e6,
             locked ? "LOCK" : "UNLK", gear,
             (int16_t)thr, (int16_t)brk,
             (int16_t)spd, road * 0.01f,
             vbus * 0.1f, soc, (int16_t)ibus * 0.1f, (int16_t)imot * 0.1f,
             (int16_t)ctemp, (int16_t)mtemp,
             stat, io, flt, fails);
}
#endif

void app_main(void)
{
    leds_init();

    uint32_t fsize = 0;
    esp_flash_get_size(NULL, &fsize);
    ESP_LOGI(TAG, "detected flash size: %" PRIu32 " MB", fsize >> 20);
    if (fsize < (16u << 20)) {
        ESP_LOGE(TAG, "flash is only %" PRIu32 " MB but the partition table needs 16 MB!", fsize >> 20);
    }

    if (flash_log_init() != ESP_OK) {
        for (;;) {
            gpio_set_level(PIN_LED_RED, 0);
            vTaskDelay(pdMS_TO_TICKS(150));
            gpio_set_level(PIN_LED_RED, 1);
            vTaskDelay(pdMS_TO_TICKS(150));
        }
    }

    boot_rec_t boot = {
        .boot_id        = flash_log_boot_id(),
        .reset_reason   = (uint32_t)esp_reset_reason(),
        .flash_size     = fsize,
        .partition_size = flash_log_partition_size(),
        .period_ms      = SAMPLE_PERIOD_MS,
        .format_version = FW_FORMAT_VERSION,
    };
    flash_log_append(FL_REC_BOOT, &boot, sizeof(boot));

    wc_init();
    tcu_clock_start();

    for (;;) { /* (re)discover controller, then sample until it disappears */
        gpio_set_level(PIN_LED_GREEN, 0);
        int mux = find_controller();
        discover_layout(mux);
        if (s_nblocks == 0) {
            note("controller answered but no readable block - retrying");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        uint32_t cycles = 0, bad_cycles = 0, dead_streak = 0, partial = 0, max_ms = 0;
        int64_t  next = esp_timer_get_time();

        for (;;) {
            int      fails  = sample_cycle();
            uint16_t payload = (uint16_t)(SAMPLE_HDR_BYTES + 2 * s_total_words);

            if (fails >= s_nblocks) {
                bad_cycles++;
                if (++dead_streak >= LOST_AFTER_CYCLES) {
                    note("controller lost after %u dead cycles", (unsigned)dead_streak);
                    break;
                }
            } else {
                dead_streak = 0;
                if (fails) partial++;
                esp_err_t e = flash_log_append(FL_REC_SAMPLE, s_sample, payload);
                if (e != ESP_OK) {
                    gpio_set_level(PIN_LED_RED, (cycles & 1) ? 1 : 0);
                }
#if STREAM_LIVE_DATA
                stream_sample(cycles + 1, fails);
#endif
            }

            uint32_t dur_ms = *(uint32_t *)&s_sample[8] / 1000;
            if (dur_ms > max_ms) max_ms = dur_ms;
            cycles++;
            if ((cycles % 5) == 0) gpio_set_level(PIN_LED_GREEN, (cycles / 5) & 1);
            if ((cycles % STATUS_EVERY_CYCLES) == 0) {
                ESP_LOGI(TAG, "cycles=%" PRIu32 " partial=%" PRIu32 " dead=%" PRIu32 " last=%" PRIu32
                              " ms max=%" PRIu32 " ms | sector %" PRIu32 "/%" PRIu32 " | clock src=%d%s",
                         cycles, partial, bad_cycles, dur_ms, max_ms, flash_log_current_sector(),
                         flash_log_sector_count(), (int)tcu_clock_last_source(),
                         flash_log_is_full() ? " | FLASH FULL" : "");
                max_ms = 0;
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
