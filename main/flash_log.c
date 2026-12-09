/**
 * @file flash_log.c
 * @brief Plain-CSV logger on wear-leveled FATFS ("datalog" partition) with safe HTTP download & instant clear.
 */
#include "flash_log.h"

#include "esp_log.h"
#include "esp_random.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define TAG      "FLASH_LOG"
#define MOUNT_PT "/logs"
#define CSV_PATH "/logs/datalog.csv"

typedef struct __attribute__((packed)) {
    uint64_t epoch_ms;
    uint64_t uptime_us;
    uint8_t  source;
    uint8_t  nsat;
    uint16_t reserved;
    int32_t  lat_e5;
    int32_t  lon_e5;
} time_rec_t;

typedef struct __attribute__((packed)) {
    uint16_t addr;
    uint16_t count;
} block_t;

static wl_handle_t       s_wl = WL_INVALID_HANDLE;
static SemaphoreHandle_t s_mutex;
static SemaphoreHandle_t s_live_mutex;
static FILE             *s_fp;
static volatile bool     s_downloading;

static uint32_t s_boot_id;
static uint32_t s_samples;
static bool     s_header_written;

/* Time anchor from tcu_clock.c */
static bool     s_has_time;
static uint8_t  s_time_src;
static uint8_t  s_nsat;
static uint64_t s_anchor_epoch_ms;
static uint64_t s_anchor_uptime_us;
static double   s_lat;
static double   s_lon;

/* Register layout discovered by main.c */
static uint16_t s_nblocks;
static block_t  s_blocks[128];

/* Live telemetry snapshot for Web AP */
static fl_live_data_t s_live;

static bool file_is_nonempty(const char *path)
{
    struct stat st;
    return (stat(path, &st) == 0 && st.st_size > 0);
}

static esp_err_t open_csv_locked(bool truncate)
{
    if (s_fp) {
        fflush(s_fp);
        fsync(fileno(s_fp));
        fclose(s_fp);
        s_fp = NULL;
    }
    if (truncate) {
        unlink(CSV_PATH);
    }
    s_fp = fopen(CSV_PATH, truncate ? "w" : "a");
    if (!s_fp) {
        ESP_LOGE(TAG, "failed to open %s", CSV_PATH);
        return ESP_FAIL;
    }
    setvbuf(s_fp, NULL, _IOFBF, 4096);
    s_header_written = !truncate && file_is_nonempty(CSV_PATH);
    return ESP_OK;
}

static void format_utc_locked(uint64_t up_us, char *out, size_t sz)
{
    if (!s_has_time) {
        out[0] = '\0';
        return;
    }
    int64_t  delta_ms = ((int64_t)up_us - (int64_t)s_anchor_uptime_us) / 1000;
    uint64_t est_ms   = (uint64_t)((int64_t)s_anchor_epoch_ms + delta_ms);
    time_t   sec      = (time_t)(est_ms / 1000ULL);
    unsigned ms       = (unsigned)(est_ms % 1000ULL);
    struct tm tm_utc;
    gmtime_r(&sec, &tm_utc);
    snprintf(out, sz, "%04d-%02d-%02dT%02d:%02d:%02d.%03uZ",
             tm_utc.tm_year + 1900, tm_utc.tm_mon + 1, tm_utc.tm_mday,
             tm_utc.tm_hour, tm_utc.tm_min, tm_utc.tm_sec, ms);
}

static void write_csv_header_locked(void)
{
    if (!s_fp || s_header_written || s_nblocks == 0) return;

    fprintf(s_fp, "boot_id,uptime_ms,utc_time,lat,lon,read_dur_us");
    for (uint16_t b = 0; b < s_nblocks; b++) {
        for (uint16_t k = 0; k < s_blocks[b].count; k++) {
            fprintf(s_fp, ",0x%04X", (unsigned)(s_blocks[b].addr + k));
        }
    }
    fputc('\n', s_fp);
    fflush(s_fp);
    fsync(fileno(s_fp));
    s_header_written = true;
}

esp_err_t flash_log_init(void)
{
    s_mutex      = xSemaphoreCreateMutex();
    s_live_mutex = xSemaphoreCreateMutex();
    memset(&s_live, 0, sizeof(s_live));
    strncpy(s_live.gear, "N/A", sizeof(s_live.gear) - 1);
    strncpy(s_live.mux_label, "Searching...", sizeof(s_live.mux_label) - 1);

    const esp_vfs_fat_mount_config_t cfg = {
        .max_files              = 4,
        .format_if_mount_failed = true,
        .allocation_unit_size   = CONFIG_WL_SECTOR_SIZE,
    };
    esp_err_t err = esp_vfs_fat_spiflash_mount_rw_wl(MOUNT_PT, "datalog", &cfg, &s_wl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "FATFS mount failed (%s) - verify partitions.csv has subtype 'fat'", esp_err_to_name(err));
        return err;
    }

    s_boot_id = (uint32_t)(esp_random() & 0xFFFFu);
    if (s_boot_id == 0) s_boot_id = 1;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    err = open_csv_locked(false);
    xSemaphoreGive(s_mutex);

    if (err == ESP_OK) {
        uint64_t fbytes = 0, free_b = 0, total_b = 0;
        uint32_t samp = 0, bid = 0;
        flash_log_get_storage(&fbytes, &free_b, &total_b, &samp, &bid);
        ESP_LOGI(TAG, "FATFS mounted | datalog.csv = %" PRIu64 " bytes | free = %" PRIu64 " KB / %" PRIu64 " KB | boot_id = %" PRIu32,
                 fbytes, free_b / 1024, total_b / 1024, bid);
    }
    return err;
}

esp_err_t flash_log_append(uint8_t type, const void *payload, uint16_t len)
{
    if (!s_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_mutex, portMAX_DELAY);

    if (type == FL_REC_TIME && len >= sizeof(time_rec_t)) {
        const time_rec_t *t = (const time_rec_t *)payload;
        s_anchor_epoch_ms   = t->epoch_ms;
        s_anchor_uptime_us  = t->uptime_us;
        s_lat               = t->lat_e5 / 1e5;
        s_lon               = t->lon_e5 / 1e5;
        s_time_src          = t->source;
        s_nsat              = t->nsat;
        s_has_time          = true;
    } else if (type == FL_REC_LAYOUT && len >= 4) {
        const uint8_t *p = (const uint8_t *)payload;
        uint16_t nb = (uint16_t)(p[2] | ((uint16_t)p[3] << 8));
        if (nb > 128) nb = 128;
        s_nblocks = nb;
        memcpy(s_blocks, p + 4, nb * sizeof(block_t));
        if (!s_downloading) {
            write_csv_header_locked();
        }
    } else if (type == FL_REC_SAMPLE && !s_downloading && s_fp && s_nblocks > 0 && len >= 28) {
        if (!s_header_written) {
            write_csv_header_locked();
        }

        uint64_t up_us  = 0;
        uint32_t dur_us = 0;
        memcpy(&up_us, payload, 8);
        memcpy(&dur_us, (const uint8_t *)payload + 8, 4);
        const uint8_t  *bitmap = (const uint8_t *)payload + 12;
        const uint16_t *words  = (const uint16_t *)((const uint8_t *)payload + 28);

        char utc[32];
        format_utc_locked(up_us, utc, sizeof(utc));

        if (s_has_time) {
            fprintf(s_fp, "%" PRIu32 ",%.1f,%s,%.5f,%.5f,%" PRIu32,
                    s_boot_id, up_us / 1000.0, utc, s_lat, s_lon, dur_us);
        } else {
            fprintf(s_fp, "%" PRIu32 ",%.1f,,,,%" PRIu32,
                    s_boot_id, up_us / 1000.0, dur_us);
        }

        int w_idx = 0;
        for (uint16_t b = 0; b < s_nblocks; b++) {
            bool failed = ((bitmap[b / 8] >> (b % 8)) & 1u) != 0;
            for (uint16_t k = 0; k < s_blocks[b].count; k++) {
                if (failed) {
                    fputc(',', s_fp);
                } else {
                    fprintf(s_fp, ",%u", (unsigned)words[w_idx + k]);
                }
            }
            w_idx += s_blocks[b].count;
        }
        fputc('\n', s_fp);

        s_samples++;
        if ((s_samples % 10) == 0) {
            fflush(s_fp);
            fsync(fileno(s_fp));
        }
    }

    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

void flash_log_update_live(const fl_live_data_t *live)
{
    if (!s_live_mutex || !live) return;
    xSemaphoreTake(s_live_mutex, portMAX_DELAY);
    s_live = *live;
    xSemaphoreGive(s_live_mutex);
}

void flash_log_get_live(fl_live_data_t *out)
{
    if (!s_live_mutex || !out) return;
    xSemaphoreTake(s_live_mutex, portMAX_DELAY);
    *out = s_live;
    xSemaphoreGive(s_live_mutex);
}

void flash_log_get_time_info(uint64_t now_uptime_us, fl_time_info_t *out)
{
    if (!s_mutex || !out) return;
    memset(out, 0, sizeof(*out));
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    out->has_time = s_has_time;
    out->source   = s_time_src;
    out->nsat     = s_nsat;
    out->lat      = s_lat;
    out->lon      = s_lon;
    format_utc_locked(now_uptime_us, out->utc_str, sizeof(out->utc_str));
    xSemaphoreGive(s_mutex);
}

void flash_log_get_storage(uint64_t *file_bytes, uint64_t *free_bytes,
                           uint64_t *total_bytes, uint32_t *samples,
                           uint32_t *boot_id)
{
    struct stat st = {0};
    uint64_t total_b = 0, free_b = 0;

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    stat(CSV_PATH, &st);
    esp_vfs_fat_info(MOUNT_PT, &total_b, &free_b);
    if (file_bytes)  *file_bytes  = (st.st_size > 0) ? (uint64_t)st.st_size : 0;
    if (free_bytes)  *free_bytes  = free_b;
    if (total_bytes) *total_bytes = total_b;
    if (samples)     *samples     = s_samples;
    if (boot_id)     *boot_id     = s_boot_id;
    xSemaphoreGive(s_mutex);
}

esp_err_t flash_log_download_begin(uint64_t *file_bytes_out)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (s_downloading) {
        xSemaphoreGive(s_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    if (s_fp) {
        fflush(s_fp);
        fsync(fileno(s_fp));
        fclose(s_fp);
        s_fp = NULL;
    }
    s_downloading = true;

    struct stat st = {0};
    if (file_bytes_out) {
        *file_bytes_out = (stat(CSV_PATH, &st) == 0 && st.st_size > 0) ? (uint64_t)st.st_size : 0;
    }
    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

void flash_log_download_end(void)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    open_csv_locked(false);
    s_downloading = false;
    xSemaphoreGive(s_mutex);
}

const char *flash_log_csv_path(void)
{
    return CSV_PATH;
}

esp_err_t flash_log_clear(void)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (s_downloading) {
        xSemaphoreGive(s_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    s_samples = 0;
    esp_err_t err = open_csv_locked(true);
    if (err == ESP_OK && s_nblocks > 0) {
        write_csv_header_locked();
    }
    xSemaphoreGive(s_mutex);

    ESP_LOGW(TAG, "datalog.csv erased and ready for new test");
    return err;
}

uint32_t flash_log_boot_id(void)        { return s_boot_id; }
bool     flash_log_is_downloading(void) { return s_downloading; }
