/**
 * @file flash_log.c
 * @brief Raw circular log in the "datalog" partition (see flash_log.h).
 */
#include "flash_log.h"

#include "esp_log.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <inttypes.h>
#include <string.h>

#define TAG "FLASH_LOG"

#define SEC_MAGIC       0x474C4457u   /* bytes 'W','D','L','G' */
#define SEC_CHECK_XOR   0xC3A55A3Cu
#define REC_MAGIC       0xA55Au
#define SEC_HDR_SIZE    16u
#define REC_HDR_SIZE    8u
#define DATALOG_SUBTYPE ((esp_partition_subtype_t)0x40)

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t seq;
    uint32_t boot_id;
    uint32_t check;
} sec_hdr_t;

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t  type;
    uint8_t  flags;
    uint16_t len;
    uint16_t crc;
} rec_hdr_t;

static const esp_partition_t *s_part;
static SemaphoreHandle_t      s_mutex;
static uint32_t s_nsec;
static uint32_t s_used_sectors;
static uint32_t s_cur_sec;
static uint32_t s_cur_off;
static uint32_t s_seq;
static uint32_t s_boot_id;
static bool     s_have_data;
static bool     s_open;
static bool     s_full;
static uint8_t  s_buf[REC_HDR_SIZE + FL_MAX_PAYLOAD];

static uint16_t crc16_update(uint16_t crc, const uint8_t *d, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static bool sec_hdr_valid(const sec_hdr_t *h)
{
    return h->magic == SEC_MAGIC &&
           h->check == (h->magic ^ h->seq ^ h->boot_id ^ SEC_CHECK_XOR);
}

esp_err_t flash_log_init(void)
{
    s_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, DATALOG_SUBTYPE, "datalog");
    if (!s_part) {
        ESP_LOGE(TAG, "partition 'datalog' not found - flash the custom partition table!");
        return ESP_ERR_NOT_FOUND;
    }
    s_mutex = xSemaphoreCreateMutex();
    s_nsec  = s_part->size / FL_SECTOR_SIZE;

    uint32_t max_seq = 0, max_boot = 0, max_sec = 0, highest_valid_idx = 0, valid = 0;
    for (uint32_t i = 0; i < s_nsec; i++) {
        sec_hdr_t h;
        if (esp_partition_read(s_part, (size_t)i * FL_SECTOR_SIZE, &h, sizeof(h)) != ESP_OK) {
            continue;
        }
        if (!sec_hdr_valid(&h)) {
            continue;
        }
        valid++;
        highest_valid_idx = i;
        if (h.boot_id > max_boot) max_boot = h.boot_id;
        if (h.seq > max_seq) {
            max_seq = h.seq;
            max_sec = i;
        }
    }

    s_have_data    = (valid > 0);
    s_used_sectors = (valid > 0) ? (highest_valid_idx + 1) : 0;
    s_seq          = max_seq;
    /* Never overwrite existing sectors on boot unless partition genuinely wrapped */
    s_cur_sec      = (valid > 0 && valid < s_nsec) ? highest_valid_idx : max_sec;
    s_boot_id      = max_boot + 1;
    s_open         = false;
    s_full         = false;

    ESP_LOGI(TAG, "partition 0x%06" PRIx32 " + %" PRIu32 " B = %" PRIu32 " sectors | used=%" PRIu32
                  " | newest seq=%" PRIu32 " @ sector %" PRIu32 " | this boot_id=%" PRIu32,
             (uint32_t)s_part->address, (uint32_t)s_part->size, s_nsec, s_used_sectors,
             max_seq, s_cur_sec, s_boot_id);
    return ESP_OK;
}

static bool open_next_sector(void)
{
    uint32_t next = s_have_data ? (s_cur_sec + 1) : 0;
    if (next >= s_nsec) {
#if FL_RING_MODE
        next = 0;
#else
        s_full = true;
        ESP_LOGE(TAG, "datalog partition FULL - logging stopped");
        return false;
#endif
    }

    esp_err_t err = esp_partition_erase_range(s_part, (size_t)next * FL_SECTOR_SIZE, FL_SECTOR_SIZE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "erase sector %" PRIu32 " failed: %s", next, esp_err_to_name(err));
        return false;
    }

    sec_hdr_t h = {
        .magic   = SEC_MAGIC,
        .seq     = s_seq + 1,
        .boot_id = s_boot_id,
    };
    h.check = h.magic ^ h.seq ^ h.boot_id ^ SEC_CHECK_XOR;
    err = esp_partition_write(s_part, (size_t)next * FL_SECTOR_SIZE, &h, sizeof(h));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "sector header write failed: %s", esp_err_to_name(err));
        return false;
    }

    s_seq++;
    s_cur_sec   = next;
    s_cur_off   = SEC_HDR_SIZE;
    s_have_data = true;
    s_open      = true;
    if (next + 1 > s_used_sectors) {
        s_used_sectors = next + 1;
    }
    return true;
}

esp_err_t flash_log_append(uint8_t type, const void *payload, uint16_t len)
{
    if (!s_part || len > FL_MAX_PAYLOAD) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_full) {
        return ESP_ERR_NO_MEM;
    }

    const uint32_t total = REC_HDR_SIZE + len;
    rec_hdr_t hdr = {
        .magic = REC_MAGIC,
        .type  = type,
        .flags = 0,
        .len   = len,
        .crc   = 0,
    };
    uint16_t crc = crc16_update(0xFFFF, (const uint8_t *)&hdr.type, 4); /* type,flags,len */
    crc = crc16_update(crc, (const uint8_t *)payload, len);
    hdr.crc = crc;

    xSemaphoreTake(s_mutex, portMAX_DELAY);

    esp_err_t err = ESP_OK;
    if (!s_open || (s_cur_off + total) > FL_SECTOR_SIZE) {
        if (!open_next_sector()) {
            xSemaphoreGive(s_mutex);
            return s_full ? ESP_ERR_NO_MEM : ESP_FAIL;
        }
    }

    memcpy(s_buf, &hdr, REC_HDR_SIZE);
    memcpy(s_buf + REC_HDR_SIZE, payload, len);
    err = esp_partition_write(s_part, (size_t)s_cur_sec * FL_SECTOR_SIZE + s_cur_off, s_buf, total);
    if (err == ESP_OK) {
        s_cur_off += total;
    } else {
        ESP_LOGE(TAG, "write failed: %s", esp_err_to_name(err));
        s_open = false; /* abandon this sector, start a fresh one next time */
    }

    xSemaphoreGive(s_mutex);
    return err;
}

esp_err_t flash_log_erase_used(void)
{
    if (!s_part) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    uint32_t to_erase = s_used_sectors;
    esp_err_t err = ESP_OK;
    if (to_erase > 0) {
        size_t bytes = (size_t)to_erase * FL_SECTOR_SIZE;
        ESP_LOGW(TAG, "Erasing ONLY %" PRIu32 " used sectors (%u bytes)...", to_erase, (unsigned)bytes);
        err = esp_partition_erase_range(s_part, 0, bytes);
    }
    if (err == ESP_OK) {
        s_used_sectors = 0;
        s_cur_sec      = 0;
        s_cur_off      = 0;
        s_seq          = 0;
        s_have_data    = false;
        s_open         = false;
        s_full         = false;
        s_boot_id++;
    }
    xSemaphoreGive(s_mutex);
    return err;
}

esp_err_t flash_log_read_sector(uint32_t sector_idx, void *out_buf, size_t len)
{
    if (!s_part || !out_buf || sector_idx >= s_nsec || len > FL_SECTOR_SIZE) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    esp_err_t err = esp_partition_read(s_part, (size_t)sector_idx * FL_SECTOR_SIZE, out_buf, len);
    xSemaphoreGive(s_mutex);
    return err;
}

uint32_t flash_log_boot_id(void)           { return s_boot_id; }
uint32_t flash_log_partition_size(void)    { return s_part ? (uint32_t)s_part->size : 0; }
uint32_t flash_log_sector_count(void)      { return s_nsec; }
uint32_t flash_log_used_sectors(void)      { return s_used_sectors; }
uint32_t flash_log_current_sector(void)    { return s_cur_sec; }
bool     flash_log_is_full(void)           { return s_full; }
