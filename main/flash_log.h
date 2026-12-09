/**
 * @file flash_log.h
 * @brief Plain-CSV logger on wear-leveled FATFS ("datalog" partition) + thread-safe live telemetry snapshot.
 */
#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    FL_REC_BOOT   = 1,
    FL_REC_TIME   = 2,
    FL_REC_LAYOUT = 3,
    FL_REC_SAMPLE = 4,
    FL_REC_NOTE   = 5,
} fl_rec_type_t;

typedef struct {
    bool     controller_connected;
    char     mux_label[24];
    int      nblocks;
    int      total_words;
    uint32_t seq;
    int      fails;
    uint64_t uptime_us;

    /* Decoded WINDCON telemetry */
    float    vbus_v;
    uint16_t soc_pct;
    int16_t  ctemp_c;
    int16_t  mtemp_c;
    int16_t  thr_mv;
    int16_t  brk_mv;
    int16_t  spd_rpm;
    float    road_kmh;
    float    ibus_a;
    float    imot_a;
    uint16_t stat;
    uint16_t io;
    uint16_t flt;
    bool     locked;
    char     gear[8];
} fl_live_data_t;

typedef struct {
    bool     has_time;
    uint8_t  source;
    uint8_t  nsat;
    char     utc_str[32];
    double   lat;
    double   lon;
} fl_time_info_t;

esp_err_t   flash_log_init(void);
esp_err_t   flash_log_append(uint8_t type, const void *payload, uint16_t len);

void        flash_log_update_live(const fl_live_data_t *live);
void        flash_log_get_live(fl_live_data_t *out);
void        flash_log_get_time_info(uint64_t now_uptime_us, fl_time_info_t *out);
void        flash_log_get_storage(uint64_t *file_bytes, uint64_t *free_bytes,
                                  uint64_t *total_bytes, uint32_t *samples,
                                  uint32_t *boot_id);

esp_err_t   flash_log_download_begin(uint64_t *file_bytes_out);
void        flash_log_download_end(void);
const char *flash_log_csv_path(void);

esp_err_t   flash_log_clear(void);
uint32_t    flash_log_boot_id(void);
bool        flash_log_is_downloading(void);
