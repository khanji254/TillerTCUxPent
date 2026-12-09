/**
 * @file flash_log.h
 * @brief Tiny raw circular log in the "datalog" flash partition.
 *
 * Layout: partition = N sectors of 4096 B.
 *   Sector header (16 B): magic 'WDLG', seq (u32), boot_id (u32), check (u32)
 *   then packed records: { magic 0xA55A, type u8, flags u8, len u16, crc16 } + payload.
 * Erased flash (0xFF) marks the end of a sector's records. A fresh sector is
 * started on every boot, so a torn write can only damage the tail of one sector.
 */
#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

#define FL_SECTOR_SIZE   4096
#define FL_MAX_PAYLOAD   1100

/** Overwrite oldest data when the partition is full (1) or stop logging (0). */
#ifndef FL_RING_MODE
#define FL_RING_MODE     1
#endif

typedef enum {
    FL_REC_BOOT   = 1,  /**< boot_id, reset reason, flash size, period            */
    FL_REC_TIME   = 2,  /**< epoch_ms <-> uptime_us anchor + source + lat/lon     */
    FL_REC_LAYOUT = 3,  /**< list of {addr,count} blocks used by the SAMPLE rows  */
    FL_REC_SAMPLE = 4,  /**< raw register words                                    */
    FL_REC_NOTE   = 5,  /**< ASCII text event                                      */
} fl_rec_type_t;

esp_err_t flash_log_init(void);
esp_err_t flash_log_append(uint8_t type, const void *payload, uint16_t len);
/** Erase ONLY the written sectors (0..used_sectors-1) and reset to sector 0. */
esp_err_t flash_log_erase_used(void);
/** Thread-safe read of a single 4096-byte sector (or prefix) for Wi-Fi AP download. */
esp_err_t flash_log_read_sector(uint32_t sector_idx, void *out_buf, size_t len);

uint32_t flash_log_boot_id(void);
uint32_t flash_log_partition_size(void);
uint32_t flash_log_sector_count(void);
uint32_t flash_log_used_sectors(void);
uint32_t flash_log_current_sector(void);
bool     flash_log_is_full(void);
