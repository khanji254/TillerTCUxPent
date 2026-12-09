/**
 * @file tcu_ap.h
 * @brief Wi-Fi Access Point ("Kilikawi-TCU-Logger") + HTTP Live Control & Modbus R/W UI.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool     controller_online;
    uint32_t sample_seq;
    float    vbus_v;
    uint16_t soc_pct;
    float    ibus_a;
    float    imot_a;
    float    iu_a;
    float    iv_a;
    float    iw_a;
    int16_t  rpm;
    int16_t  sref_rpm;
    float    kmh;
    int16_t  thr_mv;
    int16_t  brk_mv;
    int16_t  ctemp_c;
    int16_t  mtemp_c;
    uint16_t work_status;
    uint16_t fault_code;
    uint16_t io_status;
    float    odo_km;
    uint16_t failed_blocks;
} tcu_live_state_t;

/** Start the Wi-Fi SoftAP (192.168.4.1) and embedded HTTP server. */
void tcu_ap_start(void);

/** Push latest interpreted controller sample for live AP streaming. */
void tcu_ap_update_live(const tcu_live_state_t *st);

/** Push latest full raw register snapshot (0x1000..0x10DA) for /api/regs. */
void tcu_ap_update_raw_regs(uint16_t base_addr, const uint16_t *words,
                            const uint8_t *valid_mask, uint16_t count, uint32_t seq);

/** Returns true when flash logging is active (false when paused from AP UI). */
bool tcu_ap_is_logging_enabled(void);

/** Returns true if a flash erase was requested via AP (main loop re-writes boot+layout). */
bool tcu_ap_consume_reinit_flag(void);
