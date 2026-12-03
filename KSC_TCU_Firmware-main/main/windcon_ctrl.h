/**
 * @file windcon_ctrl.h
 * @brief WINDCON EV Motor Controller — Read-Only Modbus ASCII (7E1) Poller
 *        Synced with rs485-unit-test (TCU V2.1, CH3 default + CH1/CH2 auto-scan).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WC_DRIVE_PARK = 0,
    WC_DRIVE_NEUTRAL,
    WC_DRIVE_FORWARD,
    WC_DRIVE_REVERSE,
} windcon_drive_state_t;

typedef struct {
    bool     valid;
    uint32_t sample_count;
    uint8_t  mux_ch;             /* 1, 2, or 3 (default 3: SEL_A=0, SEL_B=1) */

    /* Throttle, Command & Brake */
    int16_t  throttle_mv;        /* 0x1012 */
    float    throttle_pct;
    int16_t  brake_mv;           /* 0x1017 */
    int16_t  speed_ref_rpm;      /* 0x10BD */
    float    speed_ref_pu;       /* 0x1009 */

    /* Speed, Direction & Position */
    int16_t  motor_rpm;          /* 0x10BC */
    float    road_speed_kmh;     /* 0x101C */
    float    odometer_km;        /* 0x101D */
    int32_t  position_pulses;    /* 0x1018 */

    /* Status & Decoded 0x1015 IoInputStatus */
    uint16_t work_mode;          /* 0x1007 */
    uint16_t run_mode;           /* 0x1008 */
    uint16_t work_status;        /* 0x1014 */
    uint16_t io_input_status;    /* 0x1015 */
    uint16_t fault_code;         /* 0x1013 */

    bool     is_locked;          /* Bit 11 (0x0800) */
    bool     is_park_btn;        /* Bits 8..9 (0x0300) */
    bool     is_brake_sw;        /* Bit 2 (0x0004) */
    bool     is_forward_sw;      /* Bit 4 (0x0010) */
    bool     is_reverse_sw;      /* Bit 3 (0x0008) */
    bool     is_neutral;         /* !park && (fwd == rev) */
    uint8_t  gear_bits;          /* Bits 5..6 */
    windcon_drive_state_t drive_state;

    /* Power & Temps */
    float    bus_voltage_v;      /* 0x100D */
    uint16_t battery_soc_pct;    /* 0x100E */
    float    bus_current_a;      /* 0x1051 */
    float    dc_power_w;
    float    motor_current_a;    /* 0x10BE */
    float    phase_u_a;          /* 0x1048 */
    float    phase_v_a;          /* 0x104B */
    float    phase_w_a;          /* 0x104E */
    int16_t  controller_temp_c;  /* 0x1010 */
    int16_t  motor_temp_c;       /* 0x1011 */
} windcon_telemetry_t;

/** Start the background 2 Hz WINDCON RS-485 polling task (CH3 default, checks CH1/CH2). */
void windcon_ctrl_start(void);

/** Thread-safe copy of the latest WINDCON telemetry snapshot. Returns true if valid. */
bool windcon_ctrl_get_latest(windcon_telemetry_t *out);

/** Human-readable gear string: "PARK", "NEUTRAL", "FWD", "REV". */
const char *windcon_drive_state_str(windcon_drive_state_t state);

#ifdef __cplusplus
}
#endif
