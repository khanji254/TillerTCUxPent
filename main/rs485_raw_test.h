/**
 * @file rs485_raw_test.h
 * @brief KSC TCU V2.1 — WINDCON Read-Only 2 Hz Live Dynamic Telemetry Stream
 *
 * Pure read-only Modbus ASCII (Function 0x03) telemetry poller over RS-485:
 *   - Auto-locks onto the WINDCON controller on MUX CH3 (SEL_A=0, SEL_B=1).
 *   - Auto-loads throttle calibration (0x1039 Acc Min, 0x1038 Acc Max).
 *   - Streams isolated dynamic operator/machine telemetry at 2 Hz (500 ms):
 *       Throttle (mV & %), Speed Ref (rpm & pu), Brake (mV),
 *       Motor Speed (rpm), Road Speed (km/h), Direction, Odometer, Position,
 *       Bus Voltage, Battery SOC, Bus Current & DC Power, Motor & Phase Currents,
 *       Controller & Motor Temperatures, Modes/Status, IO Inputs (Lock/Fwd/Rev), Faults.
 */

#ifndef RS485_RAW_TEST_H_
#define RS485_RAW_TEST_H_

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Default MUX channel selection:
 *   0 = Auto-lock (starts on CH3: SEL_A=0, SEL_B=1 where controller is connected)
 *   1 = Force CH1 (SEL_A=0, SEL_B=0)
 *   2 = Force CH2 (SEL_A=1, SEL_B=0)
 *   3 = Force CH3 (SEL_A=0, SEL_B=1)
 */
#ifndef RS485_TEST_FIXED_MUX_CH
#define RS485_TEST_FIXED_MUX_CH  0
#endif

/**
 * @brief Serial framing selection:
 *   1 = 7E1 (7 data bits, Even parity, 1 stop bit) — standard Modbus ASCII
 *   0 = 8N1 (8 data bits, No parity, 1 stop bit)
 */
#ifndef RS485_TEST_USE_7E1_FRAMING
#define RS485_TEST_USE_7E1_FRAMING  1
#endif

/**
 * @brief Decoded drive selector state from 0x1015 IoInputStatus
 *        (matches WINDCON Servo Assistant ElectricCarPlugin::setInStatus).
 */
typedef enum {
    WINDCON_DRIVE_PARK = 0,    /**< Bit 8 (0x0100) or Bit 9 (0x0200) active (P / Park button) */
    WINDCON_DRIVE_NEUTRAL,     /**< Not Park, and neither (or both) FWD/REV switches active   */
    WINDCON_DRIVE_FORWARD,     /**< Bit 4 (0x0010) active                                     */
    WINDCON_DRIVE_REVERSE,     /**< Bit 3 (0x0008) active                                     */
} windcon_drive_state_t;

/**
 * @brief Live dynamic snapshot of the WINDCON motor controller.
 */
typedef struct {
    /* Throttle, Command & Brake */
    int16_t  throttle_mv;        /**< 0x1012 AnalogInputVolt (mV)              */
    float    throttle_pct;       /**< Computed 0.0 - 100.0% from Min/Max mV    */
    int16_t  brake_mv;           /**< 0x1017 BrakeInputVolt (mV)               */
    int16_t  speed_ref_rpm;      /**< 0x10BD Speed Ref (rpm)                   */
    float    speed_ref_pu;       /**< 0x1009 SpeedRef_PU (Q13 per-unit)        */
    float    current_ref_a;      /**< 0x10BF Current Ref (A)                   */

    /* Speed, Direction & Position */
    int16_t  motor_rpm;          /**< 0x10BC Speed feedback (rpm)              */
    float    road_speed_kmh;     /**< 0x101C Road speed (km/h, scale 0.01)     */
    float    odometer_km;        /**< 0x101D ODD (km, scale 0.1)               */
    int32_t  position_pulses;    /**< 0x1018 PositionFdb (Pulses, Int32)       */
    uint16_t reverse_dir;        /**< 0x1029 Reverse Dir (0=FWD, 1=REV)        */

    /* Modes, Switches & Status */
    uint16_t work_mode;          /**< 0x1007 WorkMode                          */
    uint16_t run_mode;           /**< 0x1008 RunMode                           */
    uint16_t speed_ref_mode;     /**< 0x1076 Speed Ref Mode                    */
    uint16_t work_status;        /**< 0x1014 WorkStatus                        */
    uint16_t io_input_status;    /**< 0x1015 IoInputStatus bitmask             */
    uint16_t io_output_status;   /**< 0x1016 IoOutputStatus                    */
    uint16_t fault_code;         /**< 0x1013 FaultCode (0 = Normal)            */

    /* Decoded 0x1015 IoInputStatus Flags */
    bool     is_locked;          /**< Bit 11 (0x0800): System Lock active      */
    bool     is_park_btn;        /**< Bits 8..9 (0x0300): Park / P-button      */
    bool     is_brake_sw;        /**< Bit 2 (0x0004): Brake switch active      */
    bool     is_forward_sw;      /**< Bit 4 (0x0010): Forward switch active    */
    bool     is_reverse_sw;      /**< Bit 3 (0x0008): Reverse switch active    */
    bool     is_neutral;         /**< Neither FWD nor REV (and not Park)       */
    uint8_t  gear_bits;          /**< Bits 5..6 ((io >> 5) & 0x03) speed gear  */
    windcon_drive_state_t drive_state; /**< Decoded P / N / FWD / REV state   */

    /* Voltage, Current, Power & SOC */
    float    bus_voltage_v;      /**< 0x100D Bus voltage (V, scale 0.1)        */
    uint16_t battery_soc_pct;    /**< 0x100E Battery SOC (%)                   */
    float    bus_current_a;      /**< 0x1051 Bus current (A, scale 0.1)        */
    float    dc_power_w;         /**< Computed Bus V * Bus I (W)               */
    float    motor_current_a;    /**< 0x10BE Current feedback (A, scale 0.1)   */
    float    phase_u_a;          /**< 0x1048 IU (A, scale 0.1)                 */
    float    phase_v_a;          /**< 0x104B IV (A, scale 0.1)                 */
    float    phase_w_a;          /**< 0x104E IW (A, scale 0.1)                 */

    /* Temperatures */
    int16_t  controller_temp_c;  /**< 0x1010 Driver temp (C)                   */
    int16_t  motor_temp_c;       /**< 0x1011 Motor temp (C)                    */
} windcon_live_telemetry_t;

/**
 * @brief Start the read-only 2 Hz WINDCON dynamic telemetry stream.
 *        Does not return.
 */
void rs485_raw_test_run(void);

#ifdef __cplusplus
}
#endif

#endif /* RS485_RAW_TEST_H_ */
