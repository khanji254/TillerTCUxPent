/**
 * @file windcon_motor.h
 * @brief WINDCON Motor Controller Modbus ASCII Driver for KSC TCU V2.1
 *
 * Polls live telemetry from the WINDCON motor controller over the shared
 * RS-485 half-duplex UART (BOARD_RS485_UART_NUM) via the repurposed 3rd
 * MC74HC4052ADG mux channel (A=0, B=1, MOTOR_CTRL_CHANNEL).
 *
 * Protocol summary (from windcon_live_poll.py):
 *   - Transport : RS-485 half-duplex @ 115200 baud, 7E1 (parity configurable)
 *   - Framing   : Modbus ASCII, ':' + uppercase hex + '\r\n'
 *   - Checksum  : Standard Modbus ASCII LRC = (0x100 - (sum & 0xFF)) & 0xFF
 *   - Function  : 0x03 (Read Holding Registers), signed 16-bit big-endian
 */

#ifndef WINDCON_MOTOR_H_
#define WINDCON_MOTOR_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "driver/uart.h"
#include "esp_err.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * CONFIGURATION DEFAULTS (overridable via Kconfig or compile-time defines)
 * ========================================================================= */

#ifndef WINDCON_UART_PARITY
#if defined(CONFIG_WINDCON_PARITY_NONE)
#define WINDCON_UART_PARITY UART_PARITY_DISABLE
#elif defined(CONFIG_WINDCON_PARITY_ODD)
#define WINDCON_UART_PARITY UART_PARITY_ODD
#else
#define WINDCON_UART_PARITY UART_PARITY_EVEN
#endif
#endif

#ifndef WINDCON_STATION_ADDR
#ifdef CONFIG_WINDCON_STATION_ADDR
#define WINDCON_STATION_ADDR ((uint8_t)CONFIG_WINDCON_STATION_ADDR)
#else
#define WINDCON_STATION_ADDR 0x01U
#endif
#endif

#ifndef WINDCON_READ_TIMEOUT_MS
#ifdef CONFIG_WINDCON_READ_TIMEOUT_MS
#define WINDCON_READ_TIMEOUT_MS ((uint32_t)CONFIG_WINDCON_READ_TIMEOUT_MS)
#else
#define WINDCON_READ_TIMEOUT_MS 200U
#endif
#endif

#ifndef WINDCON_STALE_TIMEOUT_MS
#ifdef CONFIG_WINDCON_STALE_TIMEOUT_MS
#define WINDCON_STALE_TIMEOUT_MS ((int64_t)CONFIG_WINDCON_STALE_TIMEOUT_MS)
#else
#define WINDCON_STALE_TIMEOUT_MS 10000LL
#endif
#endif

/* =========================================================================
 * MODBUS ASCII PROTOCOL CONSTANTS & REGISTER MAP
 * ========================================================================= */

#define WINDCON_FUNC_READ_HOLDING     0x03U
#define WINDCON_MODBUS_EXCEPTION_BIT  0x80U

#define WINDCON_ASCII_REQ_FRAME_LEN   17U  /* ':' + 14 hex chars + "\r\n" */
#define WINDCON_MAX_READ_QTY          16U
#define WINDCON_MAX_RAW_FRAME_BYTES   (3U + (WINDCON_MAX_READ_QTY * 2U) + 1U)
#define WINDCON_ASCII_MAX_FRAME_LEN   (1U + (WINDCON_MAX_RAW_FRAME_BYTES * 2U) + 2U)

/* Register addresses (WINDCON .Paramx table) */
#define WINDCON_REG_DRIVER_TEMP       0x1010U  /**< Driver temp (°C, scale 1.0)      */
#define WINDCON_REG_MOTOR_TEMP        0x1011U  /**< Motor temp (°C, scale 1.0)       */
#define WINDCON_REG_SPEED_FEEDBACK    0x10BCU  /**< Speed feedback (rpm, scale 1.0)  */
#define WINDCON_REG_CURRENT_FEEDBACK  0x10BEU  /**< Current feedback (A, scale 1.0)  */
#define WINDCON_REG_BUS_VOLTAGE       0x100DU  /**< Bus voltage (V, scale 1.0)       */
#define WINDCON_REG_BATTERY_SOC       0x100EU  /**< Battery SOC (%, scale 1.0)       */
#define WINDCON_REG_BUS_CURRENT       0x1051U  /**< Bus current (A, scale 1.0)       */
#define WINDCON_REG_ROAD_SPEED        0x101CU  /**< Road speed (km/h, scale 0.01)    */

/* =========================================================================
 * TELEMETRY SNAPSHOT TYPES
 * ========================================================================= */

/** Per-register validity bitmask flags */
typedef enum {
    WINDCON_VALID_DRIVER_TEMP      = (1U << 0),
    WINDCON_VALID_MOTOR_TEMP       = (1U << 1),
    WINDCON_VALID_SPEED_FEEDBACK   = (1U << 2),
    WINDCON_VALID_CURRENT_FEEDBACK = (1U << 3),
    WINDCON_VALID_BUS_VOLTAGE      = (1U << 4),
    WINDCON_VALID_BATTERY_SOC      = (1U << 5),
    WINDCON_VALID_BUS_CURRENT      = (1U << 6),
    WINDCON_VALID_ROAD_SPEED       = (1U << 7),
    WINDCON_VALID_ALL              = 0xFFU,
} windcon_valid_bit_t;

/** Cached WINDCON motor controller telemetry snapshot */
typedef struct {
    bool     online;              /**< True if controller responded in latest poll */
    uint8_t  valid_mask;          /**< Bitmask of windcon_valid_bit_t flags        */
    int64_t  last_update_ms;      /**< Timestamp (ms since boot) of last valid read */
    uint32_t poll_count;          /**< Total poll cycles attempted                 */
    uint32_t ok_count;            /**< Poll cycles with at least 1 valid register  */
    uint32_t timeout_count;       /**< Cumulative register read timeouts           */
    uint32_t lrc_error_count;     /**< Cumulative LRC validation failures          */
    uint32_t exception_count;     /**< Cumulative Modbus exception responses       */

    float    driver_temp_c;       /**< 0x1010: Driver temperature (°C)             */
    float    motor_temp_c;        /**< 0x1011: Motor temperature (°C)              */
    float    speed_rpm;           /**< 0x10BC: Speed feedback (rpm)                */
    float    current_feedback_a;  /**< 0x10BE: Current feedback (A)                */
    float    bus_voltage_v;       /**< 0x100D: Bus voltage (V)                     */
    float    battery_soc_pct;     /**< 0x100E: Battery SOC (%)                     */
    float    bus_current_a;       /**< 0x1051: Bus current (A)                     */
    float    road_speed_kmh;      /**< 0x101C: Road speed (km/h)                   */
} windcon_telemetry_t;

/* =========================================================================
 * MODBUS ASCII FRAMING & PARSING HELPERS
 * ========================================================================= */

/**
 * @brief Compute standard Modbus ASCII LRC over raw payload bytes.
 *
 * Formula: (0x100 - (sum(data) & 0xFF)) & 0xFF.
 *
 * @param[in] data  Input byte buffer.
 * @param[in] len   Number of bytes.
 * @return 8-bit Longitudinal Redundancy Check value.
 */
uint8_t windcon_modbus_lrc(const uint8_t *data, size_t len);

/**
 * @brief Build a Modbus ASCII Function 0x03 Read Holding Registers frame.
 *
 * Produces ':' + uppercase hex [station, 0x03, reg_hi, reg_lo, qty_hi, qty_lo, LRC] + "\r\n".
 *
 * @param[in]  station       Modbus slave/station address.
 * @param[in]  reg_addr      Starting register address.
 * @param[in]  qty           Number of 16-bit registers to read.
 * @param[out] out_buf       Destination buffer (minimum 18 bytes including NUL).
 * @param[in]  out_buf_size  Size of out_buf in bytes.
 * @return Number of frame bytes written (excluding NUL), or -1 on error.
 */
int windcon_modbus_build_read_frame(uint8_t station,
                                    uint16_t reg_addr,
                                    uint16_t qty,
                                    char *out_buf,
                                    size_t out_buf_size);

/**
 * @brief Parse and strictly validate a Modbus ASCII Function 0x03 response frame.
 *
 * Validates start delimiter ':', CRLF termination, even hex length, bounds,
 * hex character validity, LRC checksum, station address, function code (or
 * Modbus exception func | 0x80), and byte count. Decodes register words as
 * signed 16-bit big-endian integers (int16_t).
 *
 * @param[in]  frame               Raw ASCII frame buffer.
 * @param[in]  frame_len           Length of frame in bytes.
 * @param[in]  expected_station    Expected slave station address.
 * @param[in]  expected_qty        Expected register count (1..WINDCON_MAX_READ_QTY).
 * @param[out] out_values          Array of at least expected_qty int16_t values.
 * @param[out] out_exception_code  Optional; populated with Modbus exception code
 *                                 when ESP_ERR_NOT_SUPPORTED is returned.
 * @return
 *   - ESP_OK on valid data response
 *   - ESP_ERR_NOT_SUPPORTED on valid Modbus exception response (func | 0x80)
 *   - ESP_ERR_INVALID_CRC on LRC mismatch
 *   - ESP_ERR_INVALID_ARG / ESP_ERR_INVALID_SIZE / ESP_ERR_INVALID_RESPONSE on framing/protocol errors
 */
esp_err_t windcon_modbus_parse_read_response(const char *frame,
                                             size_t frame_len,
                                             uint8_t expected_station,
                                             uint16_t expected_qty,
                                             int16_t *out_values,
                                             uint8_t *out_exception_code);

/* =========================================================================
 * DRIVER & THREAD-SAFE CACHE API
 * ========================================================================= */

/**
 * @brief Initialise the WINDCON motor controller driver and telemetry cache.
 *
 * Creates the internal telemetry cache mutex. Safe to call multiple times.
 * Note: bms_rs485_mux_init() and BOARD_RS485_UART_NUM driver installation
 * must be completed before calling windcon_motor_poll() or
 * windcon_motor_read_register().
 *
 * @return ESP_OK on success, ESP_ERR_NO_MEM if mutex allocation fails.
 */
esp_err_t windcon_motor_init(void);

/**
 * @brief Read a single 16-bit signed register from the WINDCON controller.
 *
 * Acquires the shared RS-485 bus lock, switches MUX to MOTOR_CTRL_CHANNEL,
 * reconfigures UART to 7x1 (default 7E1), executes the Modbus ASCII transaction,
 * and always restores 8N1 and disables the MUX before releasing the lock.
 *
 * @param[in]  reg_addr            Register address to read.
 * @param[out] out_raw             Decoded signed 16-bit register value.
 * @param[out] out_exception_code  Optional Modbus exception code if returned.
 * @return ESP_OK on success, or ESP-IDF error code.
 */
esp_err_t windcon_motor_read_register(uint16_t reg_addr,
                                      int16_t *out_raw,
                                      uint8_t *out_exception_code);

/**
 * @brief Poll all 8 WINDCON telemetry registers and update the thread-safe cache.
 *
 * Acquires the shared RS-485 bus lock once for the sweep, switches MUX to
 * MOTOR_CTRL_CHANNEL, switches UART to 7x1, reads all 8 registers, applies
 * scale factors, and always restores 8N1 + MUX idle before releasing the lock.
 *
 * @param[out] out_telemetry  Optional copy of the updated telemetry snapshot.
 * @return ESP_OK if at least one register was read successfully,
 *         ESP_ERR_TIMEOUT if bus lock or all register reads timed out,
 *         or other ESP_ERR_* on driver error.
 */
esp_err_t windcon_motor_poll(windcon_telemetry_t *out_telemetry);

/**
 * @brief Retrieve the latest cached WINDCON telemetry in a thread-safe manner.
 *
 * @param[out] out_telemetry  Destination struct to populate.
 * @param[out] out_is_fresh   Optional; true if controller is online and age
 *                            is within WINDCON_STALE_TIMEOUT_MS.
 * @return true if the controller has produced valid telemetry at least once,
 *         false if no valid telemetry has ever been cached.
 */
bool windcon_motor_get_telemetry(windcon_telemetry_t *out_telemetry,
                                 bool *out_is_fresh);

#ifdef __cplusplus
}
#endif

#endif /* WINDCON_MOTOR_H_ */

