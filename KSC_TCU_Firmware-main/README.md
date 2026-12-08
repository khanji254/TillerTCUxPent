# KSC TCU Gen 2.1 — Kilikawi Tiller Control Unit Firmware

**Platform:** ESP32-S3 · **Framework:** ESP-IDF (PlatformIO) · **HW Revision:** `2.1.0`  
**Cloud Endpoint:** `https://cmzlooiqfotybnriydpk.supabase.co/functions/v1/tcu-relay` → `https://kilikawi-backend-3enm.onrender.com`  
**Transport:** Direct HTTPS TLS 1.2 (2.5 s target / ~4.5 s cellular cadence + 64-slot offline buffer)

---

## 1. Overview

The **KSC TCU Gen 2.1** firmware turns the ESP32-S3 + Quectel EG915N board into a direct-to-cloud telematics gateway and remote immobilizer for Kilikawi electric tillers:

- **Direct HTTPS Provisioning & Telemetry (`main/tcu_http.c`):** Connects via TLS 1.2 (`sslversion=3`, `sni=1`, `ciphersuite=0xFFFF`) through the **Supabase Edge Function relay (`tcu-relay`)** to the Render Node.js backend, with automatic APN rotation (`iot.safaricom.com`, `safaricomiot`, `safaricom`, `internet`, `""`) and cached `AT+QHTTPURL`/PDP state for fast ~4.5 s cellular cycles.
- **64-Slot Circular Offline Ring Buffer:** Stores up to 64 telemetry snapshots (>5 min at 5 s cadence) whenever cellular signal drops and replays them in order with `buffered: true` and `age_s`.
- **6-Axis IMU (`components/lsm6dsox/`):** LSM6DSOX over I2C (`0x6A`/`0x6B`), 208 Hz accel (`±16g`) + 208 Hz gyro (`±2000 dps`), FIFO batching, 1st-order IIR HPF on X/Y/Z, RMS/peak stats, and tap/impact interrupts.
- **WINDCON Controller Integration:** Parses and transmits motor RPM, throttle, controller/motor temperatures, 3-phase currents (`wc_iu`, `wc_iv`, `wc_iw`), `wc_pos`, `wc_sref`, `wc_wmode`, `wc_rmode`, and `wc_mux`.
- **Analog Sensors (`components/trike_sensors/`):** Sub-mV float ADC averaging with `0.98×` INA241 current gain trim, `-0.50 V` pack voltage offset, and NTC Beta equation with open-circuit (`raw >= 4090`) guard.
- **Contactor / Kill Switch (`GPIO21`):** Driven HIGH on line 1 of `app_main()` (always boots ON). Responds to cloud `TRPWR=1` (immobilize / de-assert `GPIO21`) and `TRPWR=2` (restore / assert `GPIO21`) commands piggybacked on `/api/tcu/telemetry` responses, with motion-safe stop debouncing.
- **GPS (`components/Quectel_gps/`):** Continuous NMEA parsing on UART0 with `s_gps_init_busy` + `uart_is_driver_installed()` double-install guard.

---

## 2. Hardware Pinout (`components/board_config/include/board_config.h`)

```
ESP32-S3 (KSC TCU Gen 2.1 — HW Rev 2.1.0)
├── UART0  (GPIO43 TX / GPIO44 RX)  — Quectel EG915N Debug UART (NMEA GPS @ 115200)
├── UART1  (GPIO12 TX / GPIO13 RX)  — RS-485 half-duplex via MC74HC4052ADG MUX @ 115200
├── UART2  (GPIO17 TX / GPIO18 RX)  — Quectel EG915N Main UART (AT / HTTPS @ 115200)
├── I2C0   (GPIO47 SCL / GPIO48 SDA)— LSM6DSOX 6-Axis IMU (100 kHz, INT1 = GPIO7)
├── ADC1
│   ├── CH3 (GPIO4)   — INA241 1.65 V mid-rail bias reference
│   ├── CH4 (GPIO5)   — INA241 shunt current measurement
│   ├── CH5 (GPIO6)   — Motor NTC temperature sensor
│   └── CH7/8 (GPIO8/9) — Load cell A + bias reference
├── ADC2
│   ├── CH3 (GPIO14)  — Traction pack voltage (÷41 resistive divider)
│   └── CH4/5 (GPIO15/16) — Load cell B + bias reference
├── GPIO21            — Tiller Kill Switch / Contactor Gate (Active-HIGH, Boot-ON)
├── GPIO10 / GPIO11   — Quectel RST_N / PWR_KEY
├── GPIO41 / GPIO42   — Quectel RI (in) / DTR (out)
├── GPIO39 / GPIO40   — RS-485 MUX SEL_A / SEL_B
└── GPIO1 / 37 / 36 / 35 — Status LEDs: Red / Green / Blue / Aux
```

---

## 3. Repository Structure

```
KSC_TCU_Firmware-main/
├── main/
│   ├── main.c                  # app_main (GPIO21 boot-ON), task startup & telemetry orchestration
│   ├── tcu_http.c / .h         # Direct HTTPS TLS 1.2 client, auto-provisioning & 64-slot ring buffer
│   └── CMakeLists.txt
├── components/
│   ├── board_config/           # Single source of truth for all Gen 2.1 GPIOs, UARTs & ADC channels
│   ├── lsm6dsox/               # 6-Axis IMU driver (208 Hz Accel+Gyro FIFO, IIR HPF, RMS/peak, impact)
│   ├── trike_sensors/          # Calibrated ADC pack voltage, INA241 shunt current & NTC temperature
│   ├── power_trike_ctrl/       # GPIO21 kill switch, motion-safe stop & modem power recovery
│   ├── Quectel_gps/            # NMEA parser & UART0 double-install protection
│   ├── Quectel_mqtt/           # Shared Quectel AT command mutex & optional MQTT stack
│   ├── factory_test/           # Boot self-test & one-shot PUK-safe SIM PIN unlock
│   ├── bms_monitor_task/       # BMS polling & atomic snapshot API
│   ├── bms_rs485_mux/          # MC74HC4052ADG MUX control
│   ├── rgb_led/                # Status LED indicators
│   ├── tcu_nvs_creds/          # NVS credential storage (tcu_creds namespace)
│   └── version/                # Firmware & hardware version strings
├── platformio.ini              # PlatformIO build configuration (esp32-s3-devkitc-1)
└── sdkconfig.esp32-s3-devkitc-1
```

---

## 4. HTTPS Provisioning & Telemetry Flow (`main/tcu_http.c`)

```
Boot (GPIO21 = HIGH immediately)
 │
 ├── 1. Modem AT init + SIM PIN check + APN rotation (safaricom / internet / iot.safaricom.com / "")
 ├── 2. Load X-Device-Token from NVS (namespace: tcu_creds)
 │       └── If missing or HTTP 401 → POST /api/tcu/provision { deviceName, provisionDeviceKey, provisionDeviceSecret }
 │           → Save returned 32-char hex token to NVS
 └── 3. Every 5 seconds (TCU_HTTP_POST_INTERVAL_MS = 5000):
         ├── Capture voltage, shunt current, NTC temp, 6-axis IMU, GPS & WINDCON snapshot
         ├── POST /api/tcu/telemetry (TLS 1.2 + SNI, header: X-Device-Token)
         │     ├── Success:
         │     │     ├── Parse { ok: true, cmd } → execute TRPWR=1 (OFF) or TRPWR=2 (ON) if queued
         │     │     └── Drain any buffered offline frames (buffered: true, age_s)
         │     └── Failure (dead zone / timeout):
         │           └── Push frame into 64-slot circular RAM ring buffer
```

> **Cellular SIM Compatibility (Safaricom IoT SIM Verified):** Safaricom's roaming IoT SIM (`iot.safaricom.com`, `+CREG: 0,5`) blocks direct TCP `443` to Render (`216.24.57.16`) but allows `*.supabase.co:443`. Routing `/api/tcu/provision` and `/api/tcu/telemetry` through the free **Supabase Edge Function (`tcu-relay`)** enables 100% live streaming and kill-switch control on **both** Safaricom IoT SIMs and standard Safaricom SIMs at \$0/month.

---

## 5. Build, Flash & Monitor

```powershell
# Build with PlatformIO
C:\pio\penv\Scripts\platformio.exe run -d KSC_TCU_Firmware-main

# Flash over USB-CDC (adjust COM port as needed)
C:\pio\penv\Scripts\platformio.exe run -d KSC_TCU_Firmware-main -t upload --upload-port COM25

# Monitor serial logs
C:\pio\penv\Scripts\platformio.exe device monitor --port COM25 --baud 115200
```

- **Target URL override:** `TCU_HTTP_BASE_URL` in [`main/tcu_http.h`](main/tcu_http.h) (defaults to `https://cmzlooiqfotybnriydpk.supabase.co/functions/v1/tcu-relay`).
- **Telemetry cadence:** `TCU_HTTP_POST_INTERVAL_MS` in [`main/tcu_http.h`](main/tcu_http.h) (defaults to `2500` ms).
