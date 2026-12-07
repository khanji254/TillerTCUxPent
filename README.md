# TillerTCUxPent — Kilikawi Electric Tiller TCU Gen 2.1

Firmware repository for the **Songa Mobility Kilikawi Electric Tiller Control Unit (KSC TCU Gen 2.1)** running on **ESP32-S3 + Quectel EG915N LTE Modem**.

> **Active Firmware Directory:** [`KSC_TCU_Firmware-main/`](KSC_TCU_Firmware-main/README.md)  
> **Companion Cloud Dashboard Repo:** `https://github.com/Nyaigoti/kilikawi-smart-dashboard` (branch `Glenn's-Cut`)  
> **Live Dashboard URL:** `https://kilikawi-backend-3enm.onrender.com`

---

## Key Features (Gen 2.1)

- **Direct Cloud HTTPS Telemetry (TLS 1.2 + SNI):** Streams 5-second live telemetry directly to the Render backend (`/api/tcu/telemetry`) with automatic NVS-backed self-provisioning (`/api/tcu/provision`) — zero ThingsBoard dependency.
- **64-Slot Offline Ring Buffer:** Caches >5 minutes of 5-second telemetry frames during cellular dead zones and replays them chronologically (`buffered: true`, `age_s`) when connectivity returns.
- **LSM6DSOX 6-Axis IMU:** 208 Hz accelerometer (`±16g`, 1st-order IIR HPF) + 208 Hz gyroscope (`±2000 dps`) FIFO batching, RMS/peak vibration metrics, and impact/rock-strike detection.
- **WINDCON Motor Controller Telemetry:** Captures speed/RPM, throttle, 3-phase currents (`Iu`, `Iv`, `Iw`), controller/motor temperatures, position, speed reference, and work/run mode.
- **Fail-Safe Boot-ON Kill Switch (`GPIO21`):** Immediately asserts `GPIO21` HIGH on `app_main()` entry so the tiller powers on reliably, while supporting password-gated remote immobilization (`TRPWR=1` OFF / `TRPWR=2` ON) with motion-safe stop debouncing.
- **Calibrated Analog Sensing & GPS:** Sub-mV float ADC oversampling (`0.98×` current gain trim, `-0.50 V` voltage offset, NTC Beta equation with open-circuit guard) and continuous Quectel NMEA GPS on UART0.

---

## Quick Build & Flash (PlatformIO)

```powershell
# Build firmware
C:\pio\penv\Scripts\platformio.exe run -d KSC_TCU_Firmware-main

# Flash to ESP32-S3 (replace COM25 with your board's port)
C:\pio\penv\Scripts\platformio.exe run -d KSC_TCU_Firmware-main -t upload --upload-port COM25

# Serial monitor
C:\pio\penv\Scripts\platformio.exe device monitor --port COM25 --baud 115200
```

See [`KSC_TCU_Firmware-main/README.md`](KSC_TCU_Firmware-main/README.md) for the full pinout, component architecture, HTTPS provisioning flow, and cellular APN details.
