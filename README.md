# EV-BMS-ESP32-BLYNK-ANALYTICS

4-cell EV Battery Management System (BMS) on ESP32 (ESP-IDF / FreeRTOS) simulated in Wokwi and integrated with Blynk.Console (`TMPL33DXOhXTB`, `V0`–`V11`).

## Hardware Mapping
- **Cells (4x ADC1):** GPIO 34, GPIO 35, GPIO 32, GPIO 33
- **Relay:** GPIO 19 (`ON` in NORMAL/DEGRADED, `OFF` in FAILSAFE/SHUTDOWN)
- **Button:** GPIO 18 (active-LOW)
- **I2C LCD (0x27):** SDA = GPIO 21, SCL = GPIO 22

## Tasks (1–6)
1. Cell & pack telemetry (`SoC`, imbalance, adaptive thresholds)
2. Safety limits, relay control & ADC anomaly checks
3. Flicker-free I2C LCD engine
4. Deterministic 4-state FSM & recovery logic
5. Non-blocking Wi-Fi SM & 32-slot FIFO offline queue
6. Enterprise Blynk Analytics & Decision Dashboard (`V0`–`V11`)

## Notes
- Replace `BLYNK_AUTH_TOKEN` before running on hardware/Wokwi.
- `EV_BMS_Final_Project_Report.docx`, `wokwi links.docx`, and `Dashboard link.docx` are included in this repository.
