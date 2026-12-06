# Air Monitor Station

ESP32-based air quality monitoring station using the ENS160 (VOC, eCO2, AQI) and AHT21 (temperature, humidity) sensors with MQTT publishing.

## Hardware

- **MCU**: ESP32-C3 (or any ESP32 variant with I2C)
- **Sensors**:
  - ENS160 — digital air quality sensor (TVOC, eCO2, AQI-UBA)
  - AHT21 — temperature and humidity sensor
- **Interface**: I2C (GPIO 8 = SDA, GPIO 9 = SCL by default)
- **Connectivity**: WiFi + MQTT over TLS

## Project Structure

```
air-monitor-station/
├── main/
│   └── app_main.c
├── components/
│   ├── ens160/
│   │   ├── ens160.c
│   │   └── include/ens160.h
│   └── aht21/
│       ├── aht21.c
│       └── include/aht21.h
└── test_project/
```

## Current State

**The code in `main/` and `components/` has several bugs and uses the legacy I2C driver.** The `test_project/` directory contains a working reference implementation using the managed components from the ESP Component Registry, which use the modern `i2c_master` API and are actively maintained.


## Building

```bash
# Using ESP-IDF
idf.py set-target esp32c3
idf.py menuconfig    # Configure WiFi, MQTT broker, certificates
idf.py build flash monitor
```

Required `menuconfig` settings:
- **Example Connection Configuration** → WiFi SSID/password
- **MQTT Configuration** → Broker URI, credentials, certificate

## AQI-UBA Scale

| Index | Rating | Meaning |
|-------|--------|---------|
| 1 | Excellent | No objections |
| 2 | Good | No relevant objections |
| 3 | Moderate | Some objections — increase ventilation |
| 4 | Poor | Major objections — intensified ventilation |
| 5 | Unhealthy | Not acceptable — avoid exposure |
