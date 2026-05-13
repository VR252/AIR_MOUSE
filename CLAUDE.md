# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build & Flash Commands

Requires ESP-IDF environment (`IDF_PATH` set, toolchain on `PATH`).

```bash
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
idf.py menuconfig
idf.py fullclean
```

## Architecture

ESP32 BLE HID air mouse. MPU6050 accelerometer data → BLE HID mouse reports sent to a connected host.

**`components/Accelerometer/`** — I²C driver for the MPU6050. Provides both relative (delta) and absolute position outputs. The active mode is selected by which function is called in `main`.

**`main/`** — BLE HID stack:
- `hid_device_le_prf.c` + `hidd_le_prf_int.h`: GATT service and HID report descriptors
- `esp_hidd_prf_api.c/.h`: public API for sending HID reports
- `hid_dev.c/.h`: low-level report builders (mouse, keyboard, consumer)
- `main.c`: app entry point — initializes NVS + BLE, registers callbacks, runs the polling task that reads the accelerometer and sends mouse reports
