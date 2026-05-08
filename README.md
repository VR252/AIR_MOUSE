# ESP32 BLE Air Mouse

An ESP32-based **Bluetooth Low Energy (BLE) HID Air Mouse** that uses an accelerometer to control mouse movement on a connected host (Windows, macOS, Linux, Android, iOS). The device advertises as a standard BLE HID mouse and translates real-time motion data into cursor movement.

This project is built on **ESP-IDF** and leverages Espressif’s BLE HID Device Profile.

---

## Features

- BLE HID Mouse (plug-and-play on most OSes)
- Real-time cursor movement using an accelerometer
- Secure BLE pairing (bonding + encryption)
- Automatic advertising and reconnection
- Low-latency FreeRTOS task-based design
- Compatible with Windows, macOS, Linux, Android, and iOS

---

## How It Works

1. The ESP32 initializes BLE in **HID Device mode**
2. The device advertises as **`AIR_MOUSE`**
3. Upon pairing, the host recognizes it as a standard mouse
4. Accelerometer motion is sampled periodically
5. Motion data is converted into HID mouse reports
6. Cursor movement is sent over BLE using HID reports

---

## Hardware Requirements

- ESP32 (BLE-capable variant)
- 3-axis accelerometer (e.g., MPU6050, LIS3DH, etc.)
- I²C or SPI wiring (depending on accelerometer)
- USB cable for flashing and power

---

## Software Requirements

- ESP-IDF (recommended: v4.x or v5.x)
- Git
- Python (for ESP-IDF tools)
- Supported OS for flashing (Windows, Linux, macOS)

---

## Project Structure
