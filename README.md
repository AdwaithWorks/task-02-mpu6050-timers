# Task 02: Timers and Non-Blocking Code

## What It Does
- Uses an ESP32 hardware timer interrupt every **50 ms** to set a flag without calling `delay()` in `loop()`.
- Runs two tasks at different rates:
  - **Every 100 ms (2 ticks):** Reads tilt from the MPU6050 and turns the LED on when `|tilt| >= 25.0 deg`.
  - **Every 1000 ms (20 ticks):** Prints tick count, read count, tilt angle, and LED state to the Serial Monitor.

## Why Non-Blocking Timer Code Matters
- `delay()` stops the loop and lets timing drift when other code runs.
- A hardware timer keeps periodic ticks steady and lets fast sensor/LED updates run without waiting on slower Serial prints.

## Wiring Connections
- MPU6050 `VCC` -> ESP32 `3V3`
- MPU6050 `GND` -> ESP32 `GND`
- MPU6050 `SDA` -> ESP32 `GPIO 21`
- MPU6050 `SCL` -> ESP32 `GPIO 22`
- LED (with resistor) -> ESP32 `GPIO 18` and `GND`
