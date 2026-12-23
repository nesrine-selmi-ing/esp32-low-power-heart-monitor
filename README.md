# ESP32 Low-Power Heart-Rate Monitor

A portable heart-rate and SpO2 monitor built around an ESP32 D1 Mini and a MAX30102 optical sensor. It shows the readings on an OLED screen and sounds a buzzer when they leave the normal range.

Second-year project (PFA), Mechatronics Engineering, ENICarthage, 2025-2026.
**Design and development:** Nesrine Selmi. **Project report:** Nesrine Selmi and Khadija Azzaz. **Supervisor:** Mr. Ferid Harabi.

> Educational prototype. Not a medical device.

<p>
  <img src="images/13d43d1c-afd6-4f17-91ec-928f574aa7af.jpg" height="320" alt="Prototype worn on the wrist, showing BPM and SpO2">
  <img src="images/6688d724-2e83-4bf6-8ac0-873e852e1c76%201.jpg" height="320" alt="Prototype with its strap, on the workbench">
</p>

*The prototype, running the original firmware.*

## Status

This firmware was rewritten from the project report, with AI assistance. It compiles for the ESP32 (Arduino core 2.0.17) and its signal processing passes the PC tests in `test/`. **It has not been run on the prototype yet.** The prototype results below were obtained with the original firmware.

## How it works

```
MAX30102 (red + IR, 100 Hz, I2C)
   -> finger detection (threshold 30,000 with hysteresis)
   -> high-pass + 5-point moving average
   -> peak detection on a 5 s window (threshold at 55 % of the amplitude)
   -> BPM = 60 / mean peak interval, kept if within 40-150
   -> median of 5 + outlier rejection + exponential smoothing
   -> OLED display, buzzer after 3 abnormal readings in a row
```

- **Alarm:** below 50 BPM, above 120 BPM, or SpO2 below 90 %.
- **SpO2:** algorithm shipped with the SparkFun library, fed at 25 Hz.
- **Display:** the frame is sent one row at a time, so that I2C traffic to the screen does not make the sensor buffer overflow.

## Wiring

| Component | Pin | ESP32 |
|---|---|---|
| MAX30102 (0x57) | VIN / GND | 3V3 / GND |
| | SDA / SCL | GPIO21 / GPIO22 |
| OLED 1.3" SH1106 (0x3C) | VCC / GND | 3V3 / GND |
| | SDA / SCL | GPIO21 / GPIO22 |
| Active buzzer | + | GPIO13 |
| MT3608 (set to 5 V first) | VOUT+ | Vin |
| Wake button (optional) | to GND | GPIO33 |

Power chain: 300 mAh Li-Po -> TP4056 (USB-C charging) -> MT3608 boost -> ESP32 Vin.

## Deep Sleep

Off by default, because it needs the wake button. Once the button is wired, set `ENABLE_DEEP_SLEEP` to `1`: the device then sleeps after 15 s without a finger and wakes when the button is pressed.

## Build

1. Arduino IDE with the *esp32* boards package (Espressif), board **WEMOS D1 MINI ESP32**.
2. Libraries: **U8g2** and **SparkFun MAX3010x Pulse and Proximity Sensor Library**.
3. Open `esp32-low-power-heart-monitor/esp32-low-power-heart-monitor.ino` and upload. Serial monitor: 115200 baud.

PC tests, without any hardware:

```
g++ -std=c++17 -Wall -o test_ppg test/test_ppg.cpp && ./test_ppg
```

## Prototype results (from the project report)

| Test | Result |
|---|---|
| Heart rate against a smartwatch, 5 subjects at rest | within ±3 BPM |
| Stabilisation after placing the finger | about 4 to 6 s |
| Finger detection (raw IR) | about 1,122 without, 127,202 with |

## Known limits

- Sensitive to movement and to finger pressure.
- Heart rates outside 40-150 BPM are treated as artefacts, so they show no value and trigger no alarm.
- Battery life has been estimated but not measured.
