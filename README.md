# AAROH — Autonomous Environmental Monitoring Rover

Firmware release **22.5.4** for an ESP32 rover with an embedded web dashboard, manual drive, servo-mounted ultrasonic sensing, and gas and flame alerts.

## Overview

AAROH provides local Wi-Fi control and sensor telemetry for a mobile environmental-monitoring platform. The firmware hosts its dashboard on the ESP32 and supports manual motor control, sensor-scanned autonomous obstacle avoidance, MQ-2 analog readings, a digital flame alert, and AAROH Lab diagnostics.

The main firmware is `firmware/original_car/original_car.ino`. The dashboard HTML, CSS, and JavaScript are embedded in that sketch. This repository contains no separate dashboard assets or hardware photographs.

## Features present in the source

- ESP32 SoftAP and HTTP dashboard at `192.168.4.1`.
- Manual forward, reverse, left, right, and stop commands, with a 900 ms command watchdog.
- AUTO navigation that stops, scans, chooses a direction, makes a timed pivot, and checks the new centre path before moving forward.
- HC-SR04 readings presented on the dashboard radar.
- MQ-2 ADC reading with warm-up and threshold/hysteresis alerting.
- Active-low digital flame input, warning LED, and buzzer.
- Live settings, telemetry, theme, and AAROH Lab diagnostics.
- Mobile friendly dashboard with a fixed bottom tab bar, persistent E-stop control, scan/path status, and unknown-distance labeling for ultrasonic timeouts.
- E-stop, hazard stop, manual forward interlock (when enabled and a fresh centre reading reports an obstacle), and AUTO ownership of the scanner/navigation.

## Hardware and pin mapping

Pin assignments below are taken from the firmware. The actual assembled wiring and power design were not provided for inspection, so physical wiring and power ratings are not independently verified.

| Function | ESP32 pin | Firmware detail |
|---|---:|---|
| L298N left enable (ENA) | GPIO 25 | LEDC channel 0 |
| L298N right enable (ENB) | GPIO 33 | LEDC channel 1 |
| Left motor direction | GPIO 26, 27 | IN1, IN2 |
| Right motor direction | GPIO 14, 13 | IN3, IN4 |
| SG90 signal | GPIO 19 | 50 Hz; pulse range 550–2350 µs |
| HC-SR04 trigger / echo | GPIO 5 / 18 | Echo voltage must be safe for ESP32 input |
| MQ-2 analog output | GPIO 34 | ADC input |
| Flame digital output | GPIO 35 | Active LOW |
| Warning LED | GPIO 4 | Active HIGH |
| Buzzer | GPIO 23 | Active HIGH |

The firmware assumes the two motor sides are controlled by one L298N dual-channel driver. AUTO holds the servo at 90° for direct forward sensing; the radar sweep setting applies in MANUAL. The specified power layout is motor battery to L298N; buck converter output powers the ESP32 and servo; grounds are common. The converter output voltage and physical wiring must match the installed hardware and were not independently measured. GPIO 34 and 35 are input-only on the common ESP32 module.

## Autonomous obstacle handling

AUTO holds the sensor forward for fresh checks. At or inside the configurable safe distance (default 40 cm), it stops, reverses for 300 ms, then scans right and left at the configured servo extent. Each side uses three pings and requires at least two valid results; timeout is unknown and never counts as clear. It selects a side above the 20 cm side-clear threshold; if both side scans are unknown, it makes a randomized in-place pivot and still requires a fresh valid forward measurement before driving. The turn estimate is randomized from 90°–180°; the sensor does not report turn angle. Turn angle is open-loop timing without wheel-angle feedback and must be checked on the rover. A blocked or unknown verification stops and reassesses after a pause without repeating the failed direction. These timed motor durations are initial open-loop values and require supervised physical calibration.

The navigation uses the established chassis convention that 175° is the left side. Verify this visually in AAROH Lab before relying on AUTO steering. Scan width presets are 90°, 120°, 150°, and 170° (default 170°). Radar display range presets are 50–300 cm (default 200 cm) and do not alter the safety threshold. Radar-range readings beyond the display scale are shown as out of scale, not as a shorter distance. The radar shows separate measured points that fade with age, and hides points beyond the selected display range.

No startup servo or buzzer intro runs. The servo remains available for radar sweep and autonomous scanning; buzzer behavior remains available for warnings and Lab diagnostics. No wheel encoders or IMU provide turn-angle feedback. Ultrasonic sensing can miss angled, soft, narrow, or low-profile objects; supervise testing and keep E-stop accessible.

## Software and dependencies

- Arduino IDE or Arduino CLI
- ESP32 Arduino core **2.0.17** (the sketch uses the core 2.x LEDC API)
- `ESP32Servo` library
- `WiFi.h` and `WebServer.h` from the ESP32 core

## Configure and build

1. Copy `firmware/original_car/secrets.example.h` to `firmware/original_car/secrets.h`.
2. Set a unique Wi-Fi AP name and a private WPA2 password of at least eight characters in `secrets.h`. `secrets.h` is excluded from Git.
3. In Arduino IDE, open `firmware/original_car/original_car.ino`, select the ESP32 Dev Module matching your board, then compile.
4. With Arduino CLI (run from this directory):

   ```sh
   arduino-cli compile --fqbn esp32:esp32:esp32 firmware/original_car
   ```

5. Connect the board and identify the correct serial port. Upload only after a successful compile:

   ```sh
   arduino-cli upload -p PORT --fqbn esp32:esp32:esp32 firmware/original_car
   ```

6. Open Serial Monitor at 115200 baud. The firmware prints the AP name and IP address. Join that AP and browse to `http://192.168.4.1/`.

The local AP credentials are configured in ignored `firmware/original_car/secrets.h` and are not staged for Git. Change them before sharing or deploying the firmware. Do not commit `secrets.h`.

## Operating modes and controls

- **Manual:** use dashboard directional controls. Releasing controls sends stop; the firmware also stops after 900 ms without a renewed drive command. When enabled, the manual centre interlock refuses forward movement if a fresh centre reading is within the configured distance; an invalid reading is not treated as a positive obstacle detection in MANUAL. AUTO fails closed on invalid readings.
- **AUTO:** the firmware owns the motors and holds the scanner forward. A fresh centre reading at or below the configured threshold triggers stop, a 300 ms reverse, right/left multi-sample scan, a 380 ms turn at the configured torque, and fresh forward verification. The default safety threshold is 40 cm; scan width and radar display range are independently configurable. Invalid readings stop motion and never count as clear; a failed direction is excluded from the next reassessment.
- **E-stop:** stops motors and returns control to MANUAL mode.
- **AAROH Lab:** provides servo, LED, buzzer, and ping diagnostics. It cannot take scanner ownership during AUTO.

The dashboard uses the device system font and responsive cards, with Control/Lab/Settings navigation fixed at the bottom on mobile. Ultrasonic timeout is shown as unknown rather than a clear distance. The dashboard exposes safety distance, autonomous scan width, radar display range, gas threshold, drive speed, turn speed, radar sweep, manual brake, and buzzer. Firmware defaults are 210 PWM forward and reverse, and 220 PWM autonomous turning (manual pivots use 200 PWM); the UI forward-speed and turn-speed controls can change the forward and autonomous turn values at runtime. Safe-distance settings have a minimum of 40 cm.

## Sensor interpretation and safety

MQ-2 values are raw ADC counts, not calibrated gas concentration or ppm. The gas sensor has a 15-second firmware warm-up, but practical MQ-2 stabilization/calibration may require substantially longer. The flame input is a digital active-low state. The HC-SR04 timeout/invalid echo is unknown distance and must not be interpreted as a clear path. Sensor alerts stop drive commands in firmware; they are not certified fire or gas safety systems.

The source uses a 20 kHz motor PWM carrier and 8-bit PWM resolution. Forward and turning defaults are 210 and 220 PWM, with a supported maximum of 255. Verify driver and motor thermal behavior on the assembled rover. Exact battery voltage, regulator parts, and measured performance were not supplied, so none is asserted here.

## Troubleshooting

- **AP not visible:** check ESP32 power, `secrets.h`, serial output, and that the configured password is at least eight characters.
- **Dashboard unavailable:** join the rover AP and open `http://192.168.4.1/`; check the IP printed over serial.
- **Motors do not move:** check L298N enable wiring/jumpers, common ground, motor supply, and E-stop/warning state.
- **Echo readings invalid:** verify trigger/echo wiring, echo level shifting, sensor power, and servo connection. AUTO stops on invalid readings and will not treat them as clear.
- **Rover turns the unexpected way:** check motor-side wiring; AUTO uses the calibrated servo orientation to compare left and right scan readings; verify physical direction before using AUTO.
- **Gas alert unexpected:** allow warm-up and calibrate threshold for the actual sensor and environment; raw counts are not concentration units.

## Validation status and limitations

This revision compiled for `esp32:esp32:esp32` with ESP32 core 2.0.17 and was uploaded to an ESP32-D0WD-V3 on `/dev/cu.usbserial-0001`; esptool verified the written image hashes. Embedded dashboard JavaScript passed `node --check`. Physical side orientation, turn duration, sensor timeout behavior, and post-turn resumption must still be checked on the chassis at low speed in a controlled area. Wi-Fi dashboard polling is the AUTO connection heartbeat; losing it stops the rover and returns control to MANUAL.

## Development and contributions

Keep hardware mappings and behavior claims tied to verified source or measurements. Before contributing navigation changes, test clear-path cruise, obstacle stopping, invalid echoes, the selected turn, E-stop interruption, connection loss, and fresh post-turn verification. Do not submit credentials or private logs.

## License

This project is licensed under the MIT License; see [LICENSE](LICENSE). Third-party libraries retain their own licenses and are not relicensed by this project.
