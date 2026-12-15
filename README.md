# AAROH — Autonomous Environmental Monitoring Rover

Firmware release **22.5.4** for an ESP32 rover with an embedded web dashboard, manual drive, servo-mounted ultrasonic sensing, and gas and flame alerts.

## Overview

AAROH provides local Wi-Fi control and sensor telemetry for a mobile environmental-monitoring platform. The firmware hosts its dashboard on the ESP32 and supports manual motor control, timed autonomous obstacle avoidance, MQ-2 analog readings, a digital flame alert, and AAROH Lab diagnostics.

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

The firmware assumes the two motor sides are controlled by one L298N dual-channel driver. Confirm motor supply, common ground, sensor voltage compatibility, and the HC-SR04 echo level shifting in the actual build. GPIO 34 and 35 are input-only on the common ESP32 module.

## Servo orientation and obstacle logic

The source calibrates `LEFT_ANGLE` to 175° and `RIGHT_ANGLE` to 5°, so high servo angles represent rover-left and low angles rover-right. The scan labels now follow those constants. Verify this mapping on the assembled rover before autonomous operation; a code comment cannot establish physical mounting orientation.

AUTO uses the intended centre threshold of 40 cm and side threshold of 20 cm. A complete scan gathers up to five readings per side and three at centre. At least three valid readings are needed per side and all three at centre; the median represents clearance. Missing echoes do not count as clear. The scan completes before a route is selected. The selected turn is held for the configured initial 380 ms, then the rover stops and requires three fresh valid centre readings with a median beyond the safety threshold before it resumes forward motion.

Timed turning is only an estimate. There are no wheel encoders or IMU in the inspected source, so this firmware cannot measure an 80° physical turn. Battery state, floor, load, and motor mismatch affect the pivot. Ultrasonic sensing can miss angled, soft, narrow, or low-profile objects; supervise testing and keep the E-stop accessible.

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
- **AUTO:** the firmware owns motor and scanner decisions. When centre is blocked or unknown, it stops and completes a three-zone scan before choosing a safe, sufficiently measured side. It verifies a fresh centre path after each committed timed pivot. If no sufficiently sampled side is safe, it remains stopped and reassesses. A failed post-turn verification makes AUTO avoid repeating that direction when another side is measured safe; after three consecutive failed turn verifications it halts until AUTO is restarted.
- **E-stop:** stops motors and returns control to MANUAL mode.
- **AAROH Lab:** provides servo, LED, buzzer, and ping diagnostics. It cannot take scanner ownership during AUTO.

The dashboard uses the device system font and responsive iOS-inspired cards, with Control/Lab/Settings navigation fixed at the bottom on mobile. Ultrasonic timeout is shown as unknown rather than a clear distance. The dashboard exposes settings for centre safety distance, gas threshold, drive speed, turn speed, radar sweep, manual brake, and buzzer. The firmware default drive speed is 160; the UI can change it at runtime.

## Sensor interpretation and safety

MQ-2 values are raw ADC counts, not calibrated gas concentration or ppm. The gas sensor has a 15-second firmware warm-up, but practical MQ-2 stabilization/calibration may require substantially longer. The flame input is a digital active-low state. The HC-SR04 timeout/invalid echo is unknown distance and must not be interpreted as a clear path. Sensor alerts stop drive commands in firmware; they are not certified fire or gas safety systems.

The source's motor PWM carrier is 20 kHz, PWM resolution is 8 bits, and turn speed defaults to 255. Verify driver and motor thermal behavior on the assembled rover. No power architecture, battery specification, or measured performance was supplied, so none is asserted here.

## Troubleshooting

- **AP not visible:** check ESP32 power, `secrets.h`, serial output, and that the configured password is at least eight characters.
- **Dashboard unavailable:** join the rover AP and open `http://192.168.4.1/`; check the IP printed over serial.
- **Motors do not move:** check L298N enable wiring/jumpers, common ground, motor supply, and E-stop/warning state.
- **Echo readings invalid:** verify trigger/echo wiring, echo level shifting, sensor power, and servo connection. Invalid readings intentionally prevent AUTO from assuming a route is clear.
- **Rover pivots opposite expectation:** confirm physical scanner orientation and motor-side wiring against the table and calibrated angle constants.
- **Gas alert unexpected:** allow warm-up and calibrate threshold for the actual sensor and environment; raw counts are not concentration units.

## Validation status and limitations

The source and dashboard were inspected; no physical rover, serial log, or board connection was available. A source inspection is not a hardware test. Firmware compilation status is recorded in the release notes or delivery report for this copy. No flashing or physical obstacle course result is claimed.

The navigation scan is responsive to HTTP/sensor servicing while waiting, but it uses short blocking waits and `pulseIn()` measurements. Turns are timed open-loop pivots. Validate orientation, timing, braking distance, and scan behavior at low speed in a controlled area.

## Development and contributions

Keep hardware mappings and behavior claims tied to verified source or measurements. Before contributing navigation changes, test both servo orientations, missing echoes, one-side blockage, both-side blockage, and post-turn centre verification. Do not submit credentials or private logs.

## License

No license was present in the supplied project and ownership of all code/assets was not established. This release copy therefore does not declare an open-source license. The project owner should select and add a license after confirming ownership and third-party terms.
