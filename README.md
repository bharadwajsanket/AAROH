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

The firmware assumes the two motor sides are controlled by one L298N dual-channel driver. AUTO holds the servo at 90° for direct forward sensing; the radar sweep setting applies in MANUAL. The project owner reports a separate 18650 battery for the ESP32 and an existing motor battery arrangement. Use an appropriate regulated supply for the ESP32, share GND between ESP32 and L298N, and provide suitable regulated power to the servo and sensors. Do not connect raw cell voltage to an ESP32 input that is not rated for it. Exact regulator and battery wiring were not supplied for independent verification. GPIO 34 and 35 are input-only on the common ESP32 module.

## Autonomous obstacle handling

AUTO uses a fixed left pivot. While driving, it holds the ultrasonic sensor forward at 90° and takes a fresh centre reading every 100 ms. At or below the 40 cm safety threshold it stops, pivots left at 220 PWM for an initial 950 ms, stops, and takes a new forward reading. If that reading is valid and above 40 cm, it resumes at 210 PWM. If the path is blocked or the reading is invalid, it stays stopped until a valid clear reading is obtained. The one-shot latch prevents the same event from rapidly retriggering another pivot. AUTO does not use the servo angle as rover-turn feedback.

The 950 ms pivot is an initial timed estimate, not a measured 180° turn. There are no wheel encoders or IMU, so physical rotation depends on battery state, floor, load, and motor mismatch. Calibrate the duration on the assembled rover before unsupervised use. Ultrasonic sensing can miss angled, soft, narrow, or low-profile objects; supervise testing and keep the E-stop accessible.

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
- **AUTO:** the firmware owns the motors and holds the scanner forward. A fresh centre reading at or below 40 cm triggers one fixed left pivot at 220 PWM for 950 ms. It stops and checks the forward path with a fresh reading before resuming at 210 PWM. Invalid readings stop motion and never count as clear. If a post-turn path is still blocked, it stays stopped and waits for a valid clear reading instead of repeating the turn.
- **E-stop:** stops motors and returns control to MANUAL mode.
- **AAROH Lab:** provides servo, LED, buzzer, and ping diagnostics. It cannot take scanner ownership during AUTO.

The dashboard uses the device system font and responsive cards, with Control/Lab/Settings navigation fixed at the bottom on mobile. Ultrasonic timeout is shown as unknown rather than a clear distance. The dashboard exposes settings for centre safety distance, gas threshold, drive speed, turn speed, radar sweep, manual brake, and buzzer. Firmware defaults are 210 PWM forward, 160 PWM reverse, and 220 PWM turning; the UI forward-speed and turn-speed controls can change those respective values at runtime. Safe-distance settings have a minimum of 40 cm.

## Sensor interpretation and safety

MQ-2 values are raw ADC counts, not calibrated gas concentration or ppm. The gas sensor has a 15-second firmware warm-up, but practical MQ-2 stabilization/calibration may require substantially longer. The flame input is a digital active-low state. The HC-SR04 timeout/invalid echo is unknown distance and must not be interpreted as a clear path. Sensor alerts stop drive commands in firmware; they are not certified fire or gas safety systems.

The source uses a 20 kHz motor PWM carrier and 8-bit PWM resolution. Forward and turning defaults are 210 and 220 PWM, with a supported maximum of 255. Verify driver and motor thermal behavior on the assembled rover. Exact battery voltage, regulator parts, and measured performance were not supplied, so none is asserted here.

## Troubleshooting

- **AP not visible:** check ESP32 power, `secrets.h`, serial output, and that the configured password is at least eight characters.
- **Dashboard unavailable:** join the rover AP and open `http://192.168.4.1/`; check the IP printed over serial.
- **Motors do not move:** check L298N enable wiring/jumpers, common ground, motor supply, and E-stop/warning state.
- **Echo readings invalid:** verify trigger/echo wiring, echo level shifting, sensor power, and servo connection. AUTO stops on invalid readings and will not treat them as clear.
- **Rover turns the unexpected way:** check motor-side wiring; AUTO uses a fixed left motor pivot and keeps the scanner at centre.
- **Gas alert unexpected:** allow warm-up and calibrate threshold for the actual sensor and environment; raw counts are not concentration units.

## Validation status and limitations

The final firmware compiled for `esp32:esp32:esp32` with ESP32 core 2.0.17 and was flashed to an ESP32-D0WD-V3 on `/dev/cu.usbserial-0001`; esptool verified the written image. JavaScript syntax and responsive layout were checked at 360, 390, 430, 768, and 1280 px; those layouts had no horizontal overflow and the REV/STOP controls stayed above the bottom navigation.

These checks do not measure physical rover behavior. The fixed 950 ms pivot remains open-loop and its actual angle has not been measured on the chassis. Before demonstration, verify turn duration, stop distance, E-stop interruption, sensor timeout behavior, and post-turn resumption at low speed in a controlled area. Wi-Fi dashboard polling is used as the AUTO connection heartbeat; losing it stops the rover and returns control to MANUAL.

## Development and contributions

Keep hardware mappings and behavior claims tied to verified source or measurements. Before contributing navigation changes, test clear-path cruise, obstacle stopping, invalid echoes, the fixed pivot, E-stop interruption, connection loss, and fresh post-turn verification. Do not submit credentials or private logs.

## License

This project is licensed under the MIT License; see [LICENSE](LICENSE). Third-party libraries retain their own licenses and are not relicensed by this project.
