
/*
=========================================================
       GAS LEAK LOCALIZATION AND ALERT ROVER
                  ESP32 DEVKIT V1
              ESP32 ARDUINO CORE 2.0.17
=========================================================

FEATURES:
1. MQ-2 Gas Detection
2. Flame Detection
3. Ultrasonic Obstacle Detection
4. SG90 Servo Scanning
5. L298N Dual Motor Control
6. Smooth Motor Acceleration / Deceleration
7. Differential Steering
8. Automatic Obstacle Avoidance
9. Automatic Reverse When Blocked
10. Buzzer + LED Warning
11. WiFi Web Dashboard
12. Manual and Automatic Modes

MOTOR CONNECTION ASSUMPTION:
Motor A = Left two motors in parallel
Motor B = Right two motors in parallel

L298N:
Remove ENA and ENB jumpers.
ESP32 CORE: 2.0.17
=========================================================
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>

// =======================================================
// 1. WIFI CONFIGURATION
// =======================================================

#include "secrets.h" // Copy secrets.example.h to secrets.h and set local AP credentials.
const char* WIFI_SSID = AAROH_WIFI_SSID;
const char* WIFI_PASSWORD = AAROH_WIFI_PASSWORD;

WebServer server(80);

// =======================================================
// 2. PIN CONFIGURATION
// =======================================================

// MQ-2
#define MQ2_PIN 34

// Flame sensor
#define FLAME_PIN 35

// Ultrasonic
#define TRIG_PIN 5
#define ECHO_PIN 18

// Servo
#define SERVO_PIN 19

// Buzzer and LED
#define BUZZER_PIN 23
#define LED_PIN 4

// L298N
#define ENA 25
#define ENB 33

#define IN1 26
#define IN2 27

#define IN3 14
#define IN4 13

// =======================================================
// 3. PWM CONFIGURATION (MAX TORQUE & SILENT FREQUENCY)
// ESP32 CORE 2.0.17
// =======================================================

#define MOTOR_CHANNEL_A 0
#define MOTOR_CHANNEL_B 1

// 20 kHz eliminates the audible 1 kHz motor/driver "beeping"
#define MOTOR_PWM_FREQ 20000
#define MOTOR_PWM_RESOLUTION 8

// Balanced speed: enough torque to move rover weight without brownout
// Defaults: forward 210 PWM, reverse 160 PWM, turn 220 PWM (8-bit max 255).
int MAX_SPEED = 210;
int REVERSE_SPEED = 210; // Match forward torque so all geared motors can break away in reverse.
int TURN_SPEED = 220;

// Responsive ramping
const int RAMP_STEP = 60;
const int RAMP_INTERVAL = 10;

// Motor calibration
// Adjust after testing if necessary.

const int LEFT_TRIM = 0;
const int RIGHT_TRIM = 0;

// =======================================================
// 4. SENSOR CONFIGURATION
// =======================================================

int GAS_THRESHOLD = 1800;

const int GAS_CLEAR_LEVEL = 1650;

#define FLAME_ACTIVE LOW

float SAFE_DISTANCE = 40;
const float SIDE_SAFE_DISTANCE = 20.0;
const unsigned long MEAS_STALE_MS = 2500;
const unsigned long AUTO_REVERSE_MS = 300;
const float AUTO_TURN_MS_PER_DEG = 5.28f; // Approx. from the old 950 ms / 180 degree estimate.
const unsigned long AUTO_VERIFY_SETTLE_MS = 150;
// Give the phone dashboard time to recover during servo scans and busy Wi-Fi
// bursts. A real disconnected client still stops the rover promptly.
const unsigned long AUTO_LINK_TIMEOUT_MS = 5000;
const int MANUAL_TURN_SPEED = 200;
const char* const AAROH_VERSION = "22.5.4";

bool radarSweepEnabled = true;
bool manualSafetyStop = true;
bool buzzerEnabled = true;

// Calibrated 170-degree safe SG90 range (5 deg margin from 0/180 mechanical stops)
const int LEFT_ANGLE = 175;
const int CENTER_ANGLE = 90;
const int RIGHT_ANGLE = 5;
const int SERVO_MIN_US = 550;
const int SERVO_MAX_US = 2350;

const unsigned long GAS_WARMUP = 15000;

// =======================================================
// 5. GLOBAL VARIABLES
// =======================================================

Servo scanner;

int gasValue = 0;
int gasRawValue = 0;
int flameValue = HIGH;
unsigned long lastEchoMicros = 0;
bool echoTimeout = true;

struct ObstacleDecision {
  bool centerBlocked;
  bool valid;
};

float leftDistance = -1;
float centerDistance = -1;
float rightDistance = -1;
unsigned long leftMeasMs = 0;
unsigned long centerMeasMs = 0;
unsigned long rightMeasMs = 0;
bool leftValid = false;
bool centerValid = false;
bool rightValid = false;
bool autoUTurnConsumed = false;
// 0=not calibrated, 1=175 degrees faces left, 2=175 degrees faces right.
// Established chassis convention: 175 degrees is the left side.

int scanRange = 170;
int radarRange = 200;
int failedTurnDirection = 0;
int lastAutoTurnAngle = 0;
unsigned long lastFailedTurnMs = 0;
unsigned long lastDashboardContact = 0;
float currentDistance = 400.0;
int currentServoAngle = CENTER_ANGLE;
int lastMeasuredAngle = CENTER_ANGLE;
const char* lastServoCmdLabel = "INIT";
int sweepDir = 1;
unsigned long lastSweepTime = 0;

bool gasWarning = false;
bool flameWarning = false;
bool systemWarning = false;

bool automaticMode = false;

String robotStatus = "INITIALIZING";
String warningStatus = "NORMAL";
String lastDirection = "STOP";

unsigned long startupTime = 0;
unsigned long lastSensorRead = 0;
unsigned long lastNavCheck = 0;
unsigned long lastAlarmTime = 0;
unsigned long lastManualCmdTime = 0;

int gasHighCount = 0;
int gasLowCount = 0;
int flameHighCount = 0;

bool buzzerState = false;
// Lab / Diagnostics State (RAM-only, zero flash storage)
bool labActive = false;
int labServoMode = 0; // 0=idle, 1=center, 2=left, 3=right, 4=sweep
int labServoTarget = CENTER_ANGLE;
int labServoSweepDir = 1;
unsigned long labServoStepTime = 0;
int labLedMode = 0; // 0=off, 1=on, 2=blink
unsigned long labLedEndTime = 0;
unsigned long labLedToggleTime = 0;
bool labLedState = false;
int labBuzzerMode = 0; // 0=off, 1=beep, 2=repeat
unsigned long labBuzzerEndTime = 0;
unsigned long labBuzzerToggleTime = 0;
bool labBuzzerPinState = false;

// =======================================================
// 6. MOTOR VARIABLES
// =======================================================

// Signed motor speed:
// Positive = Forward
// Negative = Backward
// Zero = Stop

int currentLeft = 0;
int currentRight = 0;

int targetLeft = 0;
int targetRight = 0;

bool isMoving = false;
bool isTurning = false;

unsigned long lastRampTime = 0;

// =======================================================
// 7. MOTOR INITIALIZATION
// =======================================================

void initializeMotors() {

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  ledcSetup(
    MOTOR_CHANNEL_A,
    MOTOR_PWM_FREQ,
    MOTOR_PWM_RESOLUTION
  );

  ledcSetup(
    MOTOR_CHANNEL_B,
    MOTOR_PWM_FREQ,
    MOTOR_PWM_RESOLUTION
  );

  ledcAttachPin(ENA, MOTOR_CHANNEL_A);
  ledcAttachPin(ENB, MOTOR_CHANNEL_B);

  ledcWrite(MOTOR_CHANNEL_A, 0);
  ledcWrite(MOTOR_CHANNEL_B, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  Serial.println("L298N initialized");
}

// =======================================================
// 8. INDIVIDUAL MOTOR CONTROL
// =======================================================

void setMotorSide(
  int channel,
  int pin1,
  int pin2,
  int speedVal
) {

  speedVal = constrain(speedVal, -255, 255);

  if (speedVal > 0) {

    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, LOW);

  }

  else if (speedVal < 0) {

    digitalWrite(pin1, LOW);
    digitalWrite(pin2, HIGH);

  }

  else {

    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);

  }

  ledcWrite(channel, abs(speedVal));
}

// =======================================================
// 9. APPLY BOTH MOTOR SPEEDS
// =======================================================

void applyDrive() {

  setMotorSide(
    MOTOR_CHANNEL_A,
    IN1,
    IN2,
    currentLeft
  );

  setMotorSide(
    MOTOR_CHANNEL_B,
    IN3,
    IN4,
    currentRight
  );
}

// =======================================================
// 10. SET TARGET SPEED
// =======================================================

void setDrive(
  int left,
  int right,
  bool turning = false
) {

  targetLeft = constrain(left, -255, 255);
  targetRight = constrain(right, -255, 255);

  isMoving = (left != 0 || right != 0);

  isTurning = turning;
}

// =======================================================
// 11. SMOOTH MOTOR RAMPING
// =======================================================

int approachSpeed(int current, int target) {

  // If direction must change, first reach zero.

  if (
    current != 0 &&
    target != 0 &&
    ((current > 0 && target < 0) ||
     (current < 0 && target > 0))
  ) {

    if (current > 0) {
      return max(0, current - RAMP_STEP);
    }

    return min(0, current + RAMP_STEP);
  }

  // Accelerate

  if (current < target) {

    return min(current + RAMP_STEP, target);

  }

  // Decelerate

  if (current > target) {

    return max(current - RAMP_STEP, target);

  }

  return current;
}

void updateMotorRamp() {

  if (millis() - lastRampTime < RAMP_INTERVAL) {
    return;
  }

  lastRampTime = millis();

  currentLeft = approachSpeed(
    currentLeft,
    targetLeft
  );

  currentRight = approachSpeed(
    currentRight,
    targetRight
  );

  applyDrive();
}

// =======================================================
// 12. STOP MOTORS
// =======================================================

void stopMotors() {

  targetLeft = 0;
  targetRight = 0;

  currentLeft = 0;
  currentRight = 0;

  applyDrive();

  isMoving = false;
  isTurning = false;

  lastDirection = "STOP";

  robotStatus = "STOPPED";
}

// =======================================================
// 13. FORWARD
// =======================================================

void moveForward() {

  lastDirection = "FORWARD";

  robotStatus = "MOVING FORWARD";

  setDrive(
    MAX_SPEED + LEFT_TRIM,
    MAX_SPEED + RIGHT_TRIM
  );
}

// =======================================================
// 14. BACKWARD
// =======================================================

void moveBackward() {

  lastDirection = "BACKWARD";

  robotStatus = "MOVING BACKWARD";

  setDrive(
    -(REVERSE_SPEED + LEFT_TRIM),
    -(REVERSE_SPEED + RIGHT_TRIM)
  );
}

// =======================================================
// 15. LEFT TURN
// =======================================================

void turnLeft() {

  lastDirection = "LEFT";

  robotStatus = "TURNING LEFT";

  // Left wheels backward, Right wheels forward

  setDrive(
    -TURN_SPEED,
    TURN_SPEED,
    true
  );
}

// =======================================================
// 16. RIGHT TURN
// =======================================================

void turnRight() {

  lastDirection = "RIGHT";

  robotStatus = "TURNING RIGHT";

  // Left wheels forward, Right wheels backward

  setDrive(
    TURN_SPEED,
    -TURN_SPEED,
    true
  );
}

// =======================================================
// 17. ULTRASONIC DISTANCE
// =======================================================

float getDistance() {

  digitalWrite(TRIG_PIN, LOW);

  delayMicroseconds(3);

  digitalWrite(TRIG_PIN, HIGH);

  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(
    ECHO_PIN,
    HIGH,
    30000
  );

  // No echo = no obstacle detected within range.

  lastEchoMicros = duration;
  lastMeasuredAngle = currentServoAngle;

  if (duration == 0) {
    echoTimeout = true;
    currentDistance = 400.0;
    return 400.0;
  }

  float distance = duration * 0.0343 / 2.0;

  if (distance > 400.0) {
    echoTimeout = true;
    currentDistance = 400.0;
    return 400.0;
  }

  echoTimeout = false;
  currentDistance = distance;
  return distance;
}

// =======================================================
// 18. SENSOR MONITORING
// =======================================================

int readGasSensor() {

  long total = 0;

  for (int i = 0; i < 4; i++) {

    int sample = analogRead(MQ2_PIN);
    if (i == 0) gasRawValue = sample;
    total += sample;

    delayMicroseconds(500);
  }

  return total / 4;
}

void readSensors() {

  gasValue = readGasSensor();

  flameValue = digitalRead(FLAME_PIN);

  // GAS DETECTION

  if (millis() - startupTime >= GAS_WARMUP) {

    if (gasValue >= GAS_THRESHOLD) {

      gasHighCount++;

      gasLowCount = 0;

      if (gasHighCount >= 4) {
        gasWarning = true;
      }
    }

    else if (gasValue < GAS_CLEAR_LEVEL) {

      gasLowCount++;

      gasHighCount = 0;

      if (gasLowCount >= 8) {
        gasWarning = false;
      }
    }

    else {

      gasHighCount = 0;
      gasLowCount = 0;
    }
  }

  // FLAME DETECTION

  if (flameValue == FLAME_ACTIVE) {

    flameHighCount++;

    if (flameHighCount >= 2) {
      flameWarning = true;
    }
  }

  else {

    flameHighCount = 0;
    flameWarning = false;
  }

  // COMBINED WARNING

  systemWarning = gasWarning || flameWarning;

  if (flameWarning) {

    warningStatus = "FLAME WARNING";

  }

  else if (gasWarning) {

    warningStatus = "GAS WARNING";

  }

  else if (millis() - startupTime < GAS_WARMUP) {

    warningStatus = "GAS SENSOR WARMING";

  }

  else {

    warningStatus = "NORMAL";

  }
}

// =======================================================
// 19. WARNING SYSTEM
// =======================================================

void updateWarning() {

  if (systemWarning) {

    stopMotors();

    labLedMode = 0;
    labBuzzerMode = 0;

    digitalWrite(LED_PIN, HIGH);

    if (buzzerEnabled) {
      if (millis() - lastAlarmTime >= 300) {

        lastAlarmTime = millis();

        buzzerState = !buzzerState;

        digitalWrite(BUZZER_PIN, buzzerState);
      }
    } else {
      digitalWrite(BUZZER_PIN, LOW);
      buzzerState = false;
    }
  }

  else {

    if (labLedMode == 0) {
      digitalWrite(LED_PIN, LOW);
    }

    if (labBuzzerMode == 0) {
      digitalWrite(BUZZER_PIN, LOW);
      buzzerState = false;
    }
  }
}

void setScannerAngle(int angle, const char* cmdLabel = nullptr);

void stopLabTests() {
  labActive = false;
  labServoMode = 0;
  labLedMode = 0;
  labBuzzerMode = 0;
  labLedState = false;
  labBuzzerPinState = false;
  if (!systemWarning) {
    digitalWrite(LED_PIN, LOW);
    digitalWrite(BUZZER_PIN, LOW);
  }
  if (!automaticMode) {
    setScannerAngle(CENTER_ANGLE);
  }
}

void updateLabDiagnostics() {
  if (!labActive) return;

  if (isMoving) {
    stopMotors();
  }

  unsigned long now = millis();

  // Safety alerts always override Lab LED/Buzzer tests
  if (systemWarning) {
    labLedMode = 0;
    labBuzzerMode = 0;
  }

  // Controlled Lab Servo (fixed 2 deg / 25 ms, bounded to 30-150)
  if (labServoMode != 0 && !automaticMode && now - labServoStepTime >= 25) {
    labServoStepTime = now;
    if (labServoMode == 4) {
      int minA = min(LEFT_ANGLE, RIGHT_ANGLE);
      int maxA = max(LEFT_ANGLE, RIGHT_ANGLE);
      int nextA = currentServoAngle + labServoSweepDir;
      if (nextA >= maxA) { nextA = maxA; labServoSweepDir = -1; }
      else if (nextA <= minA) { nextA = minA; labServoSweepDir = 1; }
      setScannerAngle(nextA, "LAB_SWEEP");
    } else {
      if (currentServoAngle < labServoTarget) {
        setScannerAngle(min(currentServoAngle + 1, labServoTarget));
      } else if (currentServoAngle > labServoTarget) {
        setScannerAngle(max(currentServoAngle - 1, labServoTarget));
      } else {
        labServoMode = 0;
      }
    }
  }

  // Lab LED
  if (!systemWarning && labLedMode != 0) {
    if (labLedMode == 1) {
      digitalWrite(LED_PIN, HIGH);
    } else if (labLedMode == 2) {
      if (now >= labLedEndTime) {
        labLedMode = 0;
        digitalWrite(LED_PIN, LOW);
      } else if (now - labLedToggleTime >= 200) {
        labLedToggleTime = now;
        labLedState = !labLedState;
        digitalWrite(LED_PIN, labLedState ? HIGH : LOW);
      }
    }
  }

  // Lab Buzzer (bounded duration)
  if (!systemWarning && labBuzzerMode != 0) {
    if (now >= labBuzzerEndTime) {
      labBuzzerMode = 0;
      labBuzzerPinState = false;
      digitalWrite(BUZZER_PIN, LOW);
    } else if (labBuzzerMode == 1) {
      digitalWrite(BUZZER_PIN, HIGH);
    } else if (labBuzzerMode == 2) {
      if (now - labBuzzerToggleTime >= 180) {
        labBuzzerToggleTime = now;
        labBuzzerPinState = !labBuzzerPinState;
        digitalWrite(BUZZER_PIN, labBuzzerPinState ? HIGH : LOW);
      }
    }
  }
}

// =======================================================
// 20. RESPONSIVE WAIT WITH SENSOR MONITORING
// =======================================================

bool serviceRobot(unsigned long duration) {

  unsigned long start = millis();

  while (millis() - start < duration) {

    server.handleClient();

    if (millis() - lastSensorRead >= 250) {

      lastSensorRead = millis();

      readSensors();
    }

    updateWarning();

    if (systemWarning || !automaticMode ||
        millis() - lastDashboardContact > AUTO_LINK_TIMEOUT_MS) {
      bool linkLost = automaticMode &&
                      millis() - lastDashboardContact > AUTO_LINK_TIMEOUT_MS;
      stopMotors();
      if (linkLost) {
        automaticMode = false;
        robotStatus = "CONNECTION LOST";
      }
      return false;
    }

    updateMotorRamp();

    delay(5);
  }

  return true;
}

// =======================================================
// 21. SERVO OBSTACLE SCANNING
// =======================================================

void setScannerAngle(int angle, const char* cmdLabel) {
  int minA = min(LEFT_ANGLE, RIGHT_ANGLE);
  int maxA = max(LEFT_ANGLE, RIGHT_ANGLE);
  angle = constrain(angle, minA, maxA);
  if (currentServoAngle != angle) {
    currentServoAngle = angle;
    scanner.write(angle);
  }
  if (cmdLabel != nullptr) {
    lastServoCmdLabel = cmdLabel;
  }
}

void updateRadarSweep() {
  if (millis() - lastSweepTime < 25) {
    return;
  }
  lastSweepTime = millis();

  int nextAngle = currentServoAngle + sweepDir;
  int halfRange = scanRange / 2;
  int minA = CENTER_ANGLE - halfRange;
  int maxA = CENTER_ANGLE + halfRange;
  if (nextAngle >= maxA) {
    nextAngle = maxA;
    sweepDir = -1;
  } else if (nextAngle <= minA) {
    nextAngle = minA;
    sweepDir = 1;
  }

  setScannerAngle(nextAngle, "SWEEP");

  // Sample ultrasonic every 3 sweep steps (~75ms) across 15-165 deg zones
  static int sweepSampleCount = 0;
  if (++sweepSampleCount >= 3) {
    sweepSampleCount = 0;
    float d = getDistance();
    bool valid = !echoTimeout && (d > 0.0 && d <= 400.0);
    unsigned long now = millis();
    if (nextAngle >= 85 && nextAngle <= 95) {
      centerDistance = valid ? d : -1;
      centerValid = valid;
      centerMeasMs = now;
    } else if (nextAngle >= 105 && nextAngle <= 165) {
      leftDistance = valid ? d : -1;
      leftValid = valid;
      leftMeasMs = now;
    } else if (nextAngle >= 15 && nextAngle <= 75) {
      rightDistance = valid ? d : -1;
      rightValid = valid;
      rightMeasMs = now;
    }
  }
}

// Manual forward interlock only uses a fresh centre reading. AUTO performs its
// own direct front measurement and fails closed on invalid or timed-out echoes.
ObstacleDecision evaluateObstacles() {
  unsigned long now = millis();
  bool centerFresh = centerValid && (now - centerMeasMs <= MEAS_STALE_MS);
  ObstacleDecision result = {centerFresh && centerDistance <= SAFE_DISTANCE,
                             centerFresh};
  return result;
}

// =======================================================
// 22. AUTONOMOUS NAVIGATION
// =======================================================

void autonomousNavigation() {
  if (systemWarning || !automaticMode) {
    stopMotors();
    return;
  }

  // AUTO owns the scanner and keeps it aimed forward. Each decision uses a
  // newly acquired centre reading, never a sweep sample or a stale value.
  setScannerAngle(CENTER_ANGLE, "AUTO_CENTER");
  float frontDistance = getDistance();
  bool frontValid = !echoTimeout && frontDistance > 0.0 && frontDistance <= 400.0;
  centerDistance = frontValid ? frontDistance : -1;
  centerValid = frontValid;
  centerMeasMs = millis();

  if (!frontValid) {
    stopMotors();
    robotStatus = "FRONT SENSOR UNKNOWN";
    return;
  }

  if (frontDistance > SAFE_DISTANCE) {
    failedTurnDirection = 0;
    moveForward();
    return;
  }
  if (failedTurnDirection != 0 && millis() - lastFailedTurnMs < 1500) {
    stopMotors(); robotStatus = "REASSESSING PATH"; return;
  }
  stopMotors();
  robotStatus = "SCANNING PATH";
  moveBackward();
  if (!serviceRobot(AUTO_REVERSE_MS)) return;
  stopMotors();
  int half = scanRange / 2;
  int low = CENTER_ANGLE - half, high = CENTER_ANGLE + half;
  int rightAngle = low;
  int leftAngle = high;
  auto scanSide = [&](int angle) -> float {
    while(currentServoAngle!=angle) {
      int next=currentServoAngle+(angle>currentServoAngle?1:-1);
      setScannerAngle(next,"AUTO_SCAN");
      if(!serviceRobot(10)) return -1;
    }
    if (!serviceRobot(180)) return -1;
    float vals[3]; int n=0;
    for (int i=0;i<3;i++) {
      float d=getDistance();
      if (!echoTimeout && d>0 && d<=400) vals[n++]=d;
      if (i<2 && !serviceRobot(45)) return -1;
    }
    if (n<2) return -1;
    if (n==3) { if(vals[0]>vals[1]){float t=vals[0];vals[0]=vals[1];vals[1]=t;} if(vals[1]>vals[2]){float t=vals[1];vals[1]=vals[2];vals[2]=t;} if(vals[0]>vals[1]){float t=vals[0];vals[0]=vals[1];vals[1]=t;} return vals[1]; }
    return (vals[0]+vals[1])/2;
  };
  float right=scanSide(rightAngle); if (!automaticMode) return;
  float left=scanSide(leftAngle); if (!automaticMode) return;
  // Return smoothly to centre after both side checks so the servo does not
  // snap across the full scan range.
  while (currentServoAngle != CENTER_ANGLE) {
    int next = currentServoAngle + (CENTER_ANGLE > currentServoAngle ? 1 : -1);
    setScannerAngle(next, "AUTO_CENTER");
    if (!serviceRobot(10)) return;
  }
  bool rs=right>SIDE_SAFE_DISTANCE, ls=left>SIDE_SAFE_DISTANCE;
  int direction=0;
  if (rs && ls) direction=(right>=left)?1:-1;
  else if(rs) direction=1; else if(ls) direction=-1;
  // A timed pivot can still be attempted when both side pings are unknown;
  // this does not mark either side clear. Forward motion still requires a
  // separate valid centre verification after the turn.
  if (!direction && right < 0 && left < 0) direction = random(0, 2) ? 1 : -1;
  else if (!direction && right < 0 && left <= SIDE_SAFE_DISTANCE) direction = 1;
  else if (!direction && left < 0 && right <= SIDE_SAFE_DISTANCE) direction = -1;
  if(failedTurnDirection && direction==failedTurnDirection) {
    if (right < 0 && left < 0) direction = -direction;
    else direction=0;
  }
  if(!direction){stopMotors();robotStatus="NO VERIFIED CLEAR SIDE";failedTurnDirection=0;lastFailedTurnMs=millis();return;}
  lastAutoTurnAngle = random(90, 181);
  unsigned long turnDuration = (unsigned long)(lastAutoTurnAngle * AUTO_TURN_MS_PER_DEG);
  if(direction>0) turnRight(); else turnLeft();
  robotStatus = String(direction>0 ? "TURNING RIGHT " : "TURNING LEFT ") + String(lastAutoTurnAngle) + " DEG";
  if(!serviceRobot(turnDuration)) return;
  stopMotors(); setScannerAngle(CENTER_ANGLE,"AUTO_VERIFY");
  if(!serviceRobot(AUTO_VERIFY_SETTLE_MS)) return;
  float verify=getDistance(); bool valid=!echoTimeout && verify>0 && verify<=400;
  centerDistance=valid?verify:-1; centerValid=valid; centerMeasMs=millis();
  if(valid && verify>SAFE_DISTANCE){ failedTurnDirection=0; moveForward(); }
  else { failedTurnDirection=direction; lastFailedTurnMs=millis(); stopMotors(); robotStatus=valid?"TURN FAILED - REASSESSING":"VERIFY SENSOR UNKNOWN"; }
}

// =======================================================
// 23. WEB DASHBOARD
// =======================================================

const char dashboard[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>AAROH</title>
<style>
  :root {
    --bg: #f2f2f7;
    --surface: #ffffff;
    --surface-elevated: #e5e5ea;
    --surface-subtle: rgba(120, 120, 128, 0.12);
    --border: rgba(60, 60, 67, 0.12);
    --text: #1d1d1f;
    --muted: #6e6e73;
    --accent: #007aff;
    --accent-fg: #ffffff;
    --green: #248a3d;
    --amber: #b25000;
    --red: #d70015;
    --red-bg: rgba(215, 0, 21, 0.10);
    --grey: #8e8e93;
    --radar-ring: rgba(60, 60, 67, 0.12);
    --radar-caution: rgba(215, 0, 21, 0.36);
    --radar-label: rgba(110, 110, 115, 0.90);
    --radar-beam: #007aff;
    --radar-beam-glow: rgba(0, 122, 255, 0.18);
    --blip-normal: 0, 122, 255;
    --blip-danger: 215, 0, 21;
    color-scheme: light;
  }

  @media (prefers-color-scheme: dark) {
    :root:not([data-theme="light"]) {
      --bg: #111113;
      --surface: #1c1c1e;
      --surface-elevated: #2c2c2e;
      --surface-subtle: rgba(120, 120, 128, 0.20);
      --border: rgba(255, 255, 255, 0.10);
      --text: #f5f5f7;
      --muted: #98989d;
      --accent: #0a84ff;
      --accent-fg: #ffffff;
      --green: #30d158;
      --amber: #ff9f0a;
      --red: #ff453a;
      --red-bg: rgba(255, 69, 58, 0.14);
      --grey: #8e8e93;
      --radar-ring: rgba(255, 255, 255, 0.10);
      --radar-caution: rgba(255, 69, 58, 0.40);
      --radar-label: rgba(152, 152, 157, 0.85);
      --radar-beam: #0a84ff;
      --radar-beam-glow: rgba(10, 132, 255, 0.22);
      --blip-normal: 10, 132, 255;
      --blip-danger: 255, 69, 58;
      color-scheme: dark;
    }
  }

  :root[data-theme="dark"] {
    --bg: #111113;
    --surface: #1c1c1e;
    --surface-elevated: #2c2c2e;
    --surface-subtle: rgba(120, 120, 128, 0.20);
    --border: rgba(255, 255, 255, 0.10);
    --text: #f5f5f7;
    --muted: #98989d;
    --accent: #0a84ff;
    --accent-fg: #ffffff;
    --green: #30d158;
    --amber: #ff9f0a;
    --red: #ff453a;
    --red-bg: rgba(255, 69, 58, 0.14);
    --grey: #8e8e93;
    --radar-ring: rgba(255, 255, 255, 0.10);
    --radar-caution: rgba(255, 69, 58, 0.40);
    --radar-label: rgba(152, 152, 157, 0.85);
    --radar-beam: #0a84ff;
    --radar-beam-glow: rgba(10, 132, 255, 0.22);
    --blip-normal: 10, 132, 255;
    --blip-danger: 255, 69, 58;
    color-scheme: dark;
  }

  * {
    box-sizing: border-box;
    -webkit-tap-highlight-color: transparent;
  }

  body {
    margin: 0 auto;
    padding: calc(8px + env(safe-area-inset-top)) 12px calc(92px + env(safe-area-inset-bottom));
    max-width: 460px;
    background: var(--bg);
    color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "SF Pro Display", "SF Pro Text", system-ui, sans-serif;
    font-size: 15px;
    line-height: 1.35;
    -webkit-font-smoothing: antialiased;
    transition: background-color 0.2s ease, color 0.2s ease;
  }

  button:focus-visible,
  input:focus-visible {
    outline: 2px solid var(--accent);
    outline-offset: 2px;
  }

  /* Header */
  .header {
    position: sticky;
    top: 0;
    z-index: 20;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    padding: 8px 0 11px;
    border-bottom: 1px solid var(--border);
    margin-bottom: 10px;
    background: var(--bg);
  }

  .brand {
    display: flex;
    flex-direction: column;
    min-width: 0;
  }

  .brand-title {
    font-size: 21px;
    font-weight: 700;
    letter-spacing: -0.45px;
  }

  .conn-row {
    display: inline-flex;
    align-items: center;
    gap: 5px;
    font-size: 11px;
    font-weight: 600;
    color: var(--muted);
    letter-spacing: 0.2px;
  }

  .conn-dot {
    width: 7px;
    height: 7px;
    border-radius: 50%;
    background: var(--grey);
    flex-shrink: 0;
  }
  .conn-dot.connected { background: var(--green); }
  .conn-dot.reconnecting { background: var(--amber); }
  .conn-dot.disconnected { background: var(--red); }

  .header-actions {
    display: flex;
    align-items: center;
    gap: 8px;
    flex-shrink: 0;
  }

  .tabbar {
    position: fixed;
    z-index: 30;
    left: 50%;
    bottom: 10px;
    transform: translateX(-50%);
    width: min(430px, calc(100vw - 24px));
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    padding: 7px 8px calc(7px + env(safe-area-inset-bottom));
    border: 1px solid var(--border);
    border-radius: 24px;
    background: color-mix(in srgb, var(--surface) 82%, transparent);
    -webkit-backdrop-filter: saturate(180%) blur(24px);
    backdrop-filter: saturate(180%) blur(24px);
    box-shadow: 0 8px 30px rgba(0, 0, 0, 0.18);
  }

  .nav-btn {
    min-height: 54px;
    border: 0;
    border-radius: 17px;
    background: transparent;
    color: var(--muted);
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    gap: 2px;
    font: inherit;
    font-size: 10px;
    font-weight: 600;
    cursor: pointer;
    transition: color 0.15s ease, background-color 0.15s ease;
  }

  .nav-btn svg { width: 21px; height: 21px; display: block; }
  .nav-btn.active { color: var(--accent); background: var(--surface-subtle); }
  .nav-btn:active { opacity: 0.72; }

  .estop-btn {
    border: none;
    background: var(--red);
    color: #ffffff;
    font-size: 12px;
    font-weight: 750;
    letter-spacing: 0.35px;
    padding: 0 15px;
    min-height: 44px;
    border-radius: 14px;
    cursor: pointer;
    transition: opacity 0.15s ease;
  }
  .estop-btn:active { opacity: 0.8; }

  .view { display: none; }
  .view.active { display: block; }

  .panel {
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 14px;
    margin-bottom: 10px;
  }

  /* Sensor Overview (grouped 3-column strip) */
  .sensor-strip {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    overflow: hidden;
  }

  .sensor-cell {
    padding: 11px 10px;
    border-right: 1px solid var(--border);
    min-width: 0;
  }
  .sensor-cell:last-child { border-right: none; }

  .s-label {
    font-size: 11px;
    font-weight: 600;
    color: var(--muted);
    margin-bottom: 3px;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }

  .s-val {
    font-size: 19px;
    font-weight: 700;
    font-variant-numeric: tabular-nums;
    letter-spacing: -0.3px;
    margin-bottom: 2px;
  }

  .s-status {
    font-size: 11px;
    font-weight: 600;
    color: var(--grey);
  }
  .s-status.ok { color: var(--green); }
  .s-status.warn { color: var(--amber); }
  .s-status.crit { color: var(--red); }

  /* Radar */
  .radar-panel {
    padding: 12px 14px 10px;
  }

  .radar-head {
    display: flex;
    justify-content: space-between;
    align-items: baseline;
    gap: 8px;
    margin-bottom: 4px;
  }

  .radar-title {
    font-size: 12px;
    font-weight: 600;
    color: var(--muted);
  }

  .radar-read {
    font-size: 12px;
    font-weight: 600;
    color: var(--accent);
    font-variant-numeric: tabular-nums;
  }

  canvas {
    width: 100%;
    height: auto;
    display: block;
  }

  /* Mode Selector */
  .mode-seg {
    display: grid;
    grid-template-columns: 1fr 1fr;
    background: var(--surface-subtle);
    border-radius: 10px;
    padding: 3px;
    margin-bottom: 12px;
  }

  .mode-btn {
    border: none;
    background: transparent;
    color: var(--muted);
    font-size: 13px;
    font-weight: 600;
    padding: 9px;
    border-radius: 8px;
    cursor: pointer;
    transition: background-color 0.15s ease, color 0.15s ease;
  }

  .mode-btn.active {
    background: var(--accent);
    color: var(--accent-fg);
  }

  /* Movement Controls */
  .drive-panel {
    padding: 13px 12px 11px;
    text-align: center;
  }

  .dpad {
    display: grid;
    grid-template-columns: repeat(3, 74px);
    grid-template-rows: repeat(3, 58px);
    gap: 8px;
    justify-content: center;
    margin: 0 auto 9px;
  }

  .key {
    border: 1px solid var(--border);
    background: var(--surface-elevated);
    color: var(--text);
    border-radius: 12px;
    font-size: 15px;
    font-weight: 600;
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    gap: 2px;
    cursor: pointer;
    touch-action: none;
    user-select: none;
    -webkit-user-select: none;
    transition: background-color 0.1s ease, color 0.1s ease;
  }

  .key span {
    font-size: 10px;
    font-weight: 600;
    color: var(--muted);
    letter-spacing: 0.3px;
  }

  .key:active,
  .key.pressed {
    background: var(--accent);
    border-color: var(--accent);
    color: var(--accent-fg);
  }
  .key.pressed span,
  .key:active span {
    color: rgba(255, 255, 255, 0.88);
  }

  .key-stop {
    background: var(--red-bg);
    border-color: var(--red);
    color: var(--red);
  }
  .key-stop span { color: var(--red); }
  .key-stop:active {
    background: var(--red);
    color: #ffffff;
  }
  .key-stop:active span { color: #ffffff; }

  .state-bar {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    font-size: 12px;
    font-weight: 600;
    color: var(--muted);
    padding: 4px 10px;
    border-radius: 999px;
    background: var(--surface-subtle);
  }
  .state-bar.estop {
    color: var(--red);
    background: var(--red-bg);
  }

  /* Settings Screen */
  .sec-title {
    font-size: 12px;
    font-weight: 600;
    color: var(--muted);
    text-transform: uppercase;
    letter-spacing: 0.5px;
    margin: 14px 4px 6px;
  }
  .sec-title:first-child { margin-top: 2px; }

  .group {
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 14px;
    overflow: hidden;
  }

  .row {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    padding: 12px 14px;
    border-bottom: 1px solid var(--border);
  }
  .row:last-child { border-bottom: none; }

  .row-col {
    padding: 11px 14px;
    border-bottom: 1px solid var(--border);
  }
  .row-col:last-child { border-bottom: none; }

  .row-top {
    display: flex;
    justify-content: space-between;
    align-items: center;
    margin-bottom: 8px;
  }

  .row-label {
    font-size: 14px;
    font-weight: 500;
  }

  .row-val {
    font-size: 13px;
    font-weight: 600;
    color: var(--accent);
    font-variant-numeric: tabular-nums;
  }

  .theme-seg {
    display: inline-flex;
    background: var(--surface-subtle);
    border-radius: 8px;
    padding: 2px;
  }
  .theme-opt {
    border: none;
    background: transparent;
    color: var(--muted);
    font-size: 12px;
    font-weight: 600;
    padding: 5px 10px;
    border-radius: 6px;
    cursor: pointer;
  }
  .theme-opt.active {
    background: var(--surface-elevated);
    color: var(--text);
  }

  /* Switch */
  .switch {
    position: relative;
    width: 46px;
    height: 28px;
    flex-shrink: 0;
  }
  .switch input {
    opacity: 0;
    width: 0;
    height: 0;
    position: absolute;
  }
  .switch-track {
    position: absolute;
    inset: 0;
    background: var(--surface-elevated);
    border: 1px solid var(--border);
    border-radius: 28px;
    cursor: pointer;
    transition: background-color 0.2s ease;
  }
  .switch-track:before {
    content: "";
    position: absolute;
    width: 22px;
    height: 22px;
    left: 2px;
    top: 2px;
    background: #ffffff;
    border-radius: 50%;
    box-shadow: 0 1px 2px rgba(0, 0, 0, 0.2);
    transition: transform 0.2s ease;
  }
  input:checked + .switch-track {
    background: var(--green);
    border-color: var(--green);
  }
  input:checked + .switch-track:before {
    transform: translateX(18px);
  }

  input[type="range"] {
    width: 100%;
    accent-color: var(--accent);
    height: 4px;
    cursor: pointer;
  }

  .save-note {
    text-align: center;
    font-size: 12px;
    font-weight: 600;
    color: var(--green);
    margin-top: 10px;
    min-height: 18px;
    opacity: 0;
    transition: opacity 0.2s ease;
  }
  .save-note.show { opacity: 1; }

  /* Desktop / Tablet layout */
  @media (min-width: 768px) {
    body {
      max-width: 820px;
      padding: 20px 24px calc(104px + env(safe-area-inset-bottom));
    }
    .tabbar { width: min(460px, calc(100vw - 32px)); }
    .ctrl-grid {
      display: grid;
      grid-template-columns: 1.1fr 0.9fr;
      gap: 14px;
      align-items: start;
    }
  }

  @media (prefers-reduced-motion: reduce) {
    *, *::before, *::after {
      transition: none !important;
      animation: none !important;
    }
  }

  /* AAROH Lab */
  .lab-banner {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    padding: 10px 12px;
    border-radius: 12px;
    background: var(--surface);
    border: 1px solid var(--border);
    margin-bottom: 10px;
    font-size: 12px;
    color: var(--muted);
  }
  .lab-banner strong { color: var(--text); }
  .lab-grid {
    display: grid;
    grid-template-columns: 1fr;
    gap: 10px;
  }
  @media (min-width: 768px) {
    .lab-grid { grid-template-columns: 1fr 1fr; }
  }
  .lab-card {
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 14px;
    padding: 12px 14px;
  }
  .lab-head {
    display: flex;
    justify-content: space-between;
    align-items: center;
    margin-bottom: 8px;
    gap: 8px;
  }
  .lab-title { font-size: 14px; font-weight: 700; }
  .lab-badge {
    font-size: 11px;
    font-weight: 600;
    color: var(--muted);
    background: var(--surface-subtle);
    padding: 2px 8px;
    border-radius: 999px;
    font-variant-numeric: tabular-nums;
  }
  .lab-badge.ok { color: var(--green); }
  .lab-badge.warn { color: var(--amber); }
  .lab-badge.crit { color: var(--red); background: var(--red-bg); }
  .lab-kv {
    display: grid;
    grid-template-columns: repeat(2, 1fr);
    gap: 6px 10px;
    font-size: 12px;
    margin-bottom: 10px;
  }
  .lab-kv div span { display: block; color: var(--muted); font-size: 11px; }
  .lab-kv div strong { font-variant-numeric: tabular-nums; }
  .btn-row {
    display: flex;
    flex-wrap: wrap;
    gap: 6px;
  }
  .lbtn {
    border: 1px solid var(--border);
    background: var(--surface-elevated);
    color: var(--text);
    font-size: 12px;
    font-weight: 600;
    padding: 7px 11px;
    border-radius: 8px;
    cursor: pointer;
    min-height: 32px;
  }
  .lbtn:active { background: var(--accent); color: var(--accent-fg); border-color: var(--accent); }
  .lbtn:disabled { opacity: 0.4; cursor: not-allowed; }
  .lbtn.primary { background: var(--accent); color: var(--accent-fg); border-color: var(--accent); }
  .hist-strip {
    display: flex;
    flex-wrap: wrap;
    gap: 5px;
    margin-top: 6px;
    font-size: 11px;
    font-variant-numeric: tabular-nums;
    color: var(--muted);
  }
  .hist-chip {
    background: var(--surface-subtle);
    padding: 2px 7px;
    border-radius: 6px;
  }
  .log-list {
    max-height: 220px;
    overflow-y: auto;
    border: 1px solid var(--border);
    border-radius: 10px;
    background: var(--bg);
    padding: 6px 8px;
    margin: 8px 0;
    font-size: 11px;
    font-variant-numeric: tabular-nums;
  }
  .log-item {
    padding: 5px 2px;
    border-bottom: 1px solid var(--border);
    display: flex;
    justify-content: space-between;
    gap: 8px;
  }
  .log-item:last-child { border-bottom: none; }
  .log-sev-warn { color: var(--amber); font-weight: 600; }
  .log-sev-crit { color: var(--red); font-weight: 700; }
  .log-sev-info { color: var(--muted); }
  .lab-note {
    font-size: 11px;
    color: var(--muted);
    margin-top: 6px;
  }

</style>
</head>
<body>

  <header class="header">
    <div class="brand">
      <div class="brand-title">AAROH</div>
      <div class="conn-row">
        <span id="connDot" class="conn-dot"></span>
        <span id="connText">CONNECTING</span>
      </div>
    </div>
    <div class="header-actions">
      <button class="estop-btn" aria-label="Emergency Stop" onclick="estop()">E-STOP</button>
    </div>
  </header>

  <!-- CONTROL VIEW -->
  <main id="viewCtrl" class="view active">
    <div class="ctrl-grid">
      <div>
        <section class="panel sensor-strip" aria-label="Sensor overview">
          <div class="sensor-cell">
            <div class="s-label">Gas (MQ-2)</div>
            <div class="s-val" id="gas">---</div>
            <div class="s-status" id="gasSub">Waiting</div>
          </div>
          <div class="sensor-cell">
            <div class="s-label">Flame</div>
            <div class="s-val" id="flame">---</div>
            <div class="s-status" id="flameSub">Waiting</div>
          </div>
          <div class="sensor-cell">
            <div class="s-label">Distance</div>
            <div class="s-val" id="dist">---</div>
            <div class="s-status" id="distSub">Waiting</div>
          </div>
        </section>

        <section class="panel radar-panel" aria-label="170 degree radar">
          <div class="radar-head">
            <span class="radar-title">170&deg; Radar</span>
            <span class="radar-read" id="radarRead">---</span>
          </div>
          <canvas id="radar" width="400" height="205"></canvas>
        </section>
      </div>

      <div>
        <div class="mode-seg" role="group" aria-label="Operating mode">
          <button id="btnManual" class="mode-btn active" onclick="setMode('MANUAL')">Manual</button>
          <button id="btnAuto" class="mode-btn" onclick="setMode('AUTO')">Autonomous</button>
        </div>

        <section class="panel drive-panel" aria-label="Movement controls">
          <div class="dpad">
            <div></div>
            <button class="key" data-cmd="F" aria-label="Forward">&#9650;<span>FWD</span></button>
            <div></div>

            <button class="key" data-cmd="L" aria-label="Turn Left">&#9664;<span>LEFT</span></button>
            <button class="key key-stop" onclick="send('S')" aria-label="Stop">&#9632;<span>STOP</span></button>
            <button class="key" data-cmd="R" aria-label="Turn Right">&#9654;<span>RIGHT</span></button>

            <div></div>
            <button class="key" data-cmd="B" aria-label="Reverse">&#9660;<span>REV</span></button>
            <div></div>
          </div>
          <div id="robotState" class="state-bar">CONNECTING</div>
        </section>
      </div>
    </div>
  </main>


  <!-- AAROH LAB VIEW -->
  <section id="viewLab" class="view" aria-label="AAROH Lab Diagnostics">
    <div class="lab-banner">
      <div><strong>AAROH Lab</strong> &middot; Motors locked during diagnostics</div>
      <span id="labModeNote" class="lab-badge">Ready</span>
    </div>

    <div class="lab-grid">
      <!-- A. Servo Test -->
      <div class="lab-card">
        <div class="lab-head">
          <span class="lab-title">Servo (GPIO 19)</span>
          <span id="labServoState" class="lab-badge">90&deg; &middot; Idle</span>
        </div>
        <div class="lab-kv">
          <div><span>Calibrated Range</span><strong>5&deg; – 175&deg; (170&deg;)</strong></div>
          <div><span>Commanded / Meas</span><strong id="labServoAng">90&deg; / 90&deg;</strong></div>
          <div><span>Last Issued Cmd</span><strong id="labServoCmd">INIT</strong></div>
          <div><span>PWM Output</span><strong id="labServoAtt">Checking...</strong></div>
          <div><span>Physical Position</span><strong>UNVERIFIED — NO FEEDBACK</strong></div>
        </div>
        <div class="btn-row">
          <button class="lbtn lab-srv" onclick="labCmd('servo=left','Servo Left (175°)')">Left (175&deg;)</button>
          <button class="lbtn lab-srv" onclick="labCmd('servo=center','Servo Center (90°)')">Center (90&deg;)</button>
          <button class="lbtn lab-srv" onclick="labCmd('servo=right','Servo Right (5°)')">Right (5&deg;)</button>
          <button class="lbtn lab-srv primary" onclick="labCmd('servo=sweep','Servo Sweep (170°)')">Sweep</button>
          <button class="lbtn lab-srv" onclick="labCmd('servo=stop','Servo Stop/Center')">Stop</button>
        </div>
      </div>

      <!-- B. Ultrasonic Test -->
      <div class="lab-card">
        <div class="lab-head">
          <span class="lab-title">Ultrasonic (GPIO 5/18)</span>
          <span id="labEchoState" class="lab-badge">Waiting</span>
        </div>
        <div class="lab-kv">
          <div><span>Distance</span><strong id="labDist">---</strong></div>
          <div><span>Raw Echo</span><strong id="labEchoUs">---</strong></div>
        </div>
        <div class="btn-row">
          <button class="lbtn" onclick="labCmd('ping=1','Ultrasonic Ping')">Ping Now</button>
        </div>
        <div id="labDistHist" class="hist-strip"></div>
      </div>

      <!-- C. MQ-2 Gas Test -->
      <div class="lab-card">
        <div class="lab-head">
          <span class="lab-title">MQ-2 Gas (GPIO 34)</span>
          <span id="labGasState" class="lab-badge">Waiting</span>
        </div>
        <div class="lab-kv">
          <div><span>Raw ADC</span><strong id="labGasRaw">---</strong></div>
          <div><span>Filtered ADC</span><strong id="labGasFilt">---</strong></div>
          <div><span>Threshold</span><strong id="labGasThresh">---</strong></div>
          <div><span>Availability</span><strong>ADC1_CH6 Ready</strong></div>
        </div>
      </div>

      <!-- D. Flame Sensor Test -->
      <div class="lab-card">
        <div class="lab-head">
          <span class="lab-title">Flame Sensor (GPIO 35)</span>
          <span id="labFlameState" class="lab-badge">Waiting</span>
        </div>
        <div class="lab-kv">
          <div><span>Digital State</span><strong id="labFlameRaw">---</strong></div>
          <div><span>Analog</span><strong>Not wired (Digital)</strong></div>
        </div>
      </div>

      <!-- E. LED Test -->
      <div class="lab-card">
        <div class="lab-head">
          <span class="lab-title">Status LED (GPIO 4)</span>
          <span id="labLedState" class="lab-badge">Off</span>
        </div>
        <div class="btn-row">
          <button class="lbtn lab-act" onclick="labCmd('led=on','LED On')">Turn ON</button>
          <button class="lbtn lab-act" onclick="labCmd('led=off','LED Off')">Turn OFF</button>
          <button class="lbtn lab-act" onclick="labCmd('led=blink','LED Blink (2s)')">Blink (2s)</button>
        </div>
      </div>

      <!-- F. Buzzer Test -->
      <div class="lab-card">
        <div class="lab-head">
          <span class="lab-title">Buzzer (GPIO 23)</span>
          <span id="labBuzzState" class="lab-badge">Off</span>
        </div>
        <div class="btn-row">
          <button class="lbtn lab-act" onclick="labCmd('buzz=beep','Buzzer Beep')">Beep</button>
          <button class="lbtn lab-act" onclick="labCmd('buzz=repeat','Buzzer Repeat')">Repeat</button>
          <button class="lbtn lab-act" onclick="labCmd('buzz=stop','Buzzer Stop')">Stop</button>
        </div>
      </div>
    </div>

    <!-- Session Event Log & Exports -->
    <div class="sec-title">Session Event Log</div>
    <div class="lab-card">
      <div class="lab-head">
        <span class="lab-title">Session Events (<span id="logCount">0</span>)</span>
        <div class="btn-row">
          <button class="lbtn" onclick="exportLog('json')">Export JSON</button>
          <button class="lbtn" onclick="exportLog('txt')">Export TXT</button>
          <button class="lbtn" onclick="clearSessionLog()">Clear</button>
        </div>
      </div>
      <div id="logList" class="log-list" aria-live="polite">
        <div class="log-item"><span class="log-sev-info">No events recorded yet.</span></div>
      </div>
      <div class="lab-note">Stored temporarily in browser RAM only (zero ESP32 flash storage). Refreshing clears the log.</div>
    </div>
  </section>

  <!-- SETTINGS VIEW -->
  <section id="viewSet" class="view" aria-label="Settings">
    <div class="sec-title">Appearance</div>
    <div class="group">
      <div class="row">
        <span class="row-label">Theme</span>
        <div class="theme-seg" role="group" aria-label="Theme selection">
          <button id="thAuto" class="theme-opt active" onclick="setTheme('auto')">Auto</button>
          <button id="thLight" class="theme-opt" onclick="setTheme('light')">Light</button>
          <button id="thDark" class="theme-opt" onclick="setTheme('dark')">Dark</button>
        </div>
      </div>
    </div>

    <div class="sec-title">Safety &amp; Radar</div>
    <div class="group">
      <div class="row"><label class="row-label" for="selScan">Autonomous scan width</label><select id="selScan" onchange="saveSetting('scan', this.value)"><option>90</option><option>120</option><option>150</option><option value="170" selected>170</option></select></div>
      <div class="row"><label class="row-label" for="selRadar">Radar display range</label><select id="selRadar" onchange="saveSetting('radar', this.value)"><option>50</option><option>100</option><option>150</option><option value="200" selected>200</option><option>250</option><option>300</option></select></div>
      <div class="row">
        <label class="row-label" for="swSweep">Radar Servo Sweep</label>
        <label class="switch">
          <input type="checkbox" id="swSweep" checked onchange="saveSetting('sweep', this.checked ? 1 : 0)">
          <span class="switch-track"></span>
        </label>
      </div>
      <div class="row">
        <label class="row-label" for="swBrake">Auto-Brake in Manual</label>
        <label class="switch">
          <input type="checkbox" id="swBrake" checked onchange="saveSetting('brake', this.checked ? 1 : 0)">
          <span class="switch-track"></span>
        </label>
      </div>
      <div class="row-col">
        <div class="row-top">
          <label class="row-label" for="rngSafe">Minimum Safe Distance</label>
          <span class="row-val" id="valSafe">40 cm</span>
        </div>
        <input type="range" id="rngSafe" min="40" max="100" step="5" value="40"
               oninput="document.getElementById('valSafe').innerText=this.value+' cm'"
               onchange="saveSetting('safe', this.value)">
      </div>
    </div>

    <div class="sec-title">Drive &amp; Torque</div>
    <div class="group">
      <div class="row-col">
        <div class="row-top">
          <label class="row-label" for="rngSpeed">Drive Speed (Forward &amp; Reverse)</label>
          <span class="row-val" id="valSpeed">210</span>
        </div>
        <input type="range" id="rngSpeed" min="100" max="255" step="5" value="210"
               oninput="document.getElementById('valSpeed').innerText=this.value"
               onchange="saveSetting('speed', this.value)">
      </div>
      <div class="row-col">
        <div class="row-top">
          <label class="row-label" for="rngTurn">Turn Torque</label>
          <span class="row-val" id="valTurn">220</span>
        </div>
        <input type="range" id="rngTurn" min="120" max="255" step="5" value="220"
               oninput="document.getElementById('valTurn').innerText=this.value"
               onchange="saveSetting('turn', this.value)">
      </div>
    </div>

    <div class="sec-title">Sensors &amp; Alerts</div>
    <div class="group">
      <div class="row-col">
        <div class="row-top">
          <label class="row-label" for="rngGas">MQ-2 Gas Threshold</label>
          <span class="row-val" id="valGas">1800</span>
        </div>
        <input type="range" id="rngGas" min="800" max="3800" step="50" value="1800"
               oninput="document.getElementById('valGas').innerText=this.value"
               onchange="saveSetting('gas', this.value)">
      </div>
      <div class="row">
        <label class="row-label" for="swBuzz">Audible Buzzer</label>
        <label class="switch">
          <input type="checkbox" id="swBuzz" checked onchange="saveSetting('buzz', this.checked ? 1 : 0)">
          <span class="switch-track"></span>
        </label>
      </div>
    </div>

    <div id="saveToast" class="save-note" aria-live="polite">Saved</div>
  </section>

  <nav class="tabbar" aria-label="Main navigation">
    <button id="tabCtrl" class="nav-btn active" type="button" aria-current="page" onclick="showTab('ctrl')">
      <svg viewBox="0 0 24 24" fill="none" aria-hidden="true"><path d="M4 5.5h6v6H4zM14 5.5h6v6h-6zM4 15.5h6v4H4zM14 15.5h6v4h-6z" stroke="currentColor" stroke-width="1.8" stroke-linejoin="round"/></svg><span>Control</span>
    </button>
    <button id="tabLab" class="nav-btn" type="button" onclick="showTab('lab')">
      <svg viewBox="0 0 24 24" fill="none" aria-hidden="true"><path d="M9 3h6M10 3v6l-5 8.2A2.5 2.5 0 0 0 7.1 21h9.8a2.5 2.5 0 0 0 2.1-3.8L14 9V3M8 15h8" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"/></svg><span>Lab</span>
    </button>
    <button id="tabSet" class="nav-btn" type="button" onclick="showTab('set')">
      <svg viewBox="0 0 24 24" fill="none" aria-hidden="true"><path d="M4 7h10M18 7h2M4 17h2M10 17h10M14 4v6M8 14v6" stroke="currentColor" stroke-width="1.8" stroke-linecap="round"/></svg><span>Settings</span>
    </button>
  </nav>

<script>
const THEME_KEY = 'aaroh_theme';
const rootEl = document.documentElement;
const mqlDark = window.matchMedia('(prefers-color-scheme: dark)');
const reduceMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;

function applyTheme(mode) {
  if (mode === 'light' || mode === 'dark') {
    rootEl.setAttribute('data-theme', mode);
  } else {
    rootEl.removeAttribute('data-theme');
  }
  document.getElementById('thAuto').className = 'theme-opt' + (mode === 'auto' ? ' active' : '');
  document.getElementById('thLight').className = 'theme-opt' + (mode === 'light' ? ' active' : '');
  document.getElementById('thDark').className = 'theme-opt' + (mode === 'dark' ? ' active' : '');
}

function setTheme(mode) {
  try { localStorage.setItem(THEME_KEY, mode); } catch (e) {}
  applyTheme(mode);
}

applyTheme((() => {
  try { return localStorage.getItem(THEME_KEY) || 'auto'; } catch (e) { return 'auto'; }
})());

if (mqlDark.addEventListener) {
  mqlDark.addEventListener('change', () => {
    const saved = (() => { try { return localStorage.getItem(THEME_KEY) || 'auto'; } catch (e) { return 'auto'; } })();
    if (saved === 'auto') applyTheme('auto');
  });
}

let activeTab = 'ctrl';
function showTab(t) {
  if (activeTab === 'lab' && t !== 'lab') {
    fetch('/lab?exit=1').catch(() => {});
    addEvent('DIAGNOSTIC', 'Lab Exit', '', 'info', 'Exited AAROH Lab; tests stopped.');
  }
  activeTab = t;
  document.getElementById('viewCtrl').className = 'view' + (t === 'ctrl' ? ' active' : '');
  document.getElementById('viewLab').className = 'view' + (t === 'lab' ? ' active' : '');
  document.getElementById('viewSet').className = 'view' + (t === 'set' ? ' active' : '');
  document.getElementById('tabCtrl').className = 'nav-btn' + (t === 'ctrl' ? ' active' : '');
  document.getElementById('tabLab').className = 'nav-btn' + (t === 'lab' ? ' active' : '');
  document.getElementById('tabSet').className = 'nav-btn' + (t === 'set' ? ' active' : '');
  ['ctrl', 'lab', 'set'].forEach(k => {
    const b = document.getElementById(k === 'ctrl' ? 'tabCtrl' : (k === 'lab' ? 'tabLab' : 'tabSet'));
    if (k === t) b.setAttribute('aria-current', 'page'); else b.removeAttribute('aria-current');
  });
  if (t === 'lab') {
    fetch('/lab?enter=1').then(r => {
      if (r.ok) addEvent('DIAGNOSTIC', 'Lab Enter', '', 'info', 'Entered AAROH Lab (motors locked).');
      else addEvent('DIAGNOSTIC', 'Lab Blocked', '', 'warn', 'Lab blocked while Autonomous mode is active.');
    }).catch(() => {});
  }
}

window.addEventListener('beforeunload', () => {
  if (activeTab === 'lab') navigator.sendBeacon('/lab?exit=1');
});

// Bounded in-memory session event log (max 150 events, zero ESP32 flash)
const sessionStart = new Date().toISOString();
const sessionEvents = [];
const MAX_LOG = 150;
const distHistory = [];
let lastTelemetry = null;
let prevConn = '';
let prevMode = '';
let prevRobot = '';
let prevWarn = '';
let prevEchoValid = null;
let lastEchoLogTs = 0;
const diagResults = { servo: 'Not run', ultrasonic: 'Not run', mq2: 'Not run', flame: 'Not run', led: 'Not run', buzzer: 'Not run' };

function addEvent(cat, name, val, sev, desc) {
  const ev = {
    ts: new Date().toISOString(),
    cat,
    name,
    val: val === undefined || val === null ? '' : String(val),
    sev: sev || 'info',
    desc: desc || ''
  };
  sessionEvents.unshift(ev);
  if (sessionEvents.length > MAX_LOG) sessionEvents.pop();
  renderLog();
}

function renderLog() {
  const el = document.getElementById('logList');
  document.getElementById('logCount').innerText = sessionEvents.length;
  if (!sessionEvents.length) {
    el.innerHTML = '<div class="log-item"><span class="log-sev-info">No events recorded yet.</span></div>';
    return;
  }
  el.innerHTML = sessionEvents.slice(0, 60).map(e => {
    const t = e.ts.slice(11, 19);
    const cls = e.sev === 'crit' ? 'log-sev-crit' : (e.sev === 'warn' ? 'log-sev-warn' : 'log-sev-info');
    return `<div class="log-item"><span class="${cls}">[${t}] ${e.name}${e.val ? ' (' + e.val + ')' : ''}</span><span class="log-sev-info">${e.cat}</span></div>`;
  }).join('');
}

function clearSessionLog() {
  sessionEvents.length = 0;
  renderLog();
}

async function labCmd(q, label) {
  try {
    const res = await fetch('/lab?' + q);
    if (!res.ok) {
      addEvent('DIAGNOSTIC', label + ' Blocked', res.status, 'warn', 'Blocked by active safety alert or Autonomous mode.');
      return;
    }
    if (q.startsWith('servo=')) diagResults.servo = label;
    if (q.startsWith('ping=')) diagResults.ultrasonic = label;
    if (q.startsWith('led=')) diagResults.led = label;
    if (q.startsWith('buzz=')) diagResults.buzzer = label;
    addEvent('DIAGNOSTIC', label, 'OK', 'info', 'Executed ' + label);
  } catch (e) {
    addEvent('FAULT', label + ' Failed', 'OFFLINE', 'warn', 'ESP32 unreachable');
  }
}

function exportLog(fmt) {
  const now = new Date().toISOString();
  const payload = {
    project: 'AAROH Rover Diagnostics',
    exportedAt: now,
    sessionStart: sessionStart,
    systemStatus: lastTelemetry ? { mode: lastTelemetry.mode, robot: lastTelemetry.robot, warning: lastTelemetry.warning, lab: lastTelemetry.lab === 1 ? 'ACTIVE — MOTORS LOCKED' : 'INACTIVE', leftPwm: lastTelemetry.leftPwm, rightPwm: lastTelemetry.rightPwm } : 'DISCONNECTED',
    diagnosticResults: diagResults,
    sensorStatus: lastTelemetry ? {
      gasFiltered: lastTelemetry.gas,
      gasRaw: lastTelemetry.gasRaw,
      gasThreshold: lastTelemetry.threshold,
      flameDigital: lastTelemetry.flameRaw,
      flameStatus: lastTelemetry.flame,
      distanceCm: lastTelemetry.dist,
      echoUs: lastTelemetry.echoUs,
      echoValid: lastTelemetry.echoValid === 1
    } : null,
    events: sessionEvents
  };

  let content = '', mime = '', ext = '';
  if (fmt === 'json') {
    content = JSON.stringify(payload, null, 2);
    mime = 'application/json';
    ext = 'json';
  } else {
    const lines = [
      'AAROH ROVER — SESSION DIAGNOSTIC REPORT',
      'Exported: ' + now,
      'Session Start: ' + sessionStart,
      'System Status: ' + (lastTelemetry ? `${lastTelemetry.mode} | ${lastTelemetry.robot} | ${lastTelemetry.warning} | Lab: ${lastTelemetry.lab === 1 ? 'ACTIVE — MOTORS LOCKED' : 'inactive'} | Motor PWM L/R: ${lastTelemetry.leftPwm}/${lastTelemetry.rightPwm}` : 'DISCONNECTED'),
      '',
      '--- DIAGNOSTIC TEST RESULTS ---',
      'Servo: ' + diagResults.servo,
      'Ultrasonic: ' + diagResults.ultrasonic,
      'MQ-2 Gas: ' + diagResults.mq2,
      'Flame: ' + diagResults.flame,
      'LED: ' + diagResults.led,
      'Buzzer: ' + diagResults.buzzer,
      '',
      '--- EVENT TIMELINE (' + sessionEvents.length + ') ---'
    ];
    sessionEvents.forEach(e => {
      lines.push(`[${e.ts}] [${e.sev.toUpperCase()}] [${e.cat}] ${e.name}${e.val ? ' = ' + e.val : ''} — ${e.desc}`);
    });
    content = lines.join('\n');
    mime = 'text/plain';
    ext = 'txt';
  }

  const blob = new Blob([content], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = 'aaroh-report-' + now.slice(0, 19).replace(/[:T]/g, '-') + '.' + ext;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

let settingsInit = false;
let safeDistLimit = 40;
let radarRangeCm = 200;
let everConnected = false;
let failCount = 0;
let estopActive = false;

const canvas = document.getElementById('radar');
const ctx = canvas.getContext('2d');
let radarAngle = 90;
let prevSweepAngle = 90;
let radarMode = 'MANUAL';
let radarScanRange = 170;
const radarBlips = {};
let lastRadarSampleKey = '';

function cssVar(name) {
  return getComputedStyle(rootEl).getPropertyValue(name).trim();
}

function updateRadarBlip(cmdAngle, measAngle, distCm, valid) {
  radarAngle = cmdAngle;
  const a = Math.max(5, Math.min(175, Math.round(measAngle)));
  const good = valid && distCm > 0 && distCm <= 400.0;
  const sampleKey = a + ':' + (good ? distCm.toFixed(1) : 'X');
  if (sampleKey === lastRadarSampleKey) return;
  lastRadarSampleKey = sampleKey;
  if (good) radarBlips[a] = { dist: distCm, seenAt: performance.now() };
  else delete radarBlips[a];
}

function renderRadar() {
  const w = canvas.width, h = canvas.height;
  const cx = w / 2, cy = h - 12;
  const maxR = h - 26;
  const maxCm = radarRangeCm;

  const ringCol = cssVar('--radar-ring');
  const cautCol = cssVar('--radar-caution');
  const lblCol = cssVar('--radar-label');
  const beamCol = cssVar('--radar-beam');
  const glowCol = cssVar('--radar-beam-glow');
  const normRgb = cssVar('--blip-normal');
  const dangRgb = cssVar('--blip-danger');

  ctx.clearRect(0, 0, w, h);

  // Radar visual range is independent of the obstacle safety threshold.
  const ringStep = maxCm <= 100 ? 20 : 50;
  for (let cm = ringStep; cm <= maxCm; cm += ringStep) {
    const r = (cm / maxCm) * maxR;
    ctx.beginPath();
    ctx.arc(cx, cy, r, Math.PI + (5 * Math.PI / 180), Math.PI * 2 - (5 * Math.PI / 180), false);
    ctx.strokeStyle = cm === safeDistLimit ? cautCol : ringCol;
    ctx.lineWidth = 1;
    ctx.stroke();

    ctx.fillStyle = lblCol;
    ctx.font = '10px -apple-system, sans-serif';
    ctx.textAlign = 'left';
    ctx.fillText(cm + 'cm', cx + 4, cy - r + 10);
  }

  // Radials for calibrated 170-degree hardware scan (5, 45, 90, 135, 175)
  [5, 45, 90, 135, 175].forEach(a => {
    const rad = (a * Math.PI) / 180;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(rad) * maxR, cy - Math.sin(rad) * maxR);
    ctx.strokeStyle = ringCol;
    ctx.lineWidth = 1;
    ctx.stroke();

    ctx.fillStyle = lblCol;
    ctx.textAlign = 'center';
    ctx.fillText(a + '°', cx + Math.cos(rad) * (maxR + 11), cy - Math.sin(rad) * (maxR + 11) + 3);
  });

  // Show real range returns as separate, fading points. Hide points outside
  // the selected scale instead of clamping them to the radar edge.
  const samples = Object.keys(radarBlips).map(key => ({ angle: Number(key), ...radarBlips[key] })).sort((a,b) => a.angle-b.angle);
  for (const sample of samples) {
    const b=sample;
    const age=performance.now()-b.seenAt;
    const fadeStartMs=400, expireMs=1400;
    if(age>=expireMs){ delete radarBlips[sample.angle]; continue; }
    if(b.dist>maxCm) continue;
    const opacity=1-Math.max(0,(age-fadeStartMs)/(expireMs-fadeStartMs));
    const rad = (sample.angle * Math.PI) / 180;
    const dr = (b.dist / maxCm) * maxR;
    const ox = cx + Math.cos(rad) * dr;
    const oy = cy - Math.sin(rad) * dr;
    const rgb = b.dist <= safeDistLimit ? dangRgb : normRgb;

    ctx.beginPath();
    ctx.arc(ox, oy, 3 + opacity * 2, 0, Math.PI * 2);
    ctx.fillStyle = `rgba(${rgb}, ${(opacity * 0.95).toFixed(2)})`;
    ctx.fill();
  }

  // AUTO keeps the physical sensor pointed forward for safe driving. Animate
  // only the display beam in that mode; obstacle dots remain real readings.
  let displayAngle = radarAngle;
  if (radarMode === 'AUTO') {
    const half = Math.max(10, Math.min(85, radarScanRange / 2));
    const cycle = (performance.now() % 4200) / 4200;
    const triangle = cycle < 0.5 ? cycle * 2 : (1 - cycle) * 2;
    displayAngle = 90 - half + triangle * half * 2;
  }
  const beamRad = (Math.max(5, Math.min(175, displayAngle)) * Math.PI) / 180;
  const bx = cx + Math.cos(beamRad) * maxR;
  const by = cy - Math.sin(beamRad) * maxR;

  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(bx, by);
  ctx.strokeStyle = glowCol;
  ctx.lineWidth = 5;
  ctx.stroke();

  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(bx, by);
  ctx.strokeStyle = beamCol;
  ctx.lineWidth = 2;
  ctx.stroke();

  ctx.beginPath();
  ctx.arc(cx, cy, 3.5, 0, Math.PI * 2);
  ctx.fillStyle = beamCol;
  ctx.fill();

  requestAnimationFrame(renderRadar);
}

function setConnState(state) {
  const dot = document.getElementById('connDot');
  const txt = document.getElementById('connText');
  dot.className = 'conn-dot ' + state;
  if (state === 'connected') txt.innerText = 'CONNECTED';
  else if (state === 'reconnecting') txt.innerText = 'RECONNECTING';
  else if (state === 'disconnected') txt.innerText = 'DISCONNECTED';
  else txt.innerText = 'CONNECTING';
  if (state && state !== prevConn) {
    prevConn = state;
    if (state === 'connected') addEvent('SYSTEM', 'Connected', 'AP Local', 'info', 'ESP32 telemetry connected');
    else if (state === 'disconnected') addEvent('SYSTEM', 'Disconnected', '', 'warn', 'Lost connection to ESP32');
  }
}

let polling = false;
async function refresh() {
  if (polling) return;
  polling = true;
  try {
    const res = await fetch('/data');
    if (!res.ok) throw new Error();
    const d = await res.json();

    everConnected = true;
    failCount = 0;
    setConnState('connected');

    if (d.safeDist) safeDistLimit = d.safeDist;
    if (d.radarRange) { radarRangeCm=d.radarRange; document.getElementById('selRadar').value=d.radarRange; }
    if (d.scanRange) { radarScanRange=d.scanRange; document.getElementById('selScan').value=d.scanRange; }
    radarMode = d.mode === 'AUTO' ? 'AUTO' : 'MANUAL';

    document.getElementById('gas').innerText = d.gas;
    const gSub = document.getElementById('gasSub');
    if (d.warning === 'GAS WARNING') { gSub.innerText = 'Warning'; gSub.className = 's-status crit'; }
    else if (d.warning === 'GAS SENSOR WARMING') { gSub.innerText = 'Warming'; gSub.className = 's-status warn'; }
    else { gSub.innerText = 'Normal'; gSub.className = 's-status ok'; }

    const fEl = document.getElementById('flame');
    const fSub = document.getElementById('flameSub');
    if (d.flame === 'DETECTED') { fEl.innerText = 'Alert'; fSub.innerText = 'Detected'; fSub.className = 's-status crit'; }
    else { fEl.innerText = 'Clear'; fSub.innerText = 'Safe'; fSub.className = 's-status ok'; }

    const dv = parseFloat(d.dist);
    const distEl = document.getElementById('dist');
    const dSub = document.getElementById('distSub');
    const noEcho = isNaN(dv) || dv >= 399.5;
    if (isNaN(dv)) {
      distEl.innerText = '---';
      dSub.innerText = 'Invalid';
      dSub.className = 's-status';
    } else if (noEcho) {
      distEl.innerText = '—';
      dSub.innerText = 'Unknown · No Echo';
      dSub.className = 's-status warn';
    } else {
      distEl.innerText = dv.toFixed(0) + ' cm';
      if (dv <= safeDistLimit) { dSub.innerText = 'Blocked'; dSub.className = 's-status crit'; }
      else { dSub.innerText = 'Clear'; dSub.className = 's-status ok'; }
    }

    const ang = d.angle !== undefined ? d.angle : 90;
    const mAng = d.measAngle !== undefined ? d.measAngle : ang;
    const echoOk = (d.echoValid === 1);
    const rText = echoOk ? dv.toFixed(0) + ' cm' : 'No Echo';
    document.getElementById('radarRead').innerText = radarMode === 'AUTO'
      ? 'AUTO · FRONT SENSOR · ' + rText
      : ang + '° · ' + (echoOk && dv > radarRangeCm ? rText + ' · Off scale' : rText);
    updateRadarBlip(ang, mAng, dv, echoOk);

    document.getElementById('btnManual').className = 'mode-btn' + (d.mode === 'MANUAL' ? ' active' : '');
    document.getElementById('btnAuto').className = 'mode-btn' + (d.mode === 'AUTO' ? ' active' : '');

    const stEl = document.getElementById('robotState');
    if (estopActive && d.robot === 'STOPPED') {
      stEl.innerText = 'EMERGENCY STOP';
      stEl.className = 'state-bar estop';
    } else if (d.lab === 1) {
      estopActive = false;
      stEl.innerText = 'EXIT AAROH LAB TO DRIVE';
      stEl.className = 'state-bar warn';
    } else {
      estopActive = false;
      stEl.innerText = (d.mode === 'AUTO' && d.robot === 'STOPPED') ? 'AUTONOMOUS' : d.robot;
      stEl.className = 'state-bar';
    }

    lastTelemetry = d;
    if (prevMode && prevMode !== d.mode) addEvent('MODE', 'Mode Changed', d.mode, 'info', 'Switched to ' + d.mode);
    prevMode = d.mode;
    if (prevRobot && prevRobot !== d.robot) addEvent('MOTOR', 'Drive State', d.robot, 'info', 'Motor state: ' + d.robot);
    prevRobot = d.robot;
    if (prevWarn !== d.warning) {
      if (d.warning === 'GAS WARNING' || d.warning === 'FLAME WARNING') {
        addEvent('SAFETY', d.warning, d.warning === 'GAS WARNING' ? d.gas : 'ACTIVE', 'crit', 'Safety alert triggered');
      }
      prevWarn = d.warning;
    }
    if (d.echoValid !== undefined && prevEchoValid !== d.echoValid) {
      const nowMs = Date.now();
      if (d.echoValid === 0 && nowMs - lastEchoLogTs > 5000) {
        lastEchoLogTs = nowMs;
        addEvent('SENSOR', 'Ultrasonic No Echo', 'TIMEOUT', 'warn', 'HC-SR04 returned no echo');
      }
      prevEchoValid = d.echoValid;
    }

    // Update Lab UI
    const autoOwned = (d.mode === 'AUTO');
    const labNote = document.getElementById('labModeNote');
    if (autoOwned) { labNote.innerText = 'AUTO owns Servo'; labNote.className = 'lab-badge warn'; }
    else if (d.lab === 1) { labNote.innerText = 'Lab Active'; labNote.className = 'lab-badge ok'; }
    else { labNote.innerText = 'Ready'; labNote.className = 'lab-badge'; }

    document.querySelectorAll('.lab-srv').forEach(b => b.disabled = autoOwned);
    document.querySelectorAll('.lab-act').forEach(b => b.disabled = (d.warning === 'GAS WARNING' || d.warning === 'FLAME WARNING'));

    const srvNames = ['Idle', 'Center', 'Left', 'Right', 'Sweep'];
    document.getElementById('labServoAng').innerText = ang + '° / ' + mAng + '°';
    document.getElementById('labServoCmd').innerText = d.servoCmd || 'INIT';
    document.getElementById('labServoAtt').innerText = d.servoAtt === 1 ? 'Attached (GPIO 19)' : 'Detached';
    document.getElementById('labServoState').innerText = 'Cmd ' + ang + '° · ' + (autoOwned ? 'Locked (AUTO)' : (srvNames[d.labServo || 0] || 'Idle'));

    document.getElementById('labDist').innerText = echoOk ? dv.toFixed(1) + ' cm' : 'NO ECHO';
    document.getElementById('labEchoUs').innerText = (d.echoUs !== undefined ? d.echoUs : 0) + ' µs';
    const eBadge = document.getElementById('labEchoState');
    eBadge.innerText = echoOk ? 'VALID' : 'NO ECHO / TIMEOUT';
    eBadge.className = 'lab-badge ' + (echoOk ? 'ok' : 'warn');
    if (activeTab === 'lab') {
      distHistory.unshift(echoOk ? dv.toFixed(1) + 'cm' : 'TIMEOUT');
      if (distHistory.length > 6) distHistory.pop();
      document.getElementById('labDistHist').innerHTML = distHistory.map(x => `<span class="hist-chip">${x}</span>`).join('');
      diagResults.ultrasonic = echoOk ? dv.toFixed(1) + ' cm (VALID)' : 'NO ECHO / TIMEOUT';
    }

    document.getElementById('labGasRaw').innerText = d.gasRaw !== undefined ? d.gasRaw : '---';
    document.getElementById('labGasFilt').innerText = d.gas;
    document.getElementById('labGasThresh').innerText = d.threshold;
    const lgb = document.getElementById('labGasState');
    lgb.innerText = d.warning === 'GAS WARNING' ? 'WARNING' : (d.warning === 'GAS SENSOR WARMING' ? 'WARMING' : 'NORMAL');
    lgb.className = 'lab-badge ' + (d.warning === 'GAS WARNING' ? 'crit' : (d.warning === 'GAS SENSOR WARMING' ? 'warn' : 'ok'));
    diagResults.mq2 = `Raw ${d.gasRaw}, Filtered ${d.gas} (${lgb.innerText})`;

    const fActive = (d.flame === 'DETECTED');
    document.getElementById('labFlameRaw').innerText = d.flameRaw === 0 ? 'LOW (Active)' : 'HIGH (Clear)';
    const lfb = document.getElementById('labFlameState');
    lfb.innerText = fActive ? 'FLAME DETECTED' : 'CLEAR';
    lfb.className = 'lab-badge ' + (fActive ? 'crit' : 'ok');
    diagResults.flame = lfb.innerText;

    const ledNames = ['Off', 'ON', 'Blinking'];
    const buzzNames = ['Off', 'Beep', 'Repeating'];
    document.getElementById('labLedState').innerText = ledNames[d.labLed || 0] || 'Off';
    document.getElementById('labBuzzState').innerText = buzzNames[d.labBuzz || 0] || 'Off';

    if (!settingsInit && d.safeDist !== undefined) {
      settingsInit = true;
      document.getElementById('rngSafe').value = d.safeDist;
      document.getElementById('valSafe').innerText = d.safeDist + ' cm';
      document.getElementById('rngSpeed').value = d.maxSpeed;
      document.getElementById('valSpeed').innerText = d.maxSpeed;
      document.getElementById('rngTurn').value = d.turnSpeed;
      document.getElementById('valTurn').innerText = d.turnSpeed;
      document.getElementById('rngGas').value = d.threshold;
      document.getElementById('valGas').innerText = d.threshold;
      document.getElementById('swSweep').checked = (d.sweep === 1);
      document.getElementById('swBrake').checked = (d.brake === 1);
      document.getElementById('swBuzz').checked = (d.buzz === 1);
    }
  } catch (e) {
    failCount++;
    setConnState(everConnected && failCount < 4 ? 'reconnecting' : (everConnected ? 'disconnected' : ''));
    if (failCount >= 3) {
      document.getElementById('gasSub').innerText = 'Stale';
      document.getElementById('gasSub').className = 's-status';
      document.getElementById('flameSub').innerText = 'Stale';
      document.getElementById('flameSub').className = 's-status';
      document.getElementById('distSub').innerText = 'Stale';
      document.getElementById('distSub').className = 's-status';
      document.getElementById('robotState').innerText = 'DISCONNECTED';
      document.getElementById('robotState').className = 'state-bar';
    }
  } finally {
    polling = false;
    setTimeout(refresh, 120);
  }
}

function send(c) {
  if (c !== 'S') estopActive = false;
  const request = async () => {
    try {
      const res = await fetch('/cmd?v=' + c, { cache: 'no-store' });
      if (!res.ok) {
        const st = document.getElementById('robotState');
        st.innerText = await res.text(); st.className = 'state-bar warn';
      }
    } catch (e) {
      const st = document.getElementById('robotState');
      st.innerText = 'CONTROL CONNECTION LOST'; st.className = 'state-bar warn';
    }
  };
  motorCommandChain = motorCommandChain.then(request, request);
  return motorCommandChain;
}

async function setMode(m) {
  estopActive = false;
  try { await fetch('/mode?v=' + m); } catch (e) {}
}

async function estop() {
  try {
    const res = await fetch('/estop');
    if (res.ok) {
      estopActive = true;
      addEvent('SAFETY', 'Emergency Stop', 'CONFIRMED', 'crit', 'E-STOP activated by user');
      const stEl = document.getElementById('robotState');
      stEl.innerText = 'EMERGENCY STOP';
      stEl.className = 'state-bar estop';
    }
  } catch (e) {}
}

async function saveSetting(k, v) {
  try {
    const res = await fetch('/settings?' + k + '=' + v);
    if (res.ok) {
      const t = document.getElementById('saveToast');
      t.classList.add('show');
      setTimeout(() => t.classList.remove('show'), 1200);
    }
  } catch (e) {}
}

let activeCmd = null;
let holdTimer = null;
let motorCommandChain = Promise.resolve();

function clearHold() {
  if (holdTimer) { clearInterval(holdTimer); holdTimer = null; }
  activeCmd = null;
}

document.querySelectorAll('.key[data-cmd]').forEach(btn => {
  const cmd = btn.getAttribute('data-cmd');
  const start = (e) => {
    e.preventDefault();
    clearHold();
    activeCmd = cmd;
    btn.classList.add('pressed');
    send(cmd);
    holdTimer = setInterval(() => {
      if (activeCmd) send(activeCmd);
    }, 350);
  };
  const stop = (e) => {
    e.preventDefault();
    if (btn.classList.contains('pressed')) {
      btn.classList.remove('pressed');
      clearHold();
      send('S');
    }
  };
  btn.addEventListener('pointerdown', start);
  btn.addEventListener('pointerup', stop);
  btn.addEventListener('pointerleave', stop);
  btn.addEventListener('pointercancel', stop);
});

requestAnimationFrame(renderRadar);
refresh();
</script>
</body>
</html>
)rawliteral";

// =======================================================
// 24. WEB SERVER
// =======================================================

void setupWebServer() {

  // MAIN DASHBOARD

  server.on("/", HTTP_GET, []() {

    server.send_P(
      200,
      "text/html",
      dashboard
    );

  });

  // SENSOR DATA (zero-allocation stack buffer for minimal latency)

  server.on("/data", HTTP_GET, []() {

    lastDashboardContact = millis();
    char buf[600];
    snprintf(
      buf,
      sizeof(buf),
      "{\"gas\":%d,\"threshold\":%d,\"flame\":\"%s\",\"warning\":\"%s\",\"mode\":\"%s\",\"robot\":\"%s\",\"angle\":%d,\"measAngle\":%d,\"servoCmd\":\"%s\",\"servoAtt\":%d,\"dist\":%.1f,\"safeDist\":%.0f,\"maxSpeed\":%d,\"turnSpeed\":%d,\"sweep\":%d,\"brake\":%d,\"buzz\":%d,\"gasRaw\":%d,\"echoUs\":%lu,\"echoValid\":%d,\"flameRaw\":%d,\"lab\":%d,\"labServo\":%d,\"labLed\":%d,\"labBuzz\":%d,\"scanRange\":%d,\"radarRange\":%d,\"leftPwm\":%d,\"rightPwm\":%d,\"autoTurnDeg\":%d}",
      gasValue,
      GAS_THRESHOLD,
      flameWarning ? "DETECTED" : "NORMAL",
      warningStatus.c_str(),
      automaticMode ? "AUTO" : "MANUAL",
      robotStatus.c_str(),
      currentServoAngle,
      lastMeasuredAngle,
      lastServoCmdLabel,
      scanner.attached() ? 1 : 0,
      currentDistance,
      SAFE_DISTANCE,
      MAX_SPEED,
      TURN_SPEED,
      radarSweepEnabled ? 1 : 0,
      manualSafetyStop ? 1 : 0,
      buzzerEnabled ? 1 : 0,
      gasRawValue,
      lastEchoMicros,
      echoTimeout ? 0 : 1,
      flameValue,
      labActive ? 1 : 0,
      labServoMode,
      labLedMode,
      labBuzzerMode,
      scanRange,
      radarRange,
      currentLeft,
      currentRight,
      lastAutoTurnAngle
    );

    server.send(200, "application/json", buf);

  });

  // MANUAL CONTROL

  server.on("/cmd", HTTP_GET, []() {

    String command = server.arg("v");

    if (systemWarning) {

      stopMotors();

      server.send(
        403,
        "text/plain",
        "Movement blocked: warning active"
      );

      return;
    }

    if (labActive) {

      stopMotors();

      server.send(
        403,
        "text/plain",
        "Exit AAROH Lab before driving"
      );

      return;
    }

    if (automaticMode) {

      server.send(
        403,
        "text/plain",
        "Switch to MANUAL mode first"
      );

      return;
    }

    if (command == "F") {

      if (manualSafetyStop && evaluateObstacles().centerBlocked) {

        stopMotors();

        server.send(
          403,
          "text/plain",
          "Blocked: obstacle ahead"
        );

        return;
      }

      lastManualCmdTime = millis();
      moveForward();

    }

    else if (command == "B") {

      lastManualCmdTime = millis();
      moveBackward();

    }

    else if (command == "L") {

      lastManualCmdTime = millis();
      lastDirection = "LEFT";
      robotStatus = "TURNING LEFT";
      setDrive(-MANUAL_TURN_SPEED, MANUAL_TURN_SPEED, true);

    }

    else if (command == "R") {

      lastManualCmdTime = millis();
      lastDirection = "RIGHT";
      robotStatus = "TURNING RIGHT";
      setDrive(MANUAL_TURN_SPEED, -MANUAL_TURN_SPEED, true);

    }

    else if (command == "S") {

      stopMotors();

    }

    else {

      server.send(
        400,
        "text/plain",
        "Invalid command"
      );

      return;
    }

    server.send(
      200,
      "text/plain",
      "OK"
    );

  });

  // MODE CONTROL

  server.on("/mode", HTTP_GET, []() {

    String mode = server.arg("v");

    if (mode == "AUTO") {

      stopLabTests();

      automaticMode = true;
      autoUTurnConsumed = false;
      lastDashboardContact = millis();
      setScannerAngle(CENTER_ANGLE, "AUTO_CENTER");
      stopMotors();

    }

    else if (mode == "MANUAL") {

      stopLabTests();

      automaticMode = false;
      autoUTurnConsumed = false;
      stopMotors();

    }

    else {

      server.send(
        400,
        "text/plain",
        "Invalid mode"
      );

      return;
    }

    server.send(
      200,
      "text/plain",
      "MODE UPDATED"
    );

  });

  // EMERGENCY STOP

  server.on("/estop", HTTP_GET, []() {

    stopLabTests();

    automaticMode = false;
    autoUTurnConsumed = false;

    stopMotors();

    server.send(
      200,
      "text/plain",
      "E-STOP"
    );

  });

  // AAROH LAB DIAGNOSTICS

  server.on("/lab", HTTP_GET, []() {

    if (server.hasArg("exit") && server.arg("exit").toInt() == 1) {
      stopLabTests();
      server.send(200, "application/json", "{\"ok\":true,\"lab\":0}");
      return;
    }

    if (server.hasArg("enter") && server.arg("enter").toInt() == 1) {
      if (automaticMode) {
        server.send(403, "application/json", "{\"ok\":false,\"err\":\"Autonomous mode active\"}");
        return;
      }
      stopMotors();
      labActive = true;
      server.send(200, "application/json", "{\"ok\":true,\"lab\":1}");
      return;
    }

    if (!labActive) {
      if (automaticMode) {
        server.send(403, "application/json", "{\"ok\":false,\"err\":\"Autonomous mode active\"}");
        return;
      }
      stopMotors();
      labActive = true;
    }

    if (server.hasArg("servo")) {
      if (automaticMode) {
        server.send(403, "application/json", "{\"ok\":false,\"err\":\"Servo owned by Autonomous mode\"}");
        return;
      }
      String s = server.arg("servo");
      if (s == "center") { labServoMode = 1; labServoTarget = CENTER_ANGLE; lastServoCmdLabel = "LAB_CENTER"; }
      else if (s == "left") { labServoMode = 2; labServoTarget = LEFT_ANGLE; lastServoCmdLabel = "LAB_LEFT"; }
      else if (s == "right") { labServoMode = 3; labServoTarget = RIGHT_ANGLE; lastServoCmdLabel = "LAB_RIGHT"; }
      else if (s == "sweep") { labServoMode = 4; lastServoCmdLabel = "LAB_SWEEP"; }
      else if (s == "stop") { labServoMode = 1; labServoTarget = CENTER_ANGLE; lastServoCmdLabel = "LAB_STOP"; }
      else { server.send(400, "application/json", "{\"ok\":false,\"err\":\"Invalid servo command\"}"); return; }
    }

    if (server.hasArg("led")) {
      if (systemWarning) {
        server.send(403, "application/json", "{\"ok\":false,\"err\":\"Safety alert active\"}");
        return;
      }
      String l = server.arg("led");
      if (l == "on") { labLedMode = 1; digitalWrite(LED_PIN, HIGH); }
      else if (l == "off") { labLedMode = 0; digitalWrite(LED_PIN, LOW); }
      else if (l == "blink") { labLedMode = 2; labLedEndTime = millis() + 2000; labLedToggleTime = millis(); labLedState = true; digitalWrite(LED_PIN, HIGH); }
      else { server.send(400, "application/json", "{\"ok\":false,\"err\":\"Invalid led command\"}"); return; }
    }

    if (server.hasArg("buzz")) {
      if (systemWarning) {
        server.send(403, "application/json", "{\"ok\":false,\"err\":\"Safety alert active\"}");
        return;
      }
      String b = server.arg("buzz");
      if (b == "beep") { labBuzzerMode = 1; labBuzzerEndTime = millis() + 250; digitalWrite(BUZZER_PIN, HIGH); }
      else if (b == "repeat") { labBuzzerMode = 2; labBuzzerEndTime = millis() + 1200; labBuzzerToggleTime = millis(); labBuzzerPinState = true; digitalWrite(BUZZER_PIN, HIGH); }
      else if (b == "stop") { labBuzzerMode = 0; labBuzzerPinState = false; digitalWrite(BUZZER_PIN, LOW); }
      else { server.send(400, "application/json", "{\"ok\":false,\"err\":\"Invalid buzzer command\"}"); return; }
    }

    if (server.hasArg("ping")) {
      centerDistance = getDistance();
    }

    server.send(200, "application/json", "{\"ok\":true}");

  });

  // LIVE SETTINGS

  server.on("/settings", HTTP_GET, []() {

    if (server.hasArg("scan")) scanRange=constrain(server.arg("scan").toInt(),90,170);
    if (server.hasArg("radar")) radarRange=constrain(server.arg("radar").toInt(),50,300);

    if (server.hasArg("safe")) {
      SAFE_DISTANCE = constrain(server.arg("safe").toFloat(), 40.0, 100.0);
    }
    if (server.hasArg("gas")) {
      GAS_THRESHOLD = constrain(server.arg("gas").toInt(), 800, 3800);
    }
    if (server.hasArg("speed")) {
      MAX_SPEED = constrain(server.arg("speed").toInt(), 100, 255);
      REVERSE_SPEED = MAX_SPEED;
    }
    if (server.hasArg("turn")) {
      TURN_SPEED = constrain(server.arg("turn").toInt(), 120, 255);
    }
    if (server.hasArg("sweep")) {
      radarSweepEnabled = (server.arg("sweep").toInt() == 1);
      if (!radarSweepEnabled) {
        setScannerAngle(CENTER_ANGLE);
      }
    }
    if (server.hasArg("brake")) {
      manualSafetyStop = (server.arg("brake").toInt() == 1);
    }
    if (server.hasArg("buzz")) {
      buzzerEnabled = (server.arg("buzz").toInt() == 1);
    }

    server.send(200, "application/json", "{\"ok\":true}");

  });

  server.begin();

  Serial.println("Web server started");
}

// =======================================================
// 25. SETUP
// =======================================================

void setup() {

  Serial.begin(115200);
  randomSeed((uint32_t)esp_random());

  startupTime = millis();

  // SENSOR PINS

  pinMode(MQ2_PIN, INPUT);

  pinMode(FLAME_PIN, INPUT);

  pinMode(TRIG_PIN, OUTPUT);

  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  // WARNING PINS

  pinMode(BUZZER_PIN, OUTPUT);

  pinMode(LED_PIN, OUTPUT);

  digitalWrite(BUZZER_PIN, LOW);

  digitalWrite(LED_PIN, LOW);

  // ADC

  analogReadResolution(12);

  // MOTORS

  initializeMotors();

  // SERVO

  ESP32PWM::allocateTimer(3);

  scanner.setPeriodHertz(50);

  scanner.attach(
    SERVO_PIN,
    SERVO_MIN_US,
    SERVO_MAX_US
  );

  scanner.write(CENTER_ANGLE);

  // WIFI ACCESS POINT

  WiFi.mode(WIFI_AP);

  WiFi.softAP(
    WIFI_SSID,
    WIFI_PASSWORD
  );

  Serial.println();

  Serial.println("================================");

  Serial.println(" AAROH Autonomous Environmental Monitoring Rover");
  Serial.print(" Firmware version: ");
  Serial.println(AAROH_VERSION);

  Serial.println(" ESP32 CORE 2.0.17");

  Serial.println("================================");

  Serial.print("WiFi Name: ");

  Serial.println(WIFI_SSID);

  Serial.print("Dashboard IP: ");

  Serial.println(WiFi.softAPIP());

  setupWebServer();

  Serial.println("System initialized");

  Serial.println("MQ-2 warm-up: 15 seconds");

  Serial.println("Autonomous navigation ready");

}

// =======================================================
// 26. MAIN LOOP
// =======================================================

void loop() {

  // WEB SERVER

  server.handleClient();

  // SENSOR MONITORING

  if (millis() - lastSensorRead >= 250) {

    lastSensorRead = millis();

    readSensors();

    Serial.print("Gas: ");

    Serial.print(gasValue);

    Serial.print(" | Flame: ");

    Serial.print(flameWarning);

    Serial.print(" | Warning: ");

    Serial.print(warningStatus);

    Serial.print(" | Robot: ");

    Serial.print(robotStatus);

    Serial.print(" | Dist: ");
    Serial.print(currentDistance, 1);
    Serial.print("cm (");
    Serial.print(lastEchoMicros);
    Serial.print("us) | Left PWM: ");

    Serial.print(currentLeft);

    Serial.print(" | Right PWM: ");

    Serial.println(currentRight);

  }

  // WARNING SYSTEM

  updateWarning();

  // MOTOR RAMPING

  updateMotorRamp();

  // LAB DIAGNOSTICS

  updateLabDiagnostics();

  // SMOOTH RADAR SWEEP (ALWAYS ACTIVE IN MANUAL & AUTO WHEN ENABLED, PAUSED IN LAB)

  if (!systemWarning && !labActive && !automaticMode && radarSweepEnabled) {
    updateRadarSweep();
  }

  // AUTO heartbeat loss stops motion and returns control to MANUAL.
  if (automaticMode && millis() - lastDashboardContact > AUTO_LINK_TIMEOUT_MS) {
    automaticMode = false;
    autoUTurnConsumed = false;
    stopMotors();
    robotStatus = "CONNECTION LOST";
  }

  // AUTONOMOUS NAVIGATION

  if (automaticMode && !systemWarning) {

    if (millis() - lastNavCheck >= 100) {

      lastNavCheck = millis();

      autonomousNavigation();

    }

  }

  // MANUAL MODE: KEEP DISTANCE FRESH & ENFORCE SAFETY OVERRIDE + DEAD-MAN TIMEOUT

  if (!automaticMode && !systemWarning) {

    if (!labActive && !radarSweepEnabled && millis() - lastNavCheck >= 150) {
      lastNavCheck = millis();
      float d = getDistance();
      bool ok = !echoTimeout && (d > 0.0 && d <= 400.0);
      centerDistance = ok ? d : -1;
      centerValid = ok;
      centerMeasMs = millis();
    }
    if (labActive && millis() - lastNavCheck >= 200) {
      lastNavCheck = millis();
      getDistance();
    }

    if (manualSafetyStop && evaluateObstacles().centerBlocked && lastDirection == "FORWARD") {

      stopMotors();

      Serial.println("MANUAL SAFETY STOP: OBSTACLE AHEAD");

    }

    if (isMoving && millis() - lastManualCmdTime > 900) {

      stopMotors();

      Serial.println("MANUAL SAFETY STOP: COMMAND TIMEOUT");

    }

  }

  // MANUAL EMERGENCY STOP

  if (!automaticMode && systemWarning) {

    stopMotors();

  }

  delay(1);
}

// =======================================================
// END OF PROGRAM
// =======================================================
