#include <AFMotor.h>
#include <Servo.h>

// =====================================================
// MOTORS: HW-130 / Adafruit Motor Shield V1
// =====================================================
AF_DCMotor motor1(1);
AF_DCMotor motor2(2);
AF_DCMotor motor3(3);
AF_DCMotor motor4(4);

// =====================================================
// SERVOS: SERVO_1 = D10, SERVO_2 = D9
// =====================================================
Servo servo1;
Servo servo2;

bool servosAttached = false;

int panAngle = 90;
int tiltAngle = 90;

unsigned long lastServoCommand = 0;
unsigned long nextServoLookAt = 0;
unsigned long nextWanderTurnAt = 0;

const int SERVO_STEP = 3;
const int SERVO_PAN_LEFT = 60;
const int SERVO_PAN_RIGHT = 120;
const unsigned long SERVO_STEP_DELAY = 12;
const unsigned long SERVO_IDLE_MS = 800;

// =====================================================
// EXISTING WIRING — UNCHANGED
// =====================================================
const int MQ2_PIN = A0;
const int MQ6_PIN = A1;

const int GREEN_LED = A2;
const int RED_BUZZER = A3;
const int BLUE_LED = 13;

const int TRIG_PIN = 2;
const int FRONT_ECHO = A5;  // HC-SR04 #1: HEAD
const int REAR_ECHO = A4;   // HC-SR04 #2: TAIL

// =====================================================
// TUNING
// =====================================================
const int GAS_THRESHOLD_MQ2 = 400;
const int GAS_THRESHOLD_MQ6 = 400;

const float SAFE_DISTANCE_CM = 45.0;
const int MOTOR_SPEED = 120;         // Autonomous mode speed (unchanged)
const int MANUAL_MOTOR_SPEED = 255;  // Manual mode maximum PWM speed

const unsigned long ECHO_TIMEOUT_US = 30000UL;
const int SENSOR_SAMPLES = 3;

// Normal travel uses short, varied bursts.
const int DRIVE_MIN_MS = 180;
const int DRIVE_MAX_MS = 360;

// Gentle exploratory turns.
const int WANDER_TURN_MIN_MS = 180;
const int WANDER_TURN_MAX_MS = 330;

const int SEARCH_TURN_MIN_MS = 260;
const int SEARCH_TURN_MAX_MS = 360;
const int MAX_SEARCH_TURNS = 8;

// =====================================================
// ROBOT STATE
// =====================================================
//  1 = forward
// -1 = backward

int travelDirection = 1;
int nextTurnDirection = 1;

bool directionChosen = false;
bool autonomousMode = true;
bool gasAlarm = false;

// Manual motion:
//  0 = stop
//  1 = forward
// -1 = backward
//  2 = left
// -2 = right

int manualMotion = 0;

float frontDistance = -1;
float rearDistance = -1;

// =====================================================
// MOTOR CONTROL — AUTONOMOUS MODE
// Keep these functions and their speed unchanged.
// =====================================================
void setMotorSpeeds() {
  motor1.setSpeed(MOTOR_SPEED);
  motor2.setSpeed(MOTOR_SPEED);
  motor3.setSpeed(MOTOR_SPEED);
  motor4.setSpeed(MOTOR_SPEED);
}

void stopMotors() {
  motor1.run(RELEASE);
  motor2.run(RELEASE);
  motor3.run(RELEASE);
  motor4.run(RELEASE);
}

void moveForward() {
  setMotorSpeeds();

  motor1.run(FORWARD);
  motor2.run(FORWARD);
  motor3.run(FORWARD);
  motor4.run(FORWARD);
}

void moveBackward() {
  setMotorSpeeds();

  motor1.run(BACKWARD);
  motor2.run(BACKWARD);
  motor3.run(BACKWARD);
  motor4.run(BACKWARD);
}

void turnLeft() {
  setMotorSpeeds();

  motor1.run(BACKWARD);
  motor2.run(BACKWARD);
  motor3.run(FORWARD);
  motor4.run(FORWARD);
}

void turnRight() {
  setMotorSpeeds();

  motor1.run(FORWARD);
  motor2.run(FORWARD);
  motor3.run(BACKWARD);
  motor4.run(BACKWARD);
}

// =====================================================
// MANUAL MOTOR CONTROL
// Manual mode has its own speed and does not change the
// autonomous-mode MOTOR_SPEED setting.
// =====================================================
void setManualMotorSpeeds() {
  motor1.setSpeed(MANUAL_MOTOR_SPEED);
  motor2.setSpeed(MANUAL_MOTOR_SPEED);
  motor3.setSpeed(MANUAL_MOTOR_SPEED);
  motor4.setSpeed(MANUAL_MOTOR_SPEED);
}

void manualForward() {
  setManualMotorSpeeds();

  motor1.run(FORWARD);
  motor2.run(FORWARD);
  motor3.run(FORWARD);
  motor4.run(FORWARD);
}

void manualBackward() {
  setManualMotorSpeeds();

  motor1.run(BACKWARD);
  motor2.run(BACKWARD);
  motor3.run(BACKWARD);
  motor4.run(BACKWARD);
}

void manualLeft() {
  setManualMotorSpeeds();

  motor1.run(BACKWARD);
  motor2.run(BACKWARD);
  motor3.run(FORWARD);
  motor4.run(FORWARD);
}

void manualRight() {
  setManualMotorSpeeds();

  motor1.run(FORWARD);
  motor2.run(FORWARD);
  motor3.run(BACKWARD);
  motor4.run(BACKWARD);
}

void driveInDirection(int direction) {
  if (direction == 1) {
    moveForward();
  } else {
    moveBackward();
  }
}

// =====================================================
// SERVO CONTROL
// No continuous sweeping.
// The servos move during scheduled look-arounds,
// obstacle searches, or manual servo commands.
// =====================================================
void attachServosIfNeeded() {
  if (servosAttached) return;

  servo1.attach(10);
  servo2.attach(9);

  servo1.write(panAngle);
  servo2.write(tiltAngle);

  servosAttached = true;
}

void moveServosSmoothly(int targetPan, int targetTilt) {
  targetPan = constrain(targetPan, 45, 135);
  targetTilt = constrain(targetTilt, 45, 135);

  attachServosIfNeeded();

  while (panAngle != targetPan ||
         tiltAngle != targetTilt) {

    if (panAngle < targetPan) {
      panAngle = min(panAngle + SERVO_STEP, targetPan);
    } else if (panAngle > targetPan) {
      panAngle = max(panAngle - SERVO_STEP, targetPan);
    }

    if (tiltAngle < targetTilt) {
      tiltAngle = min(tiltAngle + SERVO_STEP, targetTilt);
    } else if (tiltAngle > targetTilt) {
      tiltAngle = max(tiltAngle - SERVO_STEP, targetTilt);
    }

    servo1.write(panAngle);
    servo2.write(tiltAngle);

    delay(SERVO_STEP_DELAY);
  }

  lastServoCommand = millis();
}

void scanServos() {
  // Look left.
  moveServosSmoothly(SERVO_PAN_LEFT, 90);
  delay(140);

  // Look right.
  moveServosSmoothly(SERVO_PAN_RIGHT, 90);
  delay(140);

  // Look slightly down, then up.
  moveServosSmoothly(90, 80);
  delay(140);

  moveServosSmoothly(90, 105);
  delay(140);

  // Return to the neutral position.
  moveServosSmoothly(90, 90);

  lastServoCommand = millis();
}

void serviceServoPower() {
  if (!servosAttached) return;

  if (millis() - lastServoCommand >= SERVO_IDLE_MS) {
    servo1.detach();
    servo2.detach();

    servosAttached = false;
  }
}

void commandServo(int whichServo, int targetAngle) {
  targetAngle = constrain(targetAngle, 0, 180);

  attachServosIfNeeded();

  if (whichServo == 1) {
    panAngle = targetAngle;
    servo1.write(panAngle);
  } else {
    tiltAngle = targetAngle;
    servo2.write(tiltAngle);
  }

  lastServoCommand = millis();
}

// =====================================================
// ULTRASONIC SENSORS
// Both TRIG wires share D2.
// =====================================================
void readSonarsOnce(float &frontCm, float &rearCm) {
  frontCm = -1;
  rearCm = -1;

  // Wait for any previous echo pulse to finish.
  unsigned long clearStart = micros();

  while ((digitalRead(FRONT_ECHO) == HIGH ||
          digitalRead(REAR_ECHO) == HIGH) &&
         micros() - clearStart < 3000UL) {
    // Wait briefly.
  }

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  bool frontRiseSeen = false;
  bool rearRiseSeen = false;
  bool frontDone = false;
  bool rearDone = false;

  unsigned long frontRise = 0;
  unsigned long rearRise = 0;
  unsigned long frontPulse = 0;
  unsigned long rearPulse = 0;

  unsigned long started = micros();

  while (micros() - started < ECHO_TIMEOUT_US) {
    unsigned long now = micros();

    int f = digitalRead(FRONT_ECHO);
    int r = digitalRead(REAR_ECHO);

    if (!frontDone) {
      if (f == HIGH && !frontRiseSeen) {
        frontRise = now;
        frontRiseSeen = true;
      } else if (f == LOW && frontRiseSeen) {
        frontPulse = now - frontRise;
        frontDone = true;
      }
    }

    if (!rearDone) {
      if (r == HIGH && !rearRiseSeen) {
        rearRise = now;
        rearRiseSeen = true;
      } else if (r == LOW && rearRiseSeen) {
        rearPulse = now - rearRise;
        rearDone = true;
      }
    }

    if (frontDone && rearDone) break;
  }

  if (frontDone && frontPulse > 0) {
    frontCm = frontPulse * 0.0343 / 2.0;
  }

  if (rearDone && rearPulse > 0) {
    rearCm = rearPulse * 0.0343 / 2.0;
  }
}

// =====================================================
// SENSOR FILTERING
// Use the minimum valid sample for safety.
// =====================================================
bool validDistance(float distance) {
  return distance >= 2.0 && distance <= 400.0;
}

float minimumValidDistance(float values[], int count) {
  float minimum = -1;

  for (int i = 0; i < count; i++) {
    if (validDistance(values[i])) {
      if (minimum < 0 || values[i] < minimum) {
        minimum = values[i];
      }
    }
  }

  return minimum;
}

void readSonars() {
  float frontSamples[SENSOR_SAMPLES];
  float rearSamples[SENSOR_SAMPLES];

  int frontCount = 0;
  int rearCount = 0;

  for (int i = 0; i < SENSOR_SAMPLES; i++) {
    float f, r;

    readSonarsOnce(f, r);

    if (validDistance(f)) {
      frontSamples[frontCount++] = f;
    }

    if (validDistance(r)) {
      rearSamples[rearCount++] = r;
    }

    if (i < SENSOR_SAMPLES - 1) {
      delay(60);
    }
  }

  frontDistance =
    minimumValidDistance(frontSamples, frontCount);

  rearDistance =
    minimumValidDistance(rearSamples, rearCount);
}

bool frontIsClear() {
  return validDistance(frontDistance) &&
         frontDistance >= SAFE_DISTANCE_CM;
}

bool rearIsClear() {
  return validDistance(rearDistance) &&
         rearDistance >= SAFE_DISTANCE_CM;
}

bool directionIsClear(int direction) {
  if (direction == 1) return frontIsClear();
  if (direction == -1) return rearIsClear();

  return false;
}

// =====================================================
// CHOOSE DIRECTION WITH MORE MEASURED CLEARANCE
//  1 = forward
// -1 = backward
//  0 = neither direction confirmed safe
// =====================================================
int chooseBestDirection() {
  bool frontClear = frontIsClear();
  bool rearClear = rearIsClear();

  if (frontClear && !rearClear) return 1;
  if (rearClear && !frontClear) return -1;

  if (frontClear && rearClear) {
    if (frontDistance > rearDistance) return 1;
    if (rearDistance > frontDistance) return -1;

    return travelDirection;
  }

  return 0;
}

// =====================================================
// SEARCH FOR A WAY OUT
// Called if both ends are blocked or readings cannot
// establish a safe direction. Each short turn is followed
// by a stationary measurement.
// =====================================================
int searchForEscapeDirection() {
  stopMotors();

  digitalWrite(GREEN_LED, LOW);
  digitalWrite(BLUE_LED, HIGH);

  // Perform one deliberate head/look scan.
  scanServos();

  // Keep turning in the same direction per search, so
  // the robot explores different headings rather than
  // alternating back to its previous heading each time.
  int searchDirection = random(0, 2) == 0 ? 1 : -1;

  for (int attempt = 0;
       attempt < MAX_SEARCH_TURNS;
       attempt++) {

    stopMotors();

    if (searchDirection == 1) {
      turnLeft();
    } else {
      turnRight();
    }

    delay(random(SEARCH_TURN_MIN_MS,
                 SEARCH_TURN_MAX_MS + 1));

    stopMotors();
    delay(140);

    readSonars();

    int direction = chooseBestDirection();

    if (direction != 0) {
      return direction;
    }
  }

  stopMotors();
  return 0;
}

// =====================================================
// GAS ALARM
// =====================================================
void checkGas() {
  int mq2 = analogRead(MQ2_PIN);
  int mq6 = analogRead(MQ6_PIN);

  gasAlarm =
    (mq2 >= GAS_THRESHOLD_MQ2) ||
    (mq6 >= GAS_THRESHOLD_MQ6);

  if (gasAlarm) {
    stopMotors();

    digitalWrite(GREEN_LED, LOW);
    digitalWrite(BLUE_LED, LOW);

    tone(RED_BUZZER, 2200);
  } else {
    noTone(RED_BUZZER);
    digitalWrite(RED_BUZZER, LOW);
  }
}

// =====================================================
// OCCASIONAL EXPLORATORY TURN
// Adds natural roaming even when no obstacle is directly
// ahead. Rechecks distances immediately afterwards.
// =====================================================
bool performWanderTurn() {
  stopMotors();

  int turnDirection = random(0, 2) == 0 ? 1 : -1;

  if (turnDirection == 1) {
    turnLeft();
  } else {
    turnRight();
  }

  delay(random(WANDER_TURN_MIN_MS,
               WANDER_TURN_MAX_MS + 1));

  stopMotors();
  delay(120);

  readSonars();

  int newDirection = chooseBestDirection();

  if (newDirection == 0) {
    newDirection = searchForEscapeDirection();
  }

  if (newDirection == 0) {
    stopMotors();
    return false;
  }

  travelDirection = newDirection;
  return true;
}

// =====================================================
// BLUETOOTH COMMANDS
//
// A = autonomous
// M = manual
// W = forward
// S = backward
// L = left
// R = right
// X = stop
// Q / E = servo 1
// T / G = servo 2
// =====================================================
void handleBluetooth() {
  while (Serial.available() > 0) {
    char cmd = Serial.read();

    if (cmd >= 'a' && cmd <= 'z') {
      cmd -= 32;
    }

    if (cmd == 'A') {
      stopMotors();

      autonomousMode = true;
      manualMotion = 0;
      directionChosen = false;

      nextServoLookAt = millis() + 1000;
      nextWanderTurnAt = millis() + 1500;

      continue;
    }

    if (cmd == 'M') {
      stopMotors();

      autonomousMode = false;
      manualMotion = 0;

      continue;
    }

    if (cmd == 'X') {
      manualMotion = 0;
      stopMotors();
      continue;
    }

    if (autonomousMode) {
      continue;
    }

    switch (cmd) {
      case 'W':
        manualMotion = 1;
        break;

      case 'S':
        manualMotion = -1;
        break;

      case 'L':
        manualMotion = 2;
        break;

      case 'R':
        manualMotion = -2;
        break;

      case 'Q':
        commandServo(1, panAngle - 10);
        break;

      case 'E':
        commandServo(1, panAngle + 10);
        break;

      case 'T':
        commandServo(2, tiltAngle + 10);
        break;

      case 'G':
        commandServo(2, tiltAngle - 10);
        break;
    }
  }
}

// =====================================================
// MANUAL MODE — CONTINUOUS FULL-SPEED CONTROL
// No ultrasonic sensor-reading pauses or timed movement
// bursts. Motion continues until another command arrives.
// =====================================================
void runManualMode() {
  switch (manualMotion) {
    case 1:
      manualForward();
      break;

    case -1:
      manualBackward();
      break;

    case 2:
      manualLeft();
      break;

    case -2:
      manualRight();
      break;

    default:
      stopMotors();
      break;
  }
}

// =====================================================
// AUTONOMOUS PET-LIKE PATROL
// UNCHANGED
// =====================================================
void runAutonomousMode() {
  stopMotors();

  // Periodic look-around: not a continuous servo sweep.
  if (millis() >= nextServoLookAt) {
    scanServos();

    nextServoLookAt =
      millis() + random(4500, 7501);
  }

  // Take readings while stationary.
  readSonars();

  if (!directionChosen) {
    int direction = chooseBestDirection();

    if (direction == 0) {
      direction = searchForEscapeDirection();
    }

    if (direction == 0) {
      stopMotors();
      digitalWrite(GREEN_LED, LOW);
      digitalWrite(BLUE_LED, HIGH);
      return;
    }

    travelDirection = direction;
    directionChosen = true;

  } else if (!directionIsClear(travelDirection)) {
    // Current heading is blocked. Compare both ends.
    int direction = chooseBestDirection();

    if (direction == 0) {
      direction = searchForEscapeDirection();
    }

    if (direction == 0) {
      stopMotors();
      digitalWrite(GREEN_LED, LOW);
      digitalWrite(BLUE_LED, HIGH);
      return;
    }

    travelDirection = direction;
  }

  // Explore occasionally instead of always following
  // the same straight line.
  if (millis() >= nextWanderTurnAt) {
    bool foundDirection = performWanderTurn();

    nextWanderTurnAt =
      millis() + random(4000, 7501);

    if (!foundDirection) {
      stopMotors();
      digitalWrite(GREEN_LED, LOW);
      digitalWrite(BLUE_LED, HIGH);
      return;
    }
  }

  // Final check before every movement burst.
  if (!directionIsClear(travelDirection)) {
    stopMotors();
    return;
  }

  digitalWrite(BLUE_LED, LOW);
  digitalWrite(GREEN_LED, HIGH);

  // Variable movement duration gives a less mechanical
  // patrol rhythm. Stop and remeasure after each burst.
  driveInDirection(travelDirection);

  delay(random(DRIVE_MIN_MS, DRIVE_MAX_MS + 1));

  stopMotors();
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(9600);

  pinMode(MQ2_PIN, INPUT);
  pinMode(MQ6_PIN, INPUT);

  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_BUZZER, OUTPUT);
  pinMode(BLUE_LED, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(FRONT_ECHO, INPUT);
  pinMode(REAR_ECHO, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  setMotorSpeeds();
  stopMotors();

  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_BUZZER, LOW);
  digitalWrite(BLUE_LED, LOW);

  // Seed randomness for varied patrol patterns.
  randomSeed(
    micros() ^
    ((unsigned long)analogRead(MQ2_PIN) << 8) ^
    analogRead(MQ6_PIN)
  );

  // Servo startup check: look around once, then center.
  servo1.attach(10);
  servo2.attach(9);
  servosAttached = true;

  servo1.write(90);
  servo2.write(90);

  delay(350);

  scanServos();

  nextServoLookAt = millis() + random(4500, 7501);
  nextWanderTurnAt = millis() + random(3500, 6501);

  directionChosen = false;
}

// =====================================================
// MAIN LOOP
// =====================================================
void loop() {
  handleBluetooth();
  serviceServoPower();

  checkGas();

  if (gasAlarm) {
    stopMotors();
    return;
  }

  if (autonomousMode) {
    runAutonomousMode();
  } else {
    runManualMode();
  }
}
