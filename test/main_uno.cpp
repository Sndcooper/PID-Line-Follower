/*
 * PID Line Follower — Arduino Uno
 * ================================
 * 7 IR sensors (digital)  →  pins A0–A6
 * L293D motor driver      →  ENA(3), IN1(4), IN2(5)  |  ENB(11), IN3(7), IN4(8)
 * N20 encoder motors (encoders optional, not used here)
 *
 * Sensor weighting: -3  -2  -1  0  +1  +2  +3
 * Error = weighted average of active sensors.
 * PID output steers the robot by varying left/right motor speeds.
 *
 * Tune Kp, Ki, Kd and BASE_SPEED on your surface/bot.
 */

#include <Arduino.h>

// ───────── Pin Definitions ─────────
// IR sensors (digital) — left-most to right-most
const uint8_t SENSOR_PINS[7] = {A0, A1, A2, A3, A4, A5, A6};

// Motor A (Left)
#define ENA 3 // PWM
#define IN1 4
#define IN2 5

// Motor B (Right)
#define ENB 11 // PWM
#define IN3 7
#define IN4 8

// ───────── PID Tuning ─────────
float Kp = 25.0; // Proportional gain
float Ki = 0.0;  // Integral gain
float Kd = 15.0; // Derivative gain

// ───────── Speed Settings ─────────
int BASE_SPEED = 150; // 0–255, cruise speed
int MAX_SPEED = 255;
int MIN_SPEED = 0;

// ───────── Sensor Config ─────────
// Set to 1 if your IR sensor reads HIGH on the line (dark surface),
// or 0 if it reads LOW on the line. Adjust to match your hardware.
#define LINE_IS_HIGH 1

// Weights for each sensor position  (left → right)
// Sensor 0 = far left (-3), Sensor 6 = far right (+3)
const int WEIGHTS[7] = {-3, -2, -1, 0, 1, 2, 3};

// ───────── PID State ─────────
float lastError = 0;
float integral = 0;
int lastTurn = 0; // remembers last direction for all-off-line recovery

// ───────── Function Prototypes ─────────
float computeError();
void setMotors(int leftSpeed, int rightSpeed);

void setup() {
  // IR sensor pins
  for (uint8_t i = 0; i < 7; i++) {
    pinMode(SENSOR_PINS[i], INPUT);
  }

  // Motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Start with motors off
  setMotors(0, 0);

  Serial.begin(115200);
  Serial.println(F("PID Line Follower Ready"));
}

void loop() {
  // 1. Read error from sensors
  float error = computeError();

  // 2. PID calculation
  integral += error;
  // Anti-windup: clamp integral
  integral = constrain(integral, -50, 50);

  float derivative = error - lastError;

  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);

  lastError = error;

  // 3. Compute motor speeds
  int leftSpeed = BASE_SPEED + (int)correction;
  int rightSpeed = BASE_SPEED - (int)correction;

  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  // 4. Drive motors
  setMotors(leftSpeed, rightSpeed);

  // Optional: debug output (comment out for faster loop)
  // Serial.print("E:"); Serial.print(error);
  // Serial.print(" C:"); Serial.print(correction);
  // Serial.print(" L:"); Serial.print(leftSpeed);
  // Serial.print(" R:"); Serial.println(rightSpeed);
}

// ───────── Compute Error ─────────
// Returns a float in roughly [-3, +3].
// Negative = line is to the left  →  turn left
// Positive = line is to the right →  turn right
float computeError() {
  int activeSensors = 0;
  long weightedSum = 0;

  for (uint8_t i = 0; i < 7; i++) {
    int val = digitalRead(SENSOR_PINS[i]);

#if LINE_IS_HIGH 
    bool onLine = (val == HIGH);
#else
    bool onLine = (val == LOW);
#endif

    if (onLine) {
      activeSensors++;
      weightedSum += WEIGHTS[i];
    }
  }

  // ── All sensors OFF the line: lost the line ──
  if (activeSensors == 0) {
    // Steer hard in the direction we last saw the line
    return (lastTurn < 0) ? -4.0 : 4.0;
  }

  // ── All sensors ON the line: likely on a crossing / thick line ──
  if (activeSensors == 7) {
    return 0.0; // go straight
  }

  float error = (float)weightedSum / (float)activeSensors;

  // Remember which side the line was on for recovery
  if (error < 0)
    lastTurn = -1;
  if (error > 0)
    lastTurn = 1;

  return error;
}

// ───────── Set Motor Speeds ─────────
// Accepts values in [-255, +255].
// Positive = forward, Negative = reverse.
void setMotors(int leftSpeed, int rightSpeed) {
  // ── Left Motor ──
  if (leftSpeed >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    leftSpeed = -leftSpeed;
  }
  analogWrite(ENA, constrain(leftSpeed, MIN_SPEED, MAX_SPEED));

  // ── Right Motor ──
  if (rightSpeed >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    rightSpeed = -rightSpeed;
  }
  analogWrite(ENB, constrain(rightSpeed, MIN_SPEED, MAX_SPEED));
}