// ============================================================
// Line Follower – PD (IR steering) + PID (motor speed)
// 5 digital IR sensors  ·  2 encoder motors  ·  90° turn logic
// ============================================================
//
// To compile this version:
//   1. Copy this file to src/main.cpp  (or swap via platformio.ini src_filter)
//   2. In platformio.ini, remove "Arduino-PID-Library" from lib_ignore
//
#include <Arduino.h>
#include <PID_v1.h>
#include "robot_pins.h"

using namespace robot_pins;

// ====================== TUNING CONSTANTS ====================
// -- General --
constexpr int   BASE_SPEED       = 150;   // target ticks/interval (tune to your gear ratio)
constexpr int   MAX_PWM          = 255;
constexpr int   PULSES_PER_REV   = 710;   // encoder PPR  (≈700-720)
constexpr int   PULSES_90_DEG    = 178;   // ≈ PPR/4  – CALIBRATE on your robot
constexpr int   TURN_PWM         = 180;   // PWM during 90° pivot

// -- PD for IR steering (line error → differential speed) --
constexpr float PD_KP            = 1.2f;  // PWM per mm of line error
constexpr float PD_KD            = 0.8f;  // derivative gain

// -- Sensor geometry (mm from centre sensor) --
constexpr int   SENSOR_POS[5]    = {-54, -27, 0, 27, 54};  // 27 mm spacing

// -- PID for each motor (ticks/interval → PWM) --
// Sample interval in ms – must match the loop timer below
constexpr unsigned long PID_INTERVAL_MS = 20;  // 50 Hz

double lSetpoint = 0, lInput = 0, lOutput = 0;
double rSetpoint = 0, rInput = 0, rOutput = 0;

double mKp = 2.0, mKi = 5.0, mKd = 0.5;

PID leftPID (&lInput, &lOutput, &lSetpoint, mKp, mKi, mKd, DIRECT);
PID rightPID(&rInput, &rOutput, &rSetpoint, mKp, mKi, mKd, DIRECT);

// ====================== ENCODER STATE =======================
volatile long leftPulses  = 0;
volatile long rightPulses = 0;

void IRAM_ATTR leftISR() {
  leftPulses += (digitalRead(encoder::L_C1) ^ digitalRead(encoder::L_C2)) ? 1 : -1;
}
void IRAM_ATTR rightISR() {
  rightPulses += (digitalRead(encoder::R_C1) ^ digitalRead(encoder::R_C2)) ? 1 : -1;
}

// ====================== MOTOR HELPERS =======================
void setLeftMotor(int pwm) {
  if (pwm >= 0) {
    digitalWrite(motor::IN1, HIGH);
    digitalWrite(motor::IN2, LOW);
  } else {
    digitalWrite(motor::IN1, LOW);
    digitalWrite(motor::IN2, HIGH);
    pwm = -pwm;
  }
  analogWrite(motor::ENA, constrain(pwm, 0, MAX_PWM));
}

void setRightMotor(int pwm) {
  if (pwm >= 0) {
    digitalWrite(motor::IN3, HIGH);
    digitalWrite(motor::IN4, LOW);
  } else {
    digitalWrite(motor::IN3, LOW);
    digitalWrite(motor::IN4, HIGH);
    pwm = -pwm;
  }
  analogWrite(motor::ENB, constrain(pwm, 0, MAX_PWM));
}

void stopMotors() { setLeftMotor(0); setRightMotor(0); }

// ====================== IR HELPERS ==========================
// Returns bitmask [LM LMid M RMid RM] (bit4..bit0)
uint8_t readIR() {
  uint8_t v = 0;
  for (int i = 0; i < 5; i++) {
    v |= (digitalRead(ir::ALL[i]) << (4 - i));
  }
  return v;
}

// Weighted-average line position in mm (0 = centred)
// Returns true if at least one sensor sees the line.
float lastLineError = 0;

bool computeLineError(uint8_t sensorBits, float &error) {
  int sumWeight = 0;
  int sumActive = 0;
  for (int i = 0; i < 5; i++) {
    bool active = (sensorBits >> (4 - i)) & 1;
    if (active) {
      sumWeight += SENSOR_POS[i];
      sumActive++;
    }
  }
  if (sumActive == 0) return false;   // line lost
  error = (float)sumWeight / sumActive;
  return true;
}

// ====================== 90° PIVOT TURN ======================
void pivot90(int dir) {
  // Disable PID during turn
  leftPID.SetMode(MANUAL);
  rightPID.SetMode(MANUAL);

  noInterrupts();
  leftPulses  = 0;
  rightPulses = 0;
  interrupts();

  setLeftMotor( -dir * TURN_PWM);
  setRightMotor( dir * TURN_PWM);

  while (true) {
    noInterrupts();
    long lp = abs(leftPulses);
    long rp = abs(rightPulses);
    interrupts();
    if (lp >= PULSES_90_DEG || rp >= PULSES_90_DEG) break;
  }

  stopMotors();
  delay(50);

  // Re-enable PID
  leftPID.SetMode(AUTOMATIC);
  rightPID.SetMode(AUTOMATIC);
}

// ====================== SETUP ===============================
void setup() {
  Serial.begin(115200);
  delay(200);

  // Motor pins
  const uint8_t mPins[] = {motor::ENA, motor::ENB, motor::IN1, motor::IN2, motor::IN3, motor::IN4};
  for (auto p : mPins) pinMode(p, OUTPUT);

  // IR pins
  for (auto p : ir::ALL) pinMode(p, INPUT);

  // Encoder pins + interrupts
  pinMode(encoder::L_C1, INPUT_PULLUP);
  pinMode(encoder::L_C2, INPUT_PULLUP);
  pinMode(encoder::R_C1, INPUT_PULLUP);
  pinMode(encoder::R_C2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoder::L_C1), leftISR,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoder::R_C1), rightISR, CHANGE);

  // Motor PID setup
  leftPID.SetMode(AUTOMATIC);
  leftPID.SetOutputLimits(-MAX_PWM, MAX_PWM);
  leftPID.SetSampleTime(PID_INTERVAL_MS);

  rightPID.SetMode(AUTOMATIC);
  rightPID.SetOutputLimits(-MAX_PWM, MAX_PWM);
  rightPID.SetSampleTime(PID_INTERVAL_MS);

  stopMotors();
  Serial.println("=== LINE FOLLOWER – PD(IR) + PID(Motors) ===");
}

// ====================== MAIN LOOP ===========================
unsigned long lastLoopMs = 0;
float prevLineError = 0;

void loop() {
  unsigned long now = millis();
  if (now - lastLoopMs < PID_INTERVAL_MS) return;
  lastLoopMs = now;

  // ---- Read sensors ----
  uint8_t s = readIR();
  bool LM   = s & 0x10;
  bool LMid = s & 0x08;
  bool M    = s & 0x04;
  bool RMid = s & 0x02;
  bool RM   = s & 0x01;

  // ---- 90° turn detection ----
  if (M && LMid && LM) {
    Serial.println("90° LEFT");
    pivot90(-1);
    return;
  }
  if (M && RMid && RM) {
    Serial.println("90° RIGHT");
    pivot90(1);
    return;
  }

  // ---- PD steering from IR ----
  float lineError = 0;
  bool onLine = computeLineError(s, lineError);

  if (!onLine) {
    // Line lost – coast to stop  (could also use last error to search)
    stopMotors();
    return;
  }

  float dError = lineError - prevLineError;
  prevLineError = lineError;

  float turn = PD_KP * lineError + PD_KD * dError;

  // ---- Compute speed setpoints (ticks per interval) ----
  //   Positive turn → line is to the right → slow right wheel
  lSetpoint = constrain(BASE_SPEED - turn, 0, MAX_PWM);
  rSetpoint = constrain(BASE_SPEED + turn, 0, MAX_PWM);

  // ---- Read encoder ticks since last interval ----
  noInterrupts();
  long lTicks = leftPulses;
  long rTicks = rightPulses;
  leftPulses  = 0;
  rightPulses = 0;
  interrupts();

  lInput = lTicks;
  rInput = rTicks;

  // ---- Motor PID compute ----
  leftPID.Compute();
  rightPID.Compute();

  setLeftMotor((int)lOutput);
  setRightMotor((int)rOutput);

  // ---- Debug print (every ~500 ms) ----
  static unsigned long lastPrint = 0;
  if (now - lastPrint >= 500) {
    lastPrint = now;
    Serial.printf("IR=0b%05b  err=%.1fmm  turn=%.1f  L:%d/%d  R:%d/%d\n",
                  s, lineError, turn,
                  (int)lSetpoint, (int)lOutput,
                  (int)rSetpoint, (int)rOutput);
  }
}
