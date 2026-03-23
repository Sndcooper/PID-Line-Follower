// ============================================================
// Line Follower – BASIC (no PID / no PD)
// 5 digital IR sensors  ·  2 encoder motors  ·  90° turn logic
// ============================================================
#include "robot_pins.h"
#include <Arduino.h>

using namespace robot_pins;

// ---------- LEDC PWM channels for ESP32 ---------------------
constexpr uint8_t LEDC_CH_ENA = 0; // LEDC channel for left motor
constexpr uint8_t LEDC_CH_ENB = 1; // LEDC channel for right motor
constexpr int LEDC_FREQ = 5000;    // 5 kHz PWM frequency
constexpr uint8_t LEDC_RES = 8;    // 8-bit resolution (0-255)

// ---------- Tuning constants --------------------------------
constexpr int BASE_SPEED = 150;      // PWM 0-255
constexpr int TURN_SPEED = 120;      // inner-wheel speed during gentle turn
constexpr int HARD_TURN_SPEED = 200; // outer-wheel speed during hard turn
constexpr int PULSES_PER_REV = 710;  // encoder PPR (≈700-720)
constexpr int PULSES_90_DEG = 370;   // CALIBRATE on your robot
constexpr int TURN_PWM = 180;        // PWM during 90° pivot

// ---------- Encoder state -----------------------------------
volatile long leftPulses = 0;
volatile long rightPulses = 0;

void IRAM_ATTR leftISR() {
  leftPulses +=
      (digitalRead(encoder::L_C1) ^ digitalRead(encoder::L_C2)) ? 1 : -1;
}
void IRAM_ATTR rightISR() {
  rightPulses +=
      (digitalRead(encoder::R_C1) ^ digitalRead(encoder::R_C2)) ? 1 : -1;
}

// ---------- Motor helpers -----------------------------------
void setLeftMotor(int pwm) {
  if (pwm >= 0) {
    digitalWrite(motor::IN1, LOW);
    digitalWrite(motor::IN2, HIGH);
  } else {
    digitalWrite(motor::IN1, HIGH);
    digitalWrite(motor::IN2, LOW);
    pwm = -pwm;
  }
  ledcWrite(LEDC_CH_ENA, constrain(pwm, 0, 255));
}

void setRightMotor(int pwm) {
  if (pwm >= 0) {
    digitalWrite(motor::IN3, LOW);
    digitalWrite(motor::IN4, HIGH);
  } else {
    digitalWrite(motor::IN3, HIGH);
    digitalWrite(motor::IN4, LOW);
    pwm = -pwm;
  }
  ledcWrite(LEDC_CH_ENB, constrain(pwm, 0, 255));
}

void stopMotors() {
  setLeftMotor(0);
  setRightMotor(0);
}

// ---------- IR helpers --------------------------------------
// Returns bitmask [LM LMid M RMid RM] (bit4..bit0)
uint8_t readIR() {
  uint8_t v = 0;
  for (int i = 0; i < 5; i++) {
    v |= (digitalRead(ir::ALL[i]) << (4 - i));
  }
  Serial.print("IR: ");
  Serial.println(v);
  return v;
}

// ---------- 90° pivot turn using encoders -------------------
// dir: -1 = left,  +1 = right
void pivot90(int dir) {
  // Reset encoder counts
  noInterrupts();
  leftPulses = 0;
  rightPulses = 0;
  interrupts();

  // Point-turn: one wheel forward, other backward
  setLeftMotor(-dir * TURN_PWM);
  setRightMotor(dir * TURN_PWM);

  // Wait until either wheel reaches target pulses
  while (true) {
    noInterrupts();
    long lp = abs(leftPulses);
    long rp = abs(rightPulses);
    interrupts();

    if (lp >= PULSES_90_DEG || rp >= PULSES_90_DEG)
      break;
  }

  stopMotors();
  delay(50); // brief settle
}

// ---------- Setup -------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  // Motor direction pins
  const uint8_t dirPins[] = {motor::IN1, motor::IN2, motor::IN3, motor::IN4};
  for (auto p : dirPins)
    pinMode(p, OUTPUT);

  // Motor PWM via LEDC (ESP32 does not support analogWrite)
  ledcSetup(LEDC_CH_ENA, LEDC_FREQ, LEDC_RES);
  ledcAttachPin(motor::ENA, LEDC_CH_ENA);
  ledcSetup(LEDC_CH_ENB, LEDC_FREQ, LEDC_RES);
  ledcAttachPin(motor::ENB, LEDC_CH_ENB);

  // IR pins
  for (auto p : ir::ALL)
    pinMode(p, INPUT);

  // Encoder pins + interrupts
  pinMode(encoder::L_C1, INPUT_PULLUP);
  pinMode(encoder::L_C2, INPUT_PULLUP);
  pinMode(encoder::R_C1, INPUT_PULLUP);
  pinMode(encoder::R_C2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoder::L_C1), leftISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoder::R_C1), rightISR, CHANGE);

  stopMotors();
  Serial.println("=== BASIC LINE FOLLOWER (no PID) ===");
}

// ---------- Main loop ---------------------------------------
void loop() {
  uint8_t s = readIR();

  // Bit positions: LM=4  LMid=3  M=2  RMid=1  RM=0
  bool LM = s & 0x10;
  bool LMid = s & 0x08;
  bool M = s & 0x04;
  bool RMid = s & 0x02;
  bool RM = s & 0x01;

  // ---- 90° turn detection (safer: opposite side must be OFF) ----
  if (M && LMid && LM && !RMid && !RM) {
    Serial.println("90° LEFT");
    pivot90(-1);
    return;
  }
  if (M && RMid && RM && !LMid && !LM) {
    Serial.println("90° RIGHT");
    pivot90(1);
    return;
  }

  // ---- Normal line following --------------------------------
  if (M && !LMid && !RMid) {
    // Centred – go straight
    setLeftMotor(BASE_SPEED);
    setRightMotor(BASE_SPEED);
  } else if (LMid && !LM) {
    // Slightly left – gentle left correction
    setLeftMotor(TURN_SPEED);
    setRightMotor(BASE_SPEED);
  } else if (RMid && !RM) {
    // Slightly right – gentle right correction
    setLeftMotor(BASE_SPEED);
    setRightMotor(TURN_SPEED);
  } else if (LM) {
    // Far left – hard left
    setLeftMotor(0);
    setRightMotor(HARD_TURN_SPEED);
  } else if (RM) {
    // Far right – hard right
    setLeftMotor(HARD_TURN_SPEED);
    setRightMotor(0);
  } else {
    // All off line – stop
    stopMotors();
  }
}
