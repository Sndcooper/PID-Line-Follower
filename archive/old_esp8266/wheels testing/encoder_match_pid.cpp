// ============================================================
// Encoder Matching PID — Both Wheels Stay in Sync
// ============================================================
// Push/spin one wheel by hand → the other wheel follows to match
// its encoder count exactly. Direction is preserved:
//   - Push left forward  → right goes forward
//   - Push left backward → right goes backward
//   - Same for pushing right → left follows
//
// The PID minimizes the error: (leftCount - rightCount)
// Correction is applied anti-symmetrically to both motors.
//
// Serial commands (115200 baud):
//   P1.2   → Set Kp = 1.2
//   I0.01  → Set Ki = 0.01
//   D0.5   → Set Kd = 0.5
//   Z      → Zero both encoder counts
//   S      → Stop motors (disable PID)
//   G      → Go (re-enable PID)
// ============================================================
#include "robot_pins.h"
#include <Arduino.h>

using namespace robot_pins;

// ---------- LEDC PWM channels for ESP32 ---------------------
constexpr uint8_t LEDC_CH_ENA = 0;
constexpr uint8_t LEDC_CH_ENB = 1;
constexpr int     LEDC_FREQ   = 5000;
constexpr uint8_t LEDC_RES    = 8;
constexpr int     MAX_PWM     = 200; // cap below 255 so corrections are gentle

// ---------- PID Tuning (adjustable via serial) --------------
float Kp = 0.8;   // Proportional — primary correction force
float Ki = 0.02;  // Integral — eliminates steady-state offset
float Kd = 0.3;   // Derivative — dampens oscillation

constexpr int   DEADBAND       = 2;      // ignore errors smaller than this (ticks)
constexpr float INTEGRAL_LIMIT = 5000.0; // anti-windup clamp

// ---------- PID State ---------------------------------------
long  lastError = 0;
float integral  = 0;
bool  pidEnabled = true;

// ---------- Encoder State -----------------------------------
volatile long leftCount  = 0;
volatile long rightCount = 0;

// ISR: XOR of C1^C2 gives direction for CHANGE mode
// Note: Right encoder sign is inverted to match physical forward direction
void IRAM_ATTR leftISR() {
  leftCount += (digitalRead(encoder::L_C1) ^ digitalRead(encoder::L_C2)) ? 1 : -1;
}
void IRAM_ATTR rightISR() {
  rightCount += (digitalRead(encoder::R_C1) ^ digitalRead(encoder::R_C2)) ? -1 : 1;
}

// ---------- Motor Helpers -----------------------------------
void setLeftMotor(int pwm) {
  if (pwm >= 0) {
    digitalWrite(motor::IN1, LOW);
    digitalWrite(motor::IN2, HIGH);
  } else {
    digitalWrite(motor::IN1, HIGH);
    digitalWrite(motor::IN2, LOW);
    pwm = -pwm;
  }
  ledcWrite(LEDC_CH_ENA, constrain(pwm, 0, MAX_PWM));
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
  ledcWrite(LEDC_CH_ENB, constrain(pwm, 0, MAX_PWM));
}

void stopMotors() {
  ledcWrite(LEDC_CH_ENA, 0);
  ledcWrite(LEDC_CH_ENB, 0);
  digitalWrite(motor::IN1, LOW); digitalWrite(motor::IN2, LOW);
  digitalWrite(motor::IN3, LOW); digitalWrite(motor::IN4, LOW);
}

// ---------- Serial Command Handler --------------------------
void handleSerial() {
  if (!Serial.available()) return;
  
  String input = Serial.readStringUntil('\n');
  input.trim();
  if (input.length() == 0) return;

  char cmd = input.charAt(0);
  
  if (cmd == 'Z' || cmd == 'z') {
    noInterrupts();
    leftCount = 0;
    rightCount = 0;
    interrupts();
    lastError = 0;
    integral = 0;
    Serial.println("Encoders zeroed, PID state reset.");
  }
  else if (cmd == 'S' || cmd == 's') {
    pidEnabled = false;
    stopMotors();
    integral = 0;
    lastError = 0;
    Serial.println("PID DISABLED — motors stopped.");
  }
  else if (cmd == 'G' || cmd == 'g') {
    pidEnabled = true;
    Serial.println("PID ENABLED — wheels will sync.");
  }
  else if (input.length() > 1) {
    float val = input.substring(1).toFloat();
    if (cmd == 'P' || cmd == 'p') {
      Kp = val;
      Serial.printf("Kp set to: %.4f\n", Kp);
    }
    else if (cmd == 'I' || cmd == 'i') {
      Ki = val;
      integral = 0; // reset integral on Ki change
      Serial.printf("Ki set to: %.4f  (integral reset)\n", Ki);
    }
    else if (cmd == 'D' || cmd == 'd') {
      Kd = val;
      Serial.printf("Kd set to: %.4f\n", Kd);
    }
    else {
      Serial.println("Unknown cmd. Use P/I/D + value, Z, S, G");
    }
  }
}

// ---------- Setup -------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("============================================");
  Serial.println("  ENCODER MATCHING PID TEST");
  Serial.println("============================================");
  Serial.println("Push one wheel → the other follows!");
  Serial.println("Forward stays forward, backward stays backward.");
  Serial.println();
  Serial.printf("Kp=%.3f  Ki=%.3f  Kd=%.3f\n", Kp, Ki, Kd);
  Serial.println("Commands: P<val> I<val> D<val> Z S G");
  Serial.println("============================================\n");

  // Motor direction pins
  const uint8_t dirPins[] = {motor::IN1, motor::IN2, motor::IN3, motor::IN4};
  for (auto p : dirPins) pinMode(p, OUTPUT);

  // LEDC PWM setup
  ledcSetup(LEDC_CH_ENA, LEDC_FREQ, LEDC_RES);
  ledcAttachPin(motor::ENA, LEDC_CH_ENA);
  ledcSetup(LEDC_CH_ENB, LEDC_FREQ, LEDC_RES);
  ledcAttachPin(motor::ENB, LEDC_CH_ENB);

  // Encoder pins + interrupts
  pinMode(encoder::L_C1, INPUT_PULLUP);
  pinMode(encoder::L_C2, INPUT_PULLUP);
  pinMode(encoder::R_C1, INPUT_PULLUP);
  pinMode(encoder::R_C2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoder::L_C1), leftISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoder::R_C1), rightISR, CHANGE);

  stopMotors();
}

// ---------- Main Loop ---------------------------------------
void loop() {
  handleSerial();

  // Read encoder counts atomically
  noInterrupts();
  long lc = leftCount;
  long rc = rightCount;
  interrupts();

  if (pidEnabled) {
    // Error: how far left is ahead of right
    long error = lc - rc;

    // Deadband: ignore tiny jitter
    if (abs(error) <= DEADBAND) {
      error = 0;
    }

    // PID calculation
    integral += (float)error;
    integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
    long derivative = error - lastError;

    float output = (Kp * error) + (Ki * integral) + (Kd * derivative);
    lastError = error;

    // Apply correction anti-symmetrically:
    //   error > 0 (left ahead) → output positive → right motor forward, left motor backward
    //   error < 0 (right ahead) → output negative → right motor backward, left motor forward
    // The lagging motor does most of the work; the leading motor gets gentle braking.
    int correction = constrain((int)output, -MAX_PWM, MAX_PWM);
    setRightMotor(correction);
    setLeftMotor(-correction);
  }

  // Diagnostics: print every 200ms
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();
    long error = lc - rc;
    Serial.printf("L:%6ld  R:%6ld  err:%5ld  Kp=%.2f Ki=%.3f Kd=%.2f  %s\n",
                  lc, rc, error, Kp, Ki, Kd,
                  pidEnabled ? "ACTIVE" : "STOPPED");
  }

  delay(5); // ~200Hz control loop
}
