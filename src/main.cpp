// ============================================================
// PID Line Follower
// ============================================================
#include "robot_pins.h"
#include <Arduino.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

using namespace robot_pins;

// ---------- LEDC PWM channels for ESP32 ---------------------
constexpr uint8_t LEDC_CH_ENA = 0; // LEDC channel for left motor
constexpr uint8_t LEDC_CH_ENB = 1; // LEDC channel for right motor
constexpr int LEDC_FREQ = 20000;   // 20 kHz PWM frequency (Above human hearing, smoother motor control)
constexpr uint8_t LEDC_RES = 8;    // 8-bit resolution (0-255)

// ---------- Tuning constants --------------------------------
int BASE_SPEED = 250;      // PWM 0-255
int MAX_SPEED = 255;       // Maximum allowed PWM

// PID Constants
float Kp = 1.525; // Proportional gain - Start here, increase if it doesn't turn enough
float Kd = 3.2; // Derivative gain - Increase to dampen wobble/oscillations
float Ki = 0.0; // Integral gain - Usually kept at 0 for fast line followers

// PID Variables
int lastError = 0;
int integral = 0;
int lastActiveError = 0; // Memory of the line's last known position

// ---------- Motor helpers -----------------------------------
void setLeftMotor(int pwm) {
  if (pwm >= 0) {
    digitalWrite(motor::IN1, LOW);
    digitalWrite(motor::IN2, HIGH);
  } else {
    // Active braking / reversing on sharp curves
    digitalWrite(motor::IN1, HIGH);
    digitalWrite(motor::IN2, LOW);
    pwm = -pwm;
  }
  ledcWrite(LEDC_CH_ENA, constrain(pwm, 0, 255));
}

void setRightMotor(int pwm) {
  if (pwm >= 0) {
    digitalWrite(motor::IN3, HIGH);
    digitalWrite(motor::IN4, LOW);
  } else {
    // Active braking / reversing on sharp curves
    digitalWrite(motor::IN3, LOW);
    digitalWrite(motor::IN4, HIGH);
    pwm = -pwm;
  }
  ledcWrite(LEDC_CH_ENB, constrain(pwm, 0, 255));
}

// ---------- Serial Tuning --------------------------------
// Send commands from your computer via Serial Monitor:
// "P0.5" -> Sets Kp to 0.5
// "D1.2" -> Sets Kd to 1.2
// "I0.01" -> Sets Ki to 0.01
// "S150" -> Sets BASE_SPEED to 150
void handleTuning() {
  if (Serial.available()) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() > 1) {
      char cmd = input.charAt(0);
      float val = input.substring(1).toFloat();
      
      if (cmd == 'P' || cmd == 'p') { Kp = val; Serial.printf("Kp set to: %.4f\n", Kp); }
      else if (cmd == 'D' || cmd == 'd') { Kd = val; Serial.printf("Kd set to: %.4f\n", Kd); }
      else if (cmd == 'I' || cmd == 'i') { Ki = val; Serial.printf("Ki set to: %.4f\n", Ki); }
      else if (cmd == 'S' || cmd == 's') { BASE_SPEED = (int)val; Serial.printf("Speed set to: %d\n", BASE_SPEED); }
      else { Serial.println("Unknown command. Use P, D, I, or S followed by value (e.g. P0.5)"); }
    }
  }
}

// ---------- Setup -------------------------------------------
void setup() {
  // Disable brownout detector to prevent reset on Bluetooth power spike
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  delay(200);

  // Motor direction pins
  const uint8_t dirPins[] = {motor::IN1, motor::IN2, motor::IN3, motor::IN4};
  for (auto p : dirPins)
    pinMode(p, OUTPUT);

  // Motor PWM via LEDC
  ledcSetup(LEDC_CH_ENA, LEDC_FREQ, LEDC_RES);
  ledcAttachPin(motor::ENA, LEDC_CH_ENA);
  ledcSetup(LEDC_CH_ENB, LEDC_FREQ, LEDC_RES);
  ledcAttachPin(motor::ENB, LEDC_CH_ENB);

  // IR Sensor pins
  for (auto p : ir::ALL)
    pinMode(p, INPUT);

  Serial.println("=== PID LINE FOLLOWER READY ===");
  Serial.println("Send P, D, I, or S commands in Serial Monitor to tune PID.");
}

// ---------- Position Calculation ----------------------------
// Calculates position from 5 digital sensors.
// Returns an error value between -4000 (left) and +4000 (right).
// 0 means perfectly centered.
int getLinePosition() {
  // Read all 5 sensors. Assuming HIGH = line detected.
  // Change to LOW if your sensors are active-low on white/black.
  bool s1 = digitalRead(ir::LEFT_MOST) == HIGH;
  bool s2 = digitalRead(ir::LEFT_MIDDLE) == HIGH;
  bool s3 = digitalRead(ir::MIDDLE) == HIGH;
  bool s4 = digitalRead(ir::RIGHT_MIDDLE) == HIGH;
  bool s5 = digitalRead(ir::RIGHT_MOST) == HIGH;

  int position = 0;
  int activeSensors = 0;

  // Weighted average for pseudo-analog error
  if (s1) { position -= 200; activeSensors++; }
  if (s2) { position -= 40; activeSensors++; }
  if (s3) { position += 0;   activeSensors++; }
  if (s4) { position += 40; activeSensors++; }
  if (s5) { position += 200; activeSensors++; }

  if (activeSensors == 0) {
    // We lost the line! Check memory to turn back towards it.
    if (lastActiveError < 0) return -300; // Line went off to the left
    if (lastActiveError > 0) return 300;  // Line went off to the right
    return 0; 
  }

  int currentError = position / activeSensors;
  lastActiveError = currentError;
  return currentError;
}

// ---------- Main loop ---------------------------------------
void loop() {
  // ESP32 is too fast! Limit the loop to 500Hz (2ms) so Derivative (D) 
  // has physical time to act on the motors without glitching them out.
  static unsigned long lastLoopTime = 0;
  if (millis() - lastLoopTime < 2) return;
  lastLoopTime = millis();

  handleTuning(); // Check for Bluetooth commands

  int error = getLinePosition();

  // PID Calculation
  int P = error;
  integral += error;
  int D = error - lastError;

  float pidValue = (Kp * P) + (Ki * integral) + (Kd * D);
  lastError = error;

  // Calculate motor speeds
  // If pidValue is positive, robot needs to turn right -> right motor slows down, left speeds up
  int leftSpeed = BASE_SPEED + pidValue;
  int rightSpeed = BASE_SPEED - pidValue;

  // Dynamic Speed Reduction (Optional but recommended for high speeds)
  // int speedReduction = abs(error) * 0.15; // Slow down on sharp turns
  // leftSpeed -= speedReduction;
  // rightSpeed -= speedReduction;

  // Constrain speeds to allowable range (-MAX_SPEED to MAX_SPEED)
  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  setLeftMotor(leftSpeed);
  setRightMotor(rightSpeed);

  // --- DIAGNOSTICS ---
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 250) { // Print every 250ms for better tracking
    // Read raw sensor values again just for printing
    int s1 = digitalRead(ir::LEFT_MOST);
    int s2 = digitalRead(ir::LEFT_MIDDLE);
    int s3 = digitalRead(ir::MIDDLE);
    int s4 = digitalRead(ir::RIGHT_MIDDLE);
    int s5 = digitalRead(ir::RIGHT_MOST);

    Serial.printf("Time:%lu | IR:[%d %d %d %d %d] | Err:%d | LPWM:%d | RPWM:%d\n", 
                  millis(), s1, s2, s3, s4, s5, error, leftSpeed, rightSpeed);
    lastPrint = millis();
  }
  
  // Note: No delay() here. PID loop runs as fast as possible.
}
