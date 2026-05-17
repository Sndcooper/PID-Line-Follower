// ============================================================
// PID Line Follower
// ============================================================
#include "robot_pins.h"
#include <Arduino.h>
#include <BluetoothSerial.h>

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run `make menuconfig` to and enable it
#endif

BluetoothSerial SerialBT;

using namespace robot_pins;

// ---------- LEDC PWM channels for ESP32 ---------------------
constexpr uint8_t LEDC_CH_ENA = 0; // LEDC channel for left motor
constexpr uint8_t LEDC_CH_ENB = 1; // LEDC channel for right motor
constexpr int LEDC_FREQ = 5000;    // 5 kHz PWM frequency
constexpr uint8_t LEDC_RES = 8;    // 8-bit resolution (0-255)

// ---------- Tuning constants --------------------------------
int BASE_SPEED = 150;      // PWM 0-255
int MAX_SPEED = 255;       // Maximum allowed PWM

// PID Constants
float Kp = 0.5; // Proportional gain - Start here, increase if it doesn't turn enough
float Kd = 1.0; // Derivative gain - Increase to dampen wobble/oscillations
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

// ---------- Bluetooth Tuning --------------------------------
// Send commands from your phone via Bluetooth Terminal:
// "P0.5" -> Sets Kp to 0.5
// "D1.2" -> Sets Kd to 1.2
// "I0.01" -> Sets Ki to 0.01
// "S150" -> Sets BASE_SPEED to 150
void handleTuning() {
  if (SerialBT.available()) {
    String input = SerialBT.readStringUntil('\n');
    input.trim();
    if (input.length() > 1) {
      char cmd = input.charAt(0);
      float val = input.substring(1).toFloat();
      
      if (cmd == 'P' || cmd == 'p') { Kp = val; SerialBT.printf("Kp set to: %.4f\n", Kp); }
      else if (cmd == 'D' || cmd == 'd') { Kd = val; SerialBT.printf("Kd set to: %.4f\n", Kd); }
      else if (cmd == 'I' || cmd == 'i') { Ki = val; SerialBT.printf("Ki set to: %.4f\n", Ki); }
      else if (cmd == 'S' || cmd == 's') { BASE_SPEED = (int)val; SerialBT.printf("Speed set to: %d\n", BASE_SPEED); }
      else { SerialBT.println("Unknown command. Use P, D, I, or S followed by value (e.g. P0.5)"); }
    }
  }
}

// ---------- Setup -------------------------------------------
void setup() {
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

  SerialBT.begin("LineFollowerBT"); // Bluetooth device name
  Serial.println("=== PID LINE FOLLOWER READY ===");
  Serial.println("Bluetooth Started! Connect via Android to tune PID.");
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
  if (s1) { position -= 2000; activeSensors++; }
  if (s2) { position -= 1000; activeSensors++; }
  if (s3) { position += 0;    activeSensors++; }
  if (s4) { position += 1000; activeSensors++; }
  if (s5) { position += 2000; activeSensors++; }

  if (activeSensors == 0) {
    // We lost the line! Check memory to turn back towards it.
    if (lastActiveError < 0) return -3000; // Line went off to the left
    if (lastActiveError > 0) return 3000;  // Line went off to the right
    return 0; 
  }

  int currentError = position / activeSensors;
  lastActiveError = currentError;
  return currentError;
}

// ---------- Main loop ---------------------------------------
void loop() {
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
  // int speedReduction = abs(error) * 0.05; // Slow down on sharp turns
  // leftSpeed -= speedReduction;
  // rightSpeed -= speedReduction;

  // Constrain speeds to allowable range (-MAX_SPEED to MAX_SPEED)
  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  setLeftMotor(leftSpeed);
  setRightMotor(rightSpeed);

  // --- DIAGNOSTICS ---
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 500) {
    Serial.printf("Error: %d | LeftPWM: %d | RightPWM: %d\n", error, leftSpeed, rightSpeed);
    lastPrint = millis();
  }
  
  // Note: No delay() here. PID loop runs as fast as possible.
}
