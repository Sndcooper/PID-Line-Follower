// ============================================================
// Simple Forward Mover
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
    digitalWrite(motor::IN3, HIGH);
    digitalWrite(motor::IN4, LOW);
  } else {
    digitalWrite(motor::IN3, LOW);
    digitalWrite(motor::IN4, HIGH);
    pwm = -pwm;
  }
  ledcWrite(LEDC_CH_ENB, constrain(pwm, 0, 255));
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

  // IR Sensor pins
  pinMode(ir::LEFT_MIDDLE, INPUT);
  pinMode(ir::MIDDLE, INPUT);
  pinMode(ir::RIGHT_MIDDLE, INPUT);

  Serial.println("=== LINE FOLLOWER READY ===");
}

// ---------- Main loop ---------------------------------------
void loop() {
  // Read the 3 middle IR sensors
  int leftSensor = digitalRead(ir::LEFT_MIDDLE);
  int midSensor = digitalRead(ir::MIDDLE);
  int rightSensor = digitalRead(ir::RIGHT_MIDDLE);

  // Assuming HIGH means line detected (Change to LOW if your sensors are active-low)
  bool lineLeft = (leftSensor == HIGH);
  bool lineMid = (midSensor == HIGH);
  bool lineRight = (rightSensor == HIGH);

  if (lineMid) {
    // Line is centered -> go straight
    setLeftMotor(BASE_SPEED);
    setRightMotor(BASE_SPEED);
  } else if (lineLeft) {
    // Line is to the left -> turn left
    setLeftMotor(0);
    setRightMotor(BASE_SPEED);
  } else if (lineRight) {
    // Line is to the right -> turn right
    setLeftMotor(BASE_SPEED);
    setRightMotor(0);
  } else {
    // Lost line -> Stop to prevent running away
    setLeftMotor(0);
    setRightMotor(0);
  }

  delay(10);
}
