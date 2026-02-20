/*
 * WARNING: You have specified IN1, IN2, IN3, IN4 to be connected to SD1, CMD, SD0, CLK.
 * On the ESP8266 (NodeMCU), these pins (GPIO 6, 7, 8, 11) are used for the internal SPI flash memory.
 * USING THESE PINS WILL CAUSE THE ESP8266 TO CRASH IMMEDIATELY. 
 * Please reassign IN1, IN2, IN3, IN4 to safe pins (e.g., D4, D5, D6, RX, TX).
 * 
 * WARNING 2: D0 (GPIO16) does not support hardware interrupts. The right encoder interrupt 
 * is attached to D1 instead.
 */

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ArduinoOTA.h>
#include <PID_v1.h>

// WiFi Credentials
const char* ssid = "Al";
const char* password = "Aluminium";

// Motor Pins
#define ENA D7
#define ENB D8
// WARNING: SD1, CMD, SD0, CLK will crash the ESP8266. Change these!
#define IN1 8  // SD1
#define IN2 11 // CMD
#define IN3 7  // SD0
#define IN4 6  // CLK

// Encoder Pins
#define LEFT_ENC_A D2
#define LEFT_ENC_B D3
#define RIGHT_ENC_A D0
#define RIGHT_ENC_B D1

// Encoders
volatile long leftTicks = 0;
volatile long rightTicks = 0;

void IRAM_ATTR leftEncISR() {
  if (digitalRead(LEFT_ENC_A) == digitalRead(LEFT_ENC_B)) {
    leftTicks++;
  } else {
    leftTicks--;
  }
}

void IRAM_ATTR rightEncISR() {
  // Attached to D1 because D0 doesn't support interrupts
  if (digitalRead(RIGHT_ENC_A) == digitalRead(RIGHT_ENC_B)) {
    rightTicks++;
  } else {
    rightTicks--;
  }
}

// PID Variables
double leftTargetSpeed = 0, leftCurrentSpeed = 0, leftPWM = 0;
double rightTargetSpeed = 0, rightCurrentSpeed = 0, rightPWM = 0;

// PID Tuning Parameters (Adjust these)
double Kp = 2.0, Ki = 5.0, Kd = 1.0;

PID leftPID(&leftCurrentSpeed, &leftPWM, &leftTargetSpeed, Kp, Ki, Kd, DIRECT);
PID rightPID(&rightCurrentSpeed, &rightPWM, &rightTargetSpeed, Kp, Ki, Kd, DIRECT);

unsigned long lastTime = 0;

void applyMotorPWM(double lPWM, double rPWM) {
  if (lPWM >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, lPWM);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -lPWM);
  }

  if (rPWM >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, rPWM);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, -rPWM);
  }
}

// Function to set target speeds
void setMotorSpeeds(double leftTarget, double rightTarget) {
  leftTargetSpeed = leftTarget;
  rightTargetSpeed = rightTarget;
}

void setup() {
  Serial.begin(115200);

  // Setup WiFi & OTA
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  while (WiFi.waitForConnectResult() != WL_CONNECTED) {
    delay(5000);
    ESP.restart();
  }
  ArduinoOTA.begin();

  // Setup Pins
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(LEFT_ENC_A, INPUT_PULLUP);
  pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), leftEncISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B), rightEncISR, CHANGE);

  // Setup PID
  leftPID.SetMode(AUTOMATIC);
  leftPID.SetOutputLimits(-1023, 1023); // ESP8266 analogWrite range is 0-1023 by default
  leftPID.SetSampleTime(100);

  rightPID.SetMode(AUTOMATIC);
  rightPID.SetOutputLimits(-1023, 1023);
  rightPID.SetSampleTime(100);

  // Example: Set target speed to 50 ticks per 100ms
  setMotorSpeeds(50, 50);
}

void loop() {
  ArduinoOTA.handle();

  unsigned long now = millis();
  if (now - lastTime >= 100) {
    noInterrupts();
    long lTicks = leftTicks;
    long rTicks = rightTicks;
    leftTicks = 0;
    rightTicks = 0;
    interrupts();

    leftCurrentSpeed = lTicks;
    rightCurrentSpeed = rTicks;

    leftPID.Compute();
    rightPID.Compute();

    applyMotorPWM(leftPWM, rightPWM);

    lastTime = now;
  }
}
