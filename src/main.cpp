/*
 * SIMPLE MOTOR TEST CODE
 * ======================
 * This code ONLY turns on the motors. No WiFi, no PID, no encoders.
 * 
 * ⚠️ CRITICAL REASON WHY ONLY ONE MOTOR IS RUNNING ⚠️
 * You are using pins SD1 (8), CMD (11), SD0 (7), and CLK (6) for IN1, IN2, IN3, IN4.
 * The ESP8266 uses these EXACT pins to read its own memory. 
 * Because the ESP is constantly talking to its memory, it is sending random, 
 * high-speed signals to your motor driver. This causes the motors to behave 
 * randomly (or only one to run) and will eventually crash the board.
 * 
 * YOU MUST MOVE IN1, IN2, IN3, IN4 TO DIFFERENT PINS.
 * 
 * Suggested Safe Pins for IN1-IN4 (since D0-D3 are used for encoders):
 * IN1 -> D4 (GPIO2)
 * IN2 -> D5 (GPIO14)
 * IN3 -> D6 (GPIO12)
 * IN4 -> RX (GPIO3)  <-- Note: You won't be able to use Serial Monitor if you use RX
 */

#include <Arduino.h>

// Motor Pins
#define ENA D7
#define ENB D8

// --- CHANGE THESE PINS ON YOUR ACTUAL WIRING ---
// Currently set to the flash pins you requested, but THEY WILL NOT WORK PROPERLY.
#define IN1 8  // SD1
#define IN2 11 // CMD
#define IN3 7  // SD0
#define IN4 6  // CLK

void setup() {
  // Set all motor control pins to outputs
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
}

void loop() {
  // --- MOVE FORWARD ---
  // Left Motor Forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, 512); // Half speed (0-1023)

  // Right Motor Forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, 512); // Half speed (0-1023)

  delay(2000); // Run for 2 seconds

  // --- STOP ---
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  
  delay(1000); // Stop for 1 second

  // --- MOVE BACKWARD ---
  // Left Motor Backward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, 512);

  // Right Motor Backward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, 512);

  delay(2000); // Run for 2 seconds

  // --- STOP ---
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  
  delay(1000); // Stop for 1 second
}
