/*
 * ENCODER DIAGNOSTIC TEST
 * -----------------------
 * Tests ONE motor at a time and prints raw encoder counts.
 * Helps verify:
 *   1. Which encoder belongs to which motor
 *   2. If direction (forward = positive count) is correct
 *   3. If encoder is responding at all
 *
 * Serial commands (115200 baud):
 *   L  - run LEFT motor forward  at 50% PWM for 2s
 *   R  - run RIGHT motor forward at 50% PWM for 2s
 *   LR - run LEFT motor reverse for 2s
 *   RR - run RIGHT motor reverse for 2s
 *   H  - run LEFT motor at higher PWM (80%) for 2s
 *   HR - run RIGHT motor forward at higher PWM (80%) for 2s
 *   S  - stop both motors
 *   P  - print current raw encoder counts
 *   Z  - zero (reset) both encoder counts
 *   A  - auto-test all 4 combos
 *
 * Restore original code: rename main_backup.cpp -> main.cpp
 */

#include <Arduino.h>

/* Motor Driver Pins */
constexpr int ENA = 21, ENB = 19;
constexpr int IN1 = 32, IN2 = 33, IN3 = 25, IN4 = 26;

/* Encoder Pins */
constexpr int L_C1 = 14, L_C2 = 27;
constexpr int R_C1 = 18, R_C2 = 5;

/* PWM */
constexpr int PWM_FREQ = 20000;
constexpr int PWM_BITS = 8;
constexpr int L_CH = 0, R_CH = 1;

/* Raw encoder tick counters */
volatile long lEncCnt = 0;
volatile long rEncCnt = 0;

/* ISR: XOR for CHANGE mode */
void IRAM_ATTR lISR() {
  lEncCnt += (digitalRead(L_C1) ^ digitalRead(L_C2)) ? 1 : -1;
}
void IRAM_ATTR rISR() {
  rEncCnt += (digitalRead(R_C1) ^ digitalRead(R_C2)) ? -1 : 1;
}

/* Motor helpers */
void stopMotors() {
  ledcWrite(L_CH, 0);
  ledcWrite(R_CH, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void setLeftFwd()  { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
void setLeftRev()  { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  }
void setRightFwd() { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);  }
void setRightRev() { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); }

/* Run one motor test */
void runMotorTest(bool left, bool forward, int pwm) {
  stopMotors();
  delay(200);

  noInterrupts();
  lEncCnt = 0;
  rEncCnt = 0;
  interrupts();

  const char* motorName = left ? "LEFT" : "RIGHT";
  const char* dirName   = forward ? "FWD" : "REV";

  Serial.printf("\n===== TESTING %s MOTOR %s @ PWM=%d =====\n", motorName, dirName, pwm);
  Serial.println("time(ms) | L_enc | R_enc | L_delta | R_delta");
  Serial.println("---------|-------|-------|---------|--------");

  if (left) {
    if (forward) setLeftFwd(); else setLeftRev();
  } else {
    if (forward) setRightFwd(); else setRightRev();
  }

  ledcWrite(left ? L_CH : R_CH, pwm);

  long prevL = 0, prevR = 0;
  for (int t = 0; t < 20; t++) {
    delay(100);
    long lc, rc;
    noInterrupts();
    lc = lEncCnt;
    rc = rEncCnt;
    interrupts();

    long dL = lc - prevL;
    long dR = rc - prevR;
    prevL = lc;
    prevR = rc;

    Serial.printf("  %4d   | %5ld | %5ld | %+6ld  | %+6ld\n",
                  (t + 1) * 100, lc, rc, dL, dR);
  }

  stopMotors();

  long finalL, finalR;
  noInterrupts();
  finalL = lEncCnt;
  finalR = rEncCnt;
  interrupts();

  Serial.println("---------|-------|-------|---------|--------");
  Serial.printf("FINAL    | %5ld | %5ld\n", finalL, finalR);
  Serial.println();

  bool lMoved = abs(finalL) > 5;
  bool rMoved = abs(finalR) > 5;

  if (left) {
    Serial.println("EXPECTED: Left encoder should change, Right ~0");
    if (lMoved && !rMoved) Serial.println("  >> OK: Only LEFT encoder responded");
    else if (!lMoved && rMoved) Serial.println("  >> SWAPPED! RIGHT encoder responded to LEFT motor!");
    else if (lMoved && rMoved) Serial.println("  >> BOTH encoders moved - check wiring");
    else Serial.println("  >> NEITHER encoder responded - check encoder connection!");

    if (lMoved) {
      if (forward && finalL > 0) Serial.println("  >> Direction OK: Forward = positive");
      else if (forward && finalL < 0) Serial.println("  >> Direction INVERTED: Forward gave negative count");
      else if (!forward && finalL < 0) Serial.println("  >> Direction OK: Reverse = negative");
      else if (!forward && finalL > 0) Serial.println("  >> Direction INVERTED: Reverse gave positive count");
    }
  } else {
    Serial.println("EXPECTED: Right encoder should change, Left ~0");
    if (rMoved && !lMoved) Serial.println("  >> OK: Only RIGHT encoder responded");
    else if (!rMoved && lMoved) Serial.println("  >> SWAPPED! LEFT encoder responded to RIGHT motor!");
    else if (lMoved && rMoved) Serial.println("  >> BOTH encoders moved - check wiring");
    else Serial.println("  >> NEITHER encoder responded - check encoder connection!");

    if (rMoved) {
      if (forward && finalR > 0) Serial.println("  >> Direction OK: Forward = positive");
      else if (forward && finalR < 0) Serial.println("  >> Direction INVERTED: Forward gave negative count");
      else if (!forward && finalR < 0) Serial.println("  >> Direction OK: Reverse = negative");
      else if (!forward && finalR > 0) Serial.println("  >> Direction INVERTED: Reverse gave positive count");
    }
  }
  Serial.println("==========================================\n");
}

unsigned long lastPrint = 0;

void printEncoders() {
  if (millis() - lastPrint < 500) return;
  lastPrint = millis();
  long lc, rc;
  noInterrupts();
  lc = lEncCnt;
  rc = rEncCnt;
  interrupts();
  Serial.printf("[LIVE] L_enc=%ld  R_enc=%ld\n", lc, rc);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n\n================================");
  Serial.println("   ENCODER DIAGNOSTIC TEST");
  Serial.println("================================");
  Serial.println("Pins:");
  Serial.printf("  Left  motor: ENA=GPIO%d, IN1=GPIO%d, IN2=GPIO%d\n", ENA, IN1, IN2);
  Serial.printf("  Right motor: ENB=GPIO%d, IN3=GPIO%d, IN4=GPIO%d\n", ENB, IN3, IN4);
  Serial.printf("  Left  encoder: C1=GPIO%d, C2=GPIO%d\n", L_C1, L_C2);
  Serial.printf("  Right encoder: C1=GPIO%d, C2=GPIO%d\n", R_C1, R_C2);
  Serial.println();

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  ledcSetup(L_CH, PWM_FREQ, PWM_BITS);
  ledcSetup(R_CH, PWM_FREQ, PWM_BITS);
  ledcAttachPin(ENA, L_CH);
  ledcAttachPin(ENB, R_CH);
  stopMotors();

  pinMode(L_C1, INPUT_PULLUP); pinMode(L_C2, INPUT_PULLUP);
  pinMode(R_C1, INPUT_PULLUP); pinMode(R_C2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_C1), lISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_C1), rISR, CHANGE);

  Serial.println("Commands (send in Serial Monitor):");
  Serial.println("  L  = Left motor forward 50%");
  Serial.println("  R  = Right motor forward 50%");
  Serial.println("  LR = Left motor reverse 50%");
  Serial.println("  RR = Right motor reverse 50%");
  Serial.println("  H  = Left motor forward 80%");
  Serial.println("  HR = Right motor forward 80%");
  Serial.println("  S  = Stop motors");
  Serial.println("  P  = Print encoder counts");
  Serial.println("  Z  = Zero encoder counts");
  Serial.println("  A  = Auto-test all (L fwd, R fwd, L rev, R rev)");
  Serial.println("\nLive encoder printed every 500ms.");
  Serial.println("TIP: Spin a wheel BY HAND to see if encoder responds!\n");
}

void loop() {
  printEncoders();

  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if      (cmd == "L")  runMotorTest(true,  true,  128);
    else if (cmd == "R")  runMotorTest(false, true,  128);
    else if (cmd == "LR") runMotorTest(true,  false, 128);
    else if (cmd == "RR") runMotorTest(false, false, 128);
    else if (cmd == "H")  runMotorTest(true,  true,  204);
    else if (cmd == "HR") runMotorTest(false, true,  204);
    else if (cmd == "S") {
      stopMotors();
      Serial.println("Motors stopped.");
    }
    else if (cmd == "P") {
      long lc, rc;
      noInterrupts(); lc = lEncCnt; rc = rEncCnt; interrupts();
      Serial.printf("L_enc = %ld   R_enc = %ld\n", lc, rc);
    }
    else if (cmd == "Z") {
      noInterrupts(); lEncCnt = 0; rEncCnt = 0; interrupts();
      Serial.println("Encoders zeroed.");
    }
    else if (cmd == "A") {
      Serial.println("\n>>> AUTO-TEST: Running all 4 tests <<<\n");
      runMotorTest(true,  true,  128);  delay(500);
      runMotorTest(false, true,  128);  delay(500);
      runMotorTest(true,  false, 128);  delay(500);
      runMotorTest(false, false, 128);
      Serial.println(">>> AUTO-TEST COMPLETE <<<\n");
    }
    else {
      Serial.println("Unknown command. Send L, R, LR, RR, H, HR, S, P, Z, or A");
    }
  }

  delay(10);
}
