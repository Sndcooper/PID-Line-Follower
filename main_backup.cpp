#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <PID_v1.h>

/* ═══════════ WiFi ═══════════ */
const char* ssid     = "Al";
const char* password = "Aluminium";

/* ═══════════ Motor Driver Pins ═══════════ */
constexpr int ENA = 21, ENB = 19;
constexpr int IN1 = 32, IN2 = 33, IN3 = 25, IN4 = 26;

/* ═══════════ Encoder Pins ═══════════ */
constexpr int L_C1 = 14, L_C2 = 27;
constexpr int R_C1 = 18, R_C2 = 5;

/* ═══════════ PWM ═══════════ */
constexpr int PWM_FREQ = 20000;
constexpr int PWM_BITS = 8;
constexpr int PWM_MAX  = 255;
constexpr int L_CH = 0, R_CH = 1;

/* ═══════════ Control Period ═══════════ */
constexpr int DT_MS = 100;              // 100 ms → 10 Hz

/* ═══════════ Encoder Counters ═══════════ */
volatile long lEncCnt = 0, rEncCnt = 0;
long lEncLast = 0, rEncLast = 0;

/* ═══════════ PID I/O (doubles for library) ═══════════ */
double lIn = 0, lOut = 0, lSet = 60;
double rIn = 0, rOut = 0, rSet = 60;
double lKp = 1.2, lKi = 0.8, lKd = 0.05;
double rKp = 1.2, rKi = 0.8, rKd = 0.05;

PID leftPID(&lIn, &lOut, &lSet, lKp, lKi, lKd, DIRECT);
PID rightPID(&rIn, &rOut, &rSet, rKp, rKi, rKd, DIRECT);

unsigned long lastCtrl = 0;
volatile bool sTuneActive = false;
String serialBuf;

/* ═══════════ Async Web Server + WebSocket ═══════════ */
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

/* ═══════════ Auto-Tune ═══════════ */
enum ATTarget { AT_NONE, AT_LEFT, AT_RIGHT, AT_BOTH };
ATTarget atTarget = AT_NONE;
bool atActive = false;

struct ATState {
  bool active = false;
  bool high = true;
  unsigned long switchMs = 0;
  int switches = 0;
  int goal = 12;
  float relHi = 190, relLo = 40, hyst = 4;
  float pMax = -1e6, pMin = 1e6;
  float hiPk = 0, loPk = 0;
  float sumAmp = 0; int nAmp = 0;
  float sumHalf = 0; int nHalf = 0;
  float ku = 0, tu = 0, nKp = 0, nKi = 0, nKd = 0;
  String msg = "idle";

  void start() {
    active = true; high = true; switchMs = millis();
    switches = 0; pMax = -1e6; pMin = 1e6;
    hiPk = loPk = 0; sumAmp = nAmp = sumHalf = nHalf = 0;
    ku = tu = nKp = nKi = nKd = 0; msg = "running";
  }
  void end(const String& s) { active = false; msg = s; }
};

ATState latS, ratS;

/* ═══════════ Log Buffer ═══════════ */
String atLog;
int logN = 0;

void addLog(const String& m) {
  String ln = "[" + String(millis() / 1000) + "s] " + m + "\n";
  atLog += ln; logN++;
  while (logN > 80) {
    int i = atLog.indexOf('\n');
    if (i >= 0) { atLog = atLog.substring(i + 1); logN--; } else break;
  }
}

/* ═══════════ ISRs ═══════════ */
// XOR of C1^C2 gives correct direction on both RISING and FALLING edges
void IRAM_ATTR lISR() { lEncCnt += (digitalRead(L_C1) ^ digitalRead(L_C2)) ? 1 : -1; }
void IRAM_ATTR rISR() { rEncCnt += (digitalRead(R_C1) ^ digitalRead(R_C2)) ? -1 : 1; }

/* ═══════════ Motor Helpers ═══════════ */
void setLeftDir(bool f) {
  digitalWrite(IN1, f ? LOW : HIGH);   // left motor wiring inverted
  digitalWrite(IN2, f ? HIGH : LOW);
}
void setRightDir(bool f) {
  digitalWrite(IN3, f ? HIGH : LOW);
  digitalWrite(IN4, f ? LOW : HIGH);
}
void driveMotors(int lp, int rp) {
  setLeftDir(lp >= 0); setRightDir(rp >= 0);
  ledcWrite(L_CH, constrain(abs(lp), 0, PWM_MAX));
  ledcWrite(R_CH, constrain(abs(rp), 0, PWM_MAX));
}
void stopMotors() {
  ledcWrite(L_CH, 0); ledcWrite(R_CH, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  lOut = rOut = 0;
}

/* ═══════════ Speed Sampling ═══════════ */
void sampleSpeeds() {
  long l, r;
  noInterrupts(); l = lEncCnt; r = rEncCnt; interrupts();
  float dt = DT_MS / 1000.0f;
  lIn = (l - lEncLast) / dt;
  rIn = (r - rEncLast) / dt;
  lEncLast = l; rEncLast = r;
}

/* ═══════════ Auto-Tune Per Motor ═══════════ */
bool processAT(ATState& s, double spd, double sp, const char* tag) {
  if (!s.active) return false;
  if (spd > s.pMax) s.pMax = spd;
  if (spd < s.pMin) s.pMin = spd;

  bool sw = false;
  if (s.high  && spd > sp + s.hyst) sw = true;
  if (!s.high && spd < sp - s.hyst) sw = true;
  if (!sw) return false;

  unsigned long now = millis();
  float half = (now - s.switchMs) / 1000.0f;
  s.switchMs = now;
  if (half > 0.02f && half < 10.0f) { s.sumHalf += half; s.nHalf++; }

  if (s.high) s.hiPk = s.pMax; else s.loPk = s.pMin;
  if (s.hiPk > s.loPk) {
    float a = (s.hiPk - s.loPk) * 0.5f;
    if (a > 0.01f) { s.sumAmp += a; s.nAmp++; }
  }

  s.pMax = -1e6; s.pMin = 1e6;
  s.high = !s.high; s.switches++;

  addLog(String(tag) + " sw#" + String(s.switches) +
         " spd=" + String(spd, 1) + " relay->" + (s.high ? "HI" : "LO") +
         " halfT=" + String(half, 3) + "s");

  if (s.switches >= s.goal) {
    if (s.nHalf < 3 || s.nAmp < 3) {
      s.end("fail:few-osc");
      addLog(String(tag) + " FAIL: insufficient oscillation data");
      return true;
    }
    float d = (s.relHi - s.relLo) / 2.0f;
    float a = s.sumAmp / s.nAmp;
    float ht = s.sumHalf / s.nHalf;
    s.tu = 2.0f * ht;
    if (a < 0.01f || s.tu < 0.01f) {
      s.end("fail:bad-data");
      addLog(String(tag) + " FAIL: amp=" + String(a, 2) + " Tu=" + String(s.tu, 3));
      return true;
    }
    s.ku = (4.0f * d) / (PI * a);
    s.nKp = 0.6f * s.ku;
    s.nKi = 1.2f * s.ku / s.tu;
    s.nKd = 0.075f * s.ku * s.tu;
    s.end("done");
    addLog(String(tag) + " DONE Ku=" + String(s.ku, 3) + " Tu=" + String(s.tu, 3) + "s");
    addLog(String(tag) + " -> Kp=" + String(s.nKp, 3) + " Ki=" + String(s.nKi, 3) + " Kd=" + String(s.nKd, 4));
    return true;
  }
  return false;
}

void beginAT(ATTarget t) {
  atTarget = t; atActive = true;
  atLog = ""; logN = 0;
  leftPID.SetMode(MANUAL); rightPID.SetMode(MANUAL);

  if (t == AT_LEFT  || t == AT_BOTH) { latS.start(); addLog("LEFT auto-tune started (set=" + String(lSet, 1) + ")"); }
  if (t == AT_RIGHT || t == AT_BOTH) { ratS.start(); addLog("RIGHT auto-tune started (set=" + String(rSet, 1) + ")"); }

  int lp = (t == AT_LEFT || t == AT_BOTH) ? (int)latS.relHi : 0;
  int rp = (t == AT_RIGHT || t == AT_BOTH) ? (int)ratS.relHi : 0;
  driveMotors(lp, rp);
}

void endAT(const String& reason) {
  if (latS.active) latS.end(reason);
  if (ratS.active) ratS.end(reason);
  atActive = false; atTarget = AT_NONE;
  stopMotors();
  leftPID.SetMode(AUTOMATIC); rightPID.SetMode(AUTOMATIC);
  addLog("Auto-tune ended: " + reason);
}

void tickAT() {
  sampleSpeeds();
  int lp = 0, rp = 0;

  if (latS.active) {
    processAT(latS, lIn, lSet, "LEFT");
    if (latS.active) lp = latS.high ? (int)latS.relHi : (int)latS.relLo;
  }
  if (ratS.active) {
    processAT(ratS, rIn, rSet, "RIGHT");
    if (ratS.active) rp = ratS.high ? (int)ratS.relHi : (int)ratS.relLo;
  }
  driveMotors(lp, rp);

  /* Check if all target motors finished */
  bool allDone = true;
  if ((atTarget == AT_LEFT  || atTarget == AT_BOTH) && latS.active) allDone = false;
  if ((atTarget == AT_RIGHT || atTarget == AT_BOTH) && ratS.active) allDone = false;

  if (allDone) {
    if (latS.msg == "done") {
      lKp = latS.nKp; lKi = latS.nKi; lKd = latS.nKd;
      leftPID.SetTunings(lKp, lKi, lKd);
      addLog("Applied LEFT  Kp=" + String(lKp, 3) + " Ki=" + String(lKi, 3) + " Kd=" + String(lKd, 4));
    }
    if (ratS.msg == "done") {
      rKp = ratS.nKp; rKi = ratS.nKi; rKd = ratS.nKd;
      rightPID.SetTunings(rKp, rKi, rKd);
      addLog("Applied RIGHT Kp=" + String(rKp, 3) + " Ki=" + String(rKi, 3) + " Kd=" + String(rKd, 4));
    }
    atActive = false; atTarget = AT_NONE;
    stopMotors();
    leftPID.SetMode(AUTOMATIC); rightPID.SetMode(AUTOMATIC);
    addLog("Auto-tune complete. PID re-enabled.");
  }
}

void tickPID() {
  sampleSpeeds();
  leftPID.Compute();
  rightPID.Compute();
  driveMotors((int)lOut, (int)rOut);
}

/* ═══════════ Serial Plotter ═══════════ */
void plotSerial() {
  Serial.print("LeftSet:");   Serial.print(lSet, 1);
  Serial.print(",LeftSpd:");  Serial.print(lIn, 1);
  Serial.print(",RightSet:"); Serial.print(rSet, 1);
  Serial.print(",RightSpd:"); Serial.print(rIn, 1);
  Serial.print(",LeftPWM:");  Serial.print((int)lOut);
  Serial.print(",RightPWM:"); Serial.println((int)rOut);
}

/* ═══════════ Serial Auto-Tune System ═══════════ */
constexpr int STP_N  = 60;   // 3s at 50ms
constexpr int STP_MS = 50;   // sample interval
float stBuf[STP_N];

struct FitResult { float ssSpd, K, tau, L; int pwm; bool ok; };

FitResult doStepTest(bool left, int pwm) {
  FitResult f = {0,0,0,0,pwm,false};
  stopMotors(); delay(600);
  noInterrupts();
  if (left) lEncCnt = 0; else rEncCnt = 0;
  interrupts();
  long prev = 0;
  if (left) { setLeftDir(true); ledcWrite(L_CH, pwm); }
  else      { setRightDir(true); ledcWrite(R_CH, pwm); }
  float dt = STP_MS / 1000.0f;
  for (int i = 0; i < STP_N; i++) {
    delay(STP_MS);
    long enc;
    noInterrupts(); enc = left ? lEncCnt : rEncCnt; interrupts();
    stBuf[i] = (enc - prev) / dt;
    prev = enc;
  }
  stopMotors();
  int s0 = STP_N * 7 / 10;
  float sum = 0;
  for (int i = s0; i < STP_N; i++) sum += fabs(stBuf[i]);
  f.ssSpd = sum / (STP_N - s0);
  if (f.ssSpd < 2.0f) return f;
  f.K = f.ssSpd / (float)pwm;
  float t5 = f.ssSpd * 0.05f, t63 = f.ssSpd * 0.632f;
  f.L = dt;
  for (int i = 0; i < STP_N; i++) if (fabs(stBuf[i]) > t5) { f.L = i * dt; break; }
  if (f.L < dt) f.L = dt;
  f.tau = 0.1f;
  for (int i = 0; i < STP_N; i++) if (fabs(stBuf[i]) > t63) { f.tau = i * dt - f.L; break; }
  if (f.tau < dt) f.tau = dt;
  f.ok = true;
  return f;
}

void computeIMC(float K, float tau, float L, float lam,
                float& kp, float& ki, float& kd) {
  if (lam < L) lam = L;
  kp = tau / (K * (lam + L));
  ki = kp / tau;
  kd = kp * tau * L / (2.0f * tau + L);
}

void runSerialTune(bool doL, bool doR) {
  sTuneActive = true;
  if (atActive) endAT("serial-tune");
  leftPID.SetMode(MANUAL); rightPID.SetMode(MANUAL);
  stopMotors(); delay(300);
  Serial.println(F("\n========================================"));
  Serial.println(F("  ESP32 Serial PID Auto-Tuner (IMC)"));
  Serial.println(F("========================================\n"));
  int pwms[] = {50, 100, 150, 200, 250};
  int nP = 5;
  for (int m = 0; m < 2; m++) {
    bool isL = (m == 0);
    if (isL && !doL) continue;
    if (!isL && !doR) continue;
    Serial.printf("\n-- %s MOTOR --\n", isL ? "LEFT" : "RIGHT");
    Serial.println(F(" PWM | SS(pps) | K(pps/pwm) | tau(s) | L(s)"));
    Serial.println(F("-----|---------|------------|--------|------"));
    FitResult fits[5]; int nOk = 0;
    for (int i = 0; i < nP; i++) {
      Serial.printf(" Testing PWM=%d...", pwms[i]);
      fits[i] = doStepTest(isL, pwms[i]);
      if (fits[i].ok) {
        Serial.printf("\r %3d | %6.1f  |   %6.4f   | %5.3f  | %5.3f\n",
          fits[i].pwm, fits[i].ssSpd, fits[i].K, fits[i].tau, fits[i].L);
        nOk++;
      } else {
        Serial.printf("\r %3d | (no response)\n", pwms[i]);
      }
    }
    if (nOk == 0) {
      Serial.println(F("  ERROR: No valid readings! Check encoder!"));
      continue;
    }
    float target = isL ? lSet : rSet;
    int best = 0; float bestD = 1e9;
    for (int i = 0; i < nP; i++) {
      if (!fits[i].ok) continue;
      float d = fabs(fits[i].ssSpd - target);
      if (d < bestD) { bestD = d; best = i; }
    }
    FitResult& bm = fits[best];
    Serial.printf("\nBest match for setpoint %.0f: PWM=%d (SS=%.1f pps)\n",
      target, bm.pwm, bm.ssSpd);
    Serial.printf("  Model: K=%.4f  tau=%.3fs  L=%.3fs\n\n", bm.K, bm.tau, bm.L);
    float aKp,aKi,aKd, mKp,mKi,mKd, cKp,cKi,cKd;
    computeIMC(bm.K, bm.tau, bm.L, 0.25f*bm.tau, aKp, aKi, aKd);
    computeIMC(bm.K, bm.tau, bm.L, 1.0f *bm.tau, mKp, mKi, mKd);
    computeIMC(bm.K, bm.tau, bm.L, 3.0f *bm.tau, cKp, cKi, cKd);
    cKd = 0;
    Serial.println(F("  Tuning        |    Kp    |    Ki    |    Kd"));
    Serial.println(F("  --------------|----------|----------|--------"));
    Serial.printf( "  Aggressive    | %7.4f  | %7.4f  | %6.4f\n", aKp, aKi, aKd);
    Serial.printf( "  Moderate  (*) | %7.4f  | %7.4f  | %6.4f\n", mKp, mKi, mKd);
    Serial.printf( "  Conservative  | %7.4f  | %7.4f  | %6.4f\n", cKp, cKi, cKd);
    Serial.println(F("  (* = applied)\n"));
    if (isL) {
      lKp = mKp; lKi = mKi; lKd = mKd;
      leftPID.SetTunings(lKp, lKi, lKd);
    } else {
      rKp = mKp; rKi = mKi; rKd = mKd;
      rightPID.SetTunings(rKp, rKi, rKd);
    }
  }
  Serial.println(F("\n-- VERIFICATION (5s PID run) --"));
  Serial.println(F("  t(s) | L:spd/set  | R:spd/set  | Lpwm | Rpwm"));
  Serial.println(F("  -----|------------|------------|------|------"));
  leftPID.SetMode(AUTOMATIC); rightPID.SetMode(AUTOMATIC);
  noInterrupts(); lEncCnt = rEncCnt = 0; interrupts();
  lEncLast = rEncLast = 0; lIn = rIn = 0;
  for (int i = 0; i < 50; i++) {
    delay(DT_MS);
    sampleSpeeds();
    leftPID.Compute(); rightPID.Compute();
    driveMotors((int)lOut, (int)rOut);
    if (i % 5 == 0)
      Serial.printf("  %4.1f | %5.1f/%-3.0f  | %5.1f/%-3.0f  | %4d | %4d\n",
        (i+1)*0.1f, lIn, lSet, rIn, rSet, (int)lOut, (int)rOut);
  }
  stopMotors(); leftPID.SetMode(MANUAL);
  Serial.println(F("\n========================================"));
  Serial.println(F("  FINAL PID VALUES"));
  Serial.printf( "  LEFT:  Kp=%.4f  Ki=%.4f  Kd=%.4f\n", lKp, lKi, lKd);
  Serial.printf( "  RIGHT: Kp=%.4f  Ki=%.4f  Kd=%.4f\n", rKp, rKi, rKd);
  Serial.println(F("========================================"));
  Serial.println(F("Send 'start' to run PID, 'help' for cmds\n"));
  sTuneActive = false;
}

void handleSerialCmd(const String& cmd) {
  if (cmd == "tune" || cmd == "tune both") runSerialTune(true, true);
  else if (cmd == "tune left")  runSerialTune(true, false);
  else if (cmd == "tune right") runSerialTune(false, true);
  else if (cmd == "stop") {
    if (atActive) endAT("serial");
    sTuneActive = false;
    leftPID.SetMode(MANUAL); rightPID.SetMode(MANUAL);
    stopMotors();
    Serial.println(F("Stopped."));
  }
  else if (cmd == "start" || cmd == "go") {
    sTuneActive = false;
    leftPID.SetMode(AUTOMATIC); rightPID.SetMode(AUTOMATIC);
    Serial.println(F("PID running."));
  }
  else if (cmd == "status") {
    Serial.printf("Set: L=%.0f R=%.0f  Spd: L=%.1f R=%.1f\n", lSet, rSet, lIn, rIn);
    Serial.printf("PID L: Kp=%.4f Ki=%.4f Kd=%.4f\n", lKp, lKi, lKd);
    Serial.printf("PID R: Kp=%.4f Ki=%.4f Kd=%.4f\n", rKp, rKi, rKd);
    Serial.printf("PWM: L=%d R=%d  AT=%s\n", (int)lOut, (int)rOut, atActive?"yes":"no");
  }
  else if (cmd.startsWith("set ")) {
    String rest = cmd.substring(4);
    int sp = rest.indexOf(' ');
    if (sp > 0) {
      String key = rest.substring(0, sp);
      float val = rest.substring(sp + 1).toFloat();
      if      (key == "lkp") { lKp = val; leftPID.SetTunings(lKp, lKi, lKd); }
      else if (key == "lki") { lKi = val; leftPID.SetTunings(lKp, lKi, lKd); }
      else if (key == "lkd") { lKd = val; leftPID.SetTunings(lKp, lKi, lKd); }
      else if (key == "rkp") { rKp = val; rightPID.SetTunings(rKp, rKi, rKd); }
      else if (key == "rki") { rKi = val; rightPID.SetTunings(rKp, rKi, rKd); }
      else if (key == "rkd") { rKd = val; rightPID.SetTunings(rKp, rKi, rKd); }
      else if (key == "sp")  { lSet = rSet = val; }
      else if (key == "lsp") { lSet = val; }
      else if (key == "rsp") { rSet = val; }
      else { Serial.println(F("Unknown param")); return; }
      Serial.printf("OK %s = %.4f\n", key.c_str(), val);
    }
  }
  else if (cmd == "sweep") {
    sTuneActive = true;
    leftPID.SetMode(MANUAL); rightPID.SetMode(MANUAL);
    stopMotors(); delay(500);
    noInterrupts(); lEncCnt = rEncCnt = 0; interrupts();
    lEncLast = rEncLast = 0;
    Serial.println(F("\n PWM | L(pps) | R(pps)"));
    Serial.println(F("-----|--------|--------"));
    for (int p = 20; p <= 250; p += 10) {
      driveMotors(p, p);
      delay(400); sampleSpeeds(); delay(DT_MS); sampleSpeeds();
      Serial.printf(" %3d | %6.1f | %6.1f\n", p, lIn, rIn);
    }
    stopMotors();
    Serial.println(F("Done.\n"));
    sTuneActive = false;
  }
  else if (cmd == "help") {
    Serial.println(F("\n=== Serial Commands ==="));
    Serial.println(F("tune [left|right|both] - auto-tune PID"));
    Serial.println(F("sweep    - PWM vs speed characterization"));
    Serial.println(F("start    - start PID control"));
    Serial.println(F("stop     - stop everything"));
    Serial.println(F("status   - show current values"));
    Serial.println(F("set <param> <val> - change parameter"));
    Serial.println(F("  params: lkp lki lkd rkp rki rkd sp lsp rsp"));
    Serial.println(F("help     - this message\n"));
  }
  else Serial.println(F("? Unknown cmd. Send 'help'"));
}

void processSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      serialBuf.trim();
      if (serialBuf.length() > 0) handleSerialCmd(serialBuf);
      serialBuf = "";
    } else {
      serialBuf += c;
    }
  }
}

/* ═══════════ WebSocket: push JSON to all clients ═══════════ */
char wsBuf[384];

void wsPush() {
  if (ws.count() == 0) return;
  int n = snprintf(wsBuf, sizeof(wsBuf),
    "{\"ls\":%.2f,\"lkp\":%.4f,\"lki\":%.4f,\"lkd\":%.4f,"
    "\"lv\":%.2f,\"lp\":%d,\"le\":%.2f,"
    "\"rs\":%.2f,\"rkp\":%.4f,\"rki\":%.4f,\"rkd\":%.4f,"
    "\"rv\":%.2f,\"rp\":%d,\"re\":%.2f,"
    "\"at\":%s,\"am\":\"%s\","
    "\"las\":%d,\"lag\":%d,\"ras\":%d,\"rag\":%d}",
    lSet, lKp, lKi, lKd,
    lIn, (int)lOut, lSet - lIn,
    rSet, rKp, rKi, rKd,
    rIn, (int)rOut, rSet - rIn,
    atActive ? "true" : "false",
    latS.active ? latS.msg.c_str() : (ratS.active ? ratS.msg.c_str() : "idle"),
    latS.switches, latS.goal, ratS.switches, ratS.goal);
  ws.textAll(wsBuf, n);
}

/* ═══════════ WebSocket: handle incoming commands ═══════════ */
void handleWsMsg(const char* data) {
  String d(data);
  // Commands: "set:lsp=60,lkp=1.2,..." or "at:left" or "stop" or "start"
  if (d.startsWith("set:")) {
    String p = d.substring(4);
    // Parse key=value pairs
    while (p.length() > 0) {
      int eq = p.indexOf('=');
      if (eq < 0) break;
      String key = p.substring(0, eq);
      int comma = p.indexOf(',', eq);
      String val = (comma >= 0) ? p.substring(eq + 1, comma) : p.substring(eq + 1);
      float v = val.toFloat();

      if      (key == "lsp") lSet = v;
      else if (key == "lkp") lKp = v;
      else if (key == "lki") lKi = v;
      else if (key == "lkd") lKd = v;
      else if (key == "rsp") rSet = v;
      else if (key == "rkp") rKp = v;
      else if (key == "rki") rKi = v;
      else if (key == "rkd") rKd = v;

      if (comma >= 0) p = p.substring(comma + 1);
      else break;
    }
    leftPID.SetTunings(lKp, lKi, lKd);
    rightPID.SetTunings(rKp, rKi, rKd);
  }
  else if (d == "at:left")  beginAT(AT_LEFT);
  else if (d == "at:right") beginAT(AT_RIGHT);
  else if (d == "at:both")  beginAT(AT_BOTH);
  else if (d == "at:stop")  endAT("user-stop");
  else if (d == "stop") {
    if (atActive) endAT("user-stop");
    leftPID.SetMode(MANUAL); rightPID.SetMode(MANUAL);
    stopMotors();
  }
  else if (d == "start") {
    leftPID.SetMode(AUTOMATIC); rightPID.SetMode(AUTOMATIC);
  }
  else if (d == "log") {
    // Send log to requesting client – but textAll is fine here
    ws.textAll(String("{\"log\":\"") + atLog + "\"}");
  }
}

void onWsEvent(AsyncWebSocket* s, AsyncWebSocketClient* c,
               AwsEventType type, void* arg, uint8_t* data, size_t len) {
  if (type == WS_EVT_DATA) {
    AwsFrameInfo* info = (AwsFrameInfo*)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
      data[len] = 0;
      handleWsMsg((char*)data);
    }
  }
}

/* ═══════════ WiFi ═══════════ */
void connectWiFi() {
  WiFi.mode(WIFI_STA); WiFi.begin(ssid, password);
  Serial.print("WiFi");
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    Serial.print('.'); delay(300);
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("IP: "); Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi timeout");
  }
}

/* ═══════════ HTML Page (served once, then WebSocket for data) ═══════════ */
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 PID Tuner</title>
<style>
*{box-sizing:border-box}
body{margin:0;padding:12px;background:#0a0e1a;color:#c8d6e5;font:14px/1.4 system-ui,sans-serif}
h2{color:#4fc3f7;margin:0 0 10px}
.g{display:grid;grid-template-columns:1fr 1fr;gap:12px;max-width:920px}
.c{background:#151d2e;border:1px solid #253040;border-radius:10px;padding:14px}
.c h3{margin:0 0 10px;font-size:15px}
.c h3.l{color:#66bb6a}.c h3.r{color:#42a5f5}
.f{display:flex;align-items:center;margin:4px 0;gap:6px}
.f label{flex:1;font-size:13px;color:#90a4ae}
.f input{width:100px;padding:5px;background:#0a0e1a;color:#e0e0e0;border:1px solid #37474f;border-radius:5px;font-size:13px}
.v{background:#0a1020;border-radius:6px;padding:8px;margin-top:8px;font:12px 'Cascadia Mono',monospace;color:#78909c}
.v b{color:#ffb74d}
.bar{max-width:920px;margin:10px 0;display:flex;flex-wrap:wrap;gap:4px;align-items:center}
button{border:0;border-radius:6px;padding:7px 14px;cursor:pointer;font-weight:600;font-size:13px}
.ba{background:#66bb6a;color:#000}.bc{background:#5c6bc0;color:#fff}
.bt{background:#ffa726;color:#000}.bs{background:#ef5350;color:#fff}
.bm{background:#546e7a;color:#fff}.sep{color:#37474f;margin:0 4px}
canvas{border-radius:8px;border:1px solid #253040;background:#080c18;max-width:920px;width:100%}
#sb{max-width:920px;font:12px monospace;color:#78909c;margin:6px 0}
.dot{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:6px}
.ok{background:#66bb6a}.dc{background:#ef5350}.cn{background:#ffa726}
#lg{max-width:920px;width:100%;height:180px;background:#0a0e1a;border:1px solid #253040;
border-radius:8px;padding:8px;font:11px 'Cascadia Mono',monospace;color:#78909c;
overflow-y:auto;white-space:pre-wrap;box-sizing:border-box;margin-top:6px}
</style></head><body>
<h2>ESP32 Dual-PID Motor Tuner <span class="dot cn" id="dot"></span><span id="st" style="font-size:12px;color:#78909c">connecting</span></h2>
<div class="g">
 <div class="c"><h3 class="l">Left Motor</h3>
  <div class="f"><label>Set Speed (pps)</label><input id="lsp" type="number" step="1"></div>
  <div class="f"><label>Kp</label><input id="lkp" type="number" step="0.01"></div>
  <div class="f"><label>Ki</label><input id="lki" type="number" step="0.01"></div>
  <div class="f"><label>Kd</label><input id="lkd" type="number" step="0.001"></div>
  <div class="v" id="lv">--</div>
 </div>
 <div class="c"><h3 class="r">Right Motor</h3>
  <div class="f"><label>Set Speed (pps)</label><input id="rsp" type="number" step="1"></div>
  <div class="f"><label>Kp</label><input id="rkp" type="number" step="0.01"></div>
  <div class="f"><label>Ki</label><input id="rki" type="number" step="0.01"></div>
  <div class="f"><label>Kd</label><input id="rkd" type="number" step="0.001"></div>
  <div class="v" id="rv">--</div>
 </div>
</div>
<div class="bar">
 <button class="ba" onclick="apply()">Apply</button>
 <button class="bc" onclick="cpy(0)">L&#8594;R</button>
 <button class="bc" onclick="cpy(1)">R&#8594;L</button>
 <button class="bm" onclick="tx('stop')">Stop</button>
 <button class="bm" onclick="tx('start')">Start</button>
 <span class="sep">|</span>
 <button class="bt" onclick="tx('at:left')">Tune Left</button>
 <button class="bt" onclick="tx('at:right')">Tune Right</button>
 <button class="bt" onclick="tx('at:both')">Tune Both</button>
 <button class="bs" onclick="tx('at:stop')">Stop Tune</button>
</div>
<div id="sb">--</div>
<canvas id="cv" width="920" height="280"></canvas>
<div id="lg">Auto-tune log will appear here...</div>

<script>
const cv=document.getElementById('cv'),cx=cv.getContext('2d');
const H=[],MX=300;let F=true;
function si(id,v){const e=document.getElementById(id);if(F||document.activeElement!==e)e.value=v;}
const dot=document.getElementById('dot'),stl=document.getElementById('st');

/* ── WebSocket ── */
let sock,rt=0;
function conn(){
  sock=new WebSocket('ws://'+location.host+'/ws');
  sock.onopen=()=>{dot.className='dot ok';stl.textContent='connected';rt=0;};
  sock.onclose=()=>{dot.className='dot dc';stl.textContent='disconnected';setTimeout(conn,Math.min(1000*(++rt),5000));};
  sock.onerror=()=>{sock.close();};
  sock.onmessage=e=>{
    try{const d=JSON.parse(e.data);
    if(d.log!==undefined){const lb=document.getElementById('lg');lb.textContent=d.log;lb.scrollTop=lb.scrollHeight;return;}
    si('lsp',d.ls);si('lkp',d.lkp);si('lki',d.lki);si('lkd',d.lkd);
    si('rsp',d.rs);si('rkp',d.rkp);si('rki',d.rki);si('rkd',d.rkd);
    document.getElementById('lv').innerHTML=
      'Spd: <b>'+d.lv.toFixed(1)+'</b> / '+d.ls.toFixed(1)+' pps &nbsp; PWM: <b>'+d.lp+'</b> &nbsp; Err: <b>'+d.le.toFixed(1)+'</b>';
    document.getElementById('rv').innerHTML=
      'Spd: <b>'+d.rv.toFixed(1)+'</b> / '+d.rs.toFixed(1)+' pps &nbsp; PWM: <b>'+d.rp+'</b> &nbsp; Err: <b>'+d.re.toFixed(1)+'</b>';
    document.getElementById('sb').textContent=d.at
      ?'AUTO-TUNE ['+d.am+'] L:sw'+d.las+'/'+d.lag+' R:sw'+d.ras+'/'+d.rag
      :'PID active | L:'+d.lv.toFixed(1)+' R:'+d.rv.toFixed(1)+' pps';
    H.push({a:d.ls,b:d.lv,c:d.rs,d:d.rv});
    if(H.length>MX)H.shift();
    draw();F=false;
    if(d.at)tx('log');
    }catch(x){}
  };
}
conn();

function tx(m){if(sock&&sock.readyState===1)sock.send(m);}

function draw(){
  cx.clearRect(0,0,cv.width,cv.height);
  cx.strokeStyle='#1a2232';cx.lineWidth=1;
  for(let i=0;i<=4;i++){let y=i*cv.height/4;cx.beginPath();cx.moveTo(0,y);cx.lineTo(cv.width,y);cx.stroke();}
  if(!H.length)return;
  const mx=Math.max(20,...H.map(h=>Math.max(Math.abs(h.a),Math.abs(h.b),Math.abs(h.c),Math.abs(h.d))));
  const Y=v=>cv.height/2-(v/mx)*(cv.height/2-6),X=i=>i*(cv.width/Math.max(1,MX-1));
  function ln(k,c,w){cx.strokeStyle=c;cx.lineWidth=w;cx.beginPath();
    H.forEach((h,i)=>{let x=X(i),y=Y(h[k]);i?cx.lineTo(x,y):cx.moveTo(x,y);});cx.stroke();}
  ln('a','#ffd54f',1);ln('b','#66bb6a',2);ln('c','#90caf9',1);ln('d','#42a5f5',2);
  cx.font='11px monospace';
  cx.fillStyle='#ffd54f';cx.fillText('L Set',8,14);
  cx.fillStyle='#66bb6a';cx.fillText('L Spd',65,14);
  cx.fillStyle='#90caf9';cx.fillText('R Set',130,14);
  cx.fillStyle='#42a5f5';cx.fillText('R Spd',195,14);
}

function apply(){
  tx('set:lsp='+document.getElementById('lsp').value+
    ',lkp='+document.getElementById('lkp').value+
    ',lki='+document.getElementById('lki').value+
    ',lkd='+document.getElementById('lkd').value+
    ',rsp='+document.getElementById('rsp').value+
    ',rkp='+document.getElementById('rkp').value+
    ',rki='+document.getElementById('rki').value+
    ',rkd='+document.getElementById('rkd').value);
}

function cpy(d){
  const m=['lsp','lkp','lki','lkd'],n=['rsp','rkp','rki','rkd'];
  const s=d?n:m,t=d?m:n;
  for(let i=0;i<4;i++)document.getElementById(t[i]).value=document.getElementById(s[i]).value;
}
</script></body></html>
)rawliteral";

/* ═══════════════════════════════════════════
 *  PID Task – runs on Core 1 (default)
 * ═══════════════════════════════════════════ */
void pidLoop(void* param) {
  for (;;) {
    if (sTuneActive) { vTaskDelay(10); continue; }
    unsigned long now = millis();
    if (now - lastCtrl >= (unsigned long)DT_MS) {
      lastCtrl = now;
      if (atActive) tickAT();
      else          tickPID();
      plotSerial();
      wsPush();         // push data over WebSocket after each control tick
    }
    vTaskDelay(1);      // yield to other tasks
  }
}

/* ═══════════════════════════════════════════
 *  setup()
 * ═══════════════════════════════════════════ */
void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\n=== ESP32 Dual-PID Motor Tuner (Async+WS) ===");

  for (int p : {ENA, ENB, IN1, IN2, IN3, IN4}) pinMode(p, OUTPUT);
  for (int p : {L_C1, L_C2, R_C1, R_C2})       pinMode(p, INPUT);

  ledcSetup(L_CH, PWM_FREQ, PWM_BITS);
  ledcSetup(R_CH, PWM_FREQ, PWM_BITS);
  ledcAttachPin(ENA, L_CH);
  ledcAttachPin(ENB, R_CH);

  attachInterrupt(digitalPinToInterrupt(L_C1), lISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_C1), rISR, CHANGE);
  stopMotors();

  /* Configure PID controllers */
  leftPID.SetMode(AUTOMATIC);
  rightPID.SetMode(AUTOMATIC);
  leftPID.SetOutputLimits(-PWM_MAX, PWM_MAX);
  rightPID.SetOutputLimits(-PWM_MAX, PWM_MAX);
  leftPID.SetSampleTime(DT_MS);
  rightPID.SetSampleTime(DT_MS);

  Serial.println("ENA=21 ENB=19 IN1=32 IN2=33 IN3=25 IN4=26");
  Serial.println("L_enc=14/27  R_enc=18/5");

  connectWiFi();

  /* WebSocket */
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  /* Serve HTML */
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* r) {
    r->send(200, "text/html", INDEX_HTML);
  });

  server.begin();
  Serial.println("Web tuner at http://" + WiFi.localIP().toString());
  Serial.println("Serial plotter output active");
  Serial.println("Send 'help' in serial monitor for commands");
  Serial.println("Send 'tune' to auto-tune PID via serial");

  lastCtrl = millis();

  /* Launch PID on Core 1, keep wifi/async on Core 0 (default for Arduino) */
  xTaskCreatePinnedToCore(pidLoop, "PID", 4096, NULL, 2, NULL, 1);
}

/* ═══════════════════════════════════════════
 *  loop() – runs on Core 0 (Arduino default)
 *  Async server runs in background via AsyncTCP
 *  Just cleanup stale WS connections
 * ═══════════════════════════════════════════ */
void loop() {
  ws.cleanupClients();
  processSerial();
  vTaskDelay(10);
}
