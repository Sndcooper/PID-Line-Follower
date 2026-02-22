#include <Arduino.h>
#include <WiFi.h>

const char* ssid = "Al";
const char* password = "Aluminium";

constexpr int ENA_PIN = 21;
constexpr int ENB_PIN = 19;

constexpr int IN1_PIN = 32;
constexpr int IN2_PIN = 33;
constexpr int IN3_PIN = 25;
constexpr int IN4_PIN = 26;

constexpr int LEFT_C1_PIN = 14;
constexpr int LEFT_C2_PIN = 27;
constexpr int RIGHT_C1_PIN = 18;
constexpr int RIGHT_C2_PIN = 5;

void connectWiFi(uint32_t timeoutMs) {
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  uint32_t start = millis();
  Serial.print("Connecting WiFi");
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < timeoutMs) {
    Serial.print('.');
    delay(300);
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi connected. IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi connect timeout.");
  }
}

void printEncoderState() {
  Serial.print("L(C1,C2)=");
  Serial.print(digitalRead(LEFT_C1_PIN));
  Serial.print(',');
  Serial.print(digitalRead(LEFT_C2_PIN));
  Serial.print("  R(C1,C2)=");
  Serial.print(digitalRead(RIGHT_C1_PIN));
  Serial.print(',');
  Serial.println(digitalRead(RIGHT_C2_PIN));
}

void moveForward() {
  digitalWrite(ENA_PIN, HIGH);
  digitalWrite(ENB_PIN, HIGH);

  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, HIGH);
  digitalWrite(IN3_PIN, HIGH);
  digitalWrite(IN4_PIN, LOW);
}

void stopMotors() {
  digitalWrite(ENA_PIN, LOW);
  digitalWrite(ENB_PIN, LOW);
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, LOW);
  digitalWrite(IN4_PIN, LOW);
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println();
  Serial.println("=== ESP32 WiFi + Motor Forward Test ===");

  pinMode(ENA_PIN, OUTPUT);
  pinMode(ENB_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  pinMode(LEFT_C1_PIN, INPUT_PULLUP);
  pinMode(LEFT_C2_PIN, INPUT_PULLUP);
  pinMode(RIGHT_C1_PIN, INPUT_PULLUP);
  pinMode(RIGHT_C2_PIN, INPUT_PULLUP);

  stopMotors();

  Serial.println("ENA=GPIO21, ENB=GPIO19");
  Serial.println("IN1/IN2/IN3/IN4 = GPIO32/GPIO33/GPIO25/GPIO26");
  Serial.println("Left encoder C1/C2 = GPIO14/GPIO27");
  Serial.println("Right encoder C1/C2 = GPIO13/GPIO4");

  connectWiFi(15000);
  printEncoderState();
}

void loop() {
  Serial.println("Motors FORWARD for 10 seconds");
  moveForward();
  for (int i = 0; i < 10; i++) {
    printEncoderState();
    delay(1000);
  }

  Serial.println("Motors STOP for 2 seconds");
  stopMotors();
  for (int i = 0; i < 2; i++) {
    printEncoderState();
    delay(1000);
  }
}
