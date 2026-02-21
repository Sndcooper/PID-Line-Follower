#include <Arduino.h>
#include <ESP8266WiFi.h>

const char* ssid = "Al";
const char* password = "Aluminium";
#define LED_PIN LED_BUILTIN

unsigned long lastReconnectAttempt = 0;
bool connectedOnce = false;

void blinkStatus(int count, int onMs = 120, int offMs = 120) {
  for (int i = 0; i < count; i++) {
    digitalWrite(LED_PIN, LOW);
    delay(onMs);
    digitalWrite(LED_PIN, HIGH);
    delay(offMs);
  }
}

bool connectWiFi(uint32_t timeoutMs) {
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.disconnect();
  delay(200);
  WiFi.begin(ssid, password);

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < timeoutMs) {
    delay(250);
  }

  return WiFi.status() == WL_CONNECTED;
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("NodeMCU WiFi Diagnostic Booting...");

  bool ok = connectWiFi(15000);
  if (ok) {
    connectedOnce = true;
    Serial.print("Connected. IP: ");
    Serial.println(WiFi.localIP());
    Serial.print("RSSI: ");
    Serial.println(WiFi.RSSI());
    blinkStatus(3, 80, 80);
  } else {
    Serial.println("WiFi connect timeout. Check SSID/password, 2.4GHz, and wiring.");
    blinkStatus(8, 80, 80);
  }
}

void loop() {
  wl_status_t status = WiFi.status();

  if (status == WL_CONNECTED) {
    digitalWrite(LED_PIN, LOW);
    delay(40);
    digitalWrite(LED_PIN, HIGH);
    delay(1960);

    if (!connectedOnce) {
      connectedOnce = true;
      Serial.print("Connected. IP: ");
      Serial.println(WiFi.localIP());
      Serial.print("RSSI: ");
      Serial.println(WiFi.RSSI());
    }
  } else {
    connectedOnce = false;
    blinkStatus(2, 150, 150);

    if (millis() - lastReconnectAttempt > 10000) {
      lastReconnectAttempt = millis();
      Serial.println("Disconnected. Reconnecting...");
      connectWiFi(7000);
    }
  }
}
