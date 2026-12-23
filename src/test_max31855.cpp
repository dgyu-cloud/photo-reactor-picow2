#include <Arduino.h>
#include <MQTT.h>
#include <WiFi.h>
#include "board_rev_m.h"

namespace {
// Both MAX31855s share SCK and SO. Each has an independent CS.
constexpr uint8_t TC_CLK = RevM::MAX31855_CLK;
constexpr uint8_t TC_DO = RevM::MAX31855_DO;
constexpr uint8_t TC1_CS = RevM::MAX31855_CS;
constexpr uint8_t TC2_CS = 40;  // Former light-sensor I2C pin; test firmware only.
constexpr unsigned long SAMPLE_INTERVAL_MS = 5000;
constexpr unsigned long WIFI_RETRY_INTERVAL_MS = 10000;
constexpr char WIFI_SSID[] = "VORONOI10F";
constexpr char WIFI_PASSWORD[] = "qhfhshdl0!";
// constexpr char WIFI_SSID[] = "VORONOI_7F";
// constexpr char WIFI_PASSWORD[] = "qhfhshdl0!";
const IPAddress MQTT_BROKER(192, 168, 50, 2);
constexpr uint16_t MQTT_PORT = 1883;
constexpr char TOPIC_PREFIX[] = "labauto/pp/photoreactor/sensor-test-";

constexpr unsigned int SPI_HALF_PERIOD_US = 10;  // ~50 kHz max
WiFiClient transport;
MQTTClient mqtt(256);
char clientId[32];
char mqttTopic[96];

// MAX31855: clock idle low; read MSB first on rising SCK edges.
// Use one physical 32-bit frame for TC, CJ and fault decoding.
struct Frame {
  uint32_t raw;
  int idleBefore;
  int idleAfter;
};

Frame readFrame(uint8_t cs) {
  digitalWrite(TC1_CS, HIGH);
  digitalWrite(TC2_CS, HIGH);
  digitalWrite(TC_CLK, LOW);
  delayMicroseconds(SPI_HALF_PERIOD_US);
  Frame frame{0, digitalRead(TC_DO), 0};
  digitalWrite(cs, LOW);
  delayMicroseconds(SPI_HALF_PERIOD_US);
  for (int bit = 0; bit < 32; ++bit) {
    digitalWrite(TC_CLK, HIGH);
    delayMicroseconds(SPI_HALF_PERIOD_US);
    frame.raw = (frame.raw << 1) | (digitalRead(TC_DO) == HIGH ? 1u : 0u);
    digitalWrite(TC_CLK, LOW);
    delayMicroseconds(SPI_HALF_PERIOD_US);
  }
  digitalWrite(cs, HIGH);
  delayMicroseconds(SPI_HALF_PERIOD_US);
  frame.idleAfter = digitalRead(TC_DO);
  return frame;
}

int32_t signExtend(uint32_t bits, unsigned int width) {
  const uint32_t sign = 1u << (width - 1);
  return (bits & sign) ? static_cast<int32_t>(bits) - static_cast<int32_t>(1u << width)
                       : static_cast<int32_t>(bits);
}

const char *frameStatus(uint32_t raw) {
  if (raw == 0) return "ALL_ZERO";  // suspicious in room-temperature diagnostic
  if (raw == 0xFFFFFFFFu) return "ALL_ONE";
  if (raw & 0x00020008u) return "RESERVED_BIT";
  const bool faultFlag = (raw & 0x10000u) != 0;
  const uint32_t fault = raw & 7u;
  if (faultFlag != (fault != 0)) return "FAULT_MISMATCH";
  if (fault) return "TC_FAULT";
  return "OK";
}

void readTemperature(uint8_t cs, unsigned int channel, char *value, size_t size) {
  const Frame frame = readFrame(cs);
  const uint32_t raw = frame.raw;
  const double tc = signExtend((raw >> 18) & 0x3FFFu, 14) * 0.25;
  const double cj = signExtend((raw >> 4) & 0xFFFu, 12) * 0.0625;
  const char *status = frameStatus(raw);
  const bool valid = status[0] == 'O' && status[1] == 'K';
  if (valid) snprintf(value, size, "%.2f", tc);
  else snprintf(value, size, "null");

  Serial.printf("[MAX31855 #%u] RAW=0x%08lX TC=%.2f C CJ=%.4f C "
                "FAULT=%u (OC=%u SCG=%u SCV=%u) IDLE_DO=%d/%d STATUS=%s\n",
                channel, static_cast<unsigned long>(raw), tc, cj,
                static_cast<unsigned>((raw >> 16) & 1u),
                static_cast<unsigned>(raw & 1u),
                static_cast<unsigned>((raw >> 1) & 1u),
                static_cast<unsigned>((raw >> 2) & 1u),
                frame.idleBefore, frame.idleAfter, status);
}

void measureAndPublish() {
  char temp1[16], temp2[16], payload[128];
  readTemperature(TC1_CS, 1, temp1, sizeof(temp1));
  readTemperature(TC2_CS, 2, temp2, sizeof(temp2));

  // Preserve the existing server schema. temp_sp is TC #2 measured
  // temperature in this test, NOT a temperature setpoint.
  const int n = snprintf(payload, sizeof(payload),
      "{\"is_running\":false,\"test\":{\"temp1\":%s,\"temp2\":%s}}", temp1, temp2, temp1, temp2);
  if (n < 0 || static_cast<size_t>(n) >= sizeof(payload)) {
    Serial.println("[MQTT] JSON formatting failed");
    return;
  }
  Serial.printf("[MQTT] %s %s\n", mqttTopic, payload);

  if (!WiFi.isConnected()) {
    Serial.println("[MQTT] Wi-Fi disconnected; skip publish");
    return;
  }
  if (!mqtt.connected() && !mqtt.connect(clientId)) {
    Serial.printf("[MQTT] Connect failed: %d\n", mqtt.lastError());
    return;
  }
  if (mqtt.publish(mqttTopic, payload, false, 1)) {
    Serial.println("[MQTT] PUBACK");
  } else {
    Serial.printf("[MQTT] Publish failed: %d\n", mqtt.lastError());
  }
}
}  // namespace

void setup() {
  // Test-only firmware: keep heating/cooling and illumination disabled.
  digitalWrite(RevM::PELTIER_EN, LOW);
  pinMode(RevM::PELTIER_EN, OUTPUT);
  digitalWrite(RevM::PELTIER_RPWM, LOW);
  pinMode(RevM::PELTIER_RPWM, OUTPUT);
  digitalWrite(RevM::PCA9685_OE, HIGH);
  pinMode(RevM::PCA9685_OE, OUTPUT);

  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);

  // Deselect both devices before initializing the shared SPI bus.
  digitalWrite(TC1_CS, HIGH);
  pinMode(TC1_CS, OUTPUT);
  digitalWrite(TC2_CS, HIGH);
  pinMode(TC2_CS, OUTPUT);
  digitalWrite(TC_CLK, LOW);
  pinMode(TC_CLK, OUTPUT);
  pinMode(TC_DO, INPUT_PULLUP);
  delay(250);  // Allow the first MAX31855 conversion to finish.
  Serial.println("[MAX31855] Diagnostic: GPIO SPI ~50 kHz, 32-bit raw + CJ + fault");

  const auto chipId = static_cast<unsigned long long>(ESP.getEfuseMac() & 0xffffffffffffULL);
  snprintf(clientId, sizeof(clientId), "sensor-test-%012llX", chipId);
  snprintf(mqttTopic, sizeof(mqttTopic), "%s%012llX", TOPIC_PREFIX, chipId);
  Serial.printf("[MQTT] Topic: %s\n", mqttTopic);
  transport.setConnectionTimeout(1500);
  mqtt.begin(MQTT_BROKER, MQTT_PORT, transport);
  mqtt.setTimeout(1500);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void loop() {
  static unsigned long lastSample = millis() - SAMPLE_INTERVAL_MS;
  static unsigned long lastWifiRetry = millis();
  const unsigned long now = millis();
  if (!WiFi.isConnected() && now - lastWifiRetry >= WIFI_RETRY_INTERVAL_MS) {
    lastWifiRetry = now;
    WiFi.reconnect();
  }
  if (mqtt.connected()) mqtt.loop();
  if (now - lastSample >= SAMPLE_INTERVAL_MS) {
    lastSample = now;
    measureAndPublish();
  }
  delay(10);
}
