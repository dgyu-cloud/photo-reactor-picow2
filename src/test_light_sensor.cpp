#include <Arduino.h>
#include <MQTT.h>
#include <WiFi.h>
#include <Wire.h>
#include <cmath>

namespace {
// 사용자 설정: 센서별 전체 채널에 적용할 배율 (암값 보정 없음).
constexpr float SENSOR_1_SCALE = 1.0f;
constexpr float SENSOR_2_SCALE = 1.0f;
constexpr uint8_t SENSOR_1_SDA = 4;
constexpr uint8_t SENSOR_1_SCL = 5;
constexpr uint8_t SENSOR_2_SDA = 40;
constexpr uint8_t SENSOR_2_SCL = 41;
constexpr uint8_t ATIME = 0;
constexpr uint16_t ASTEP = 999;
constexpr uint8_t GAIN_CODE = 0;  // 16x; 0=0.5x, 1=1x, ... 10=512x.
constexpr unsigned long SAMPLE_INTERVAL_MS = 5000;
constexpr char WIFI_SSID[] = "VORONOI_7F";
constexpr char WIFI_PASSWORD[] = "qhfhshdl0!";
const IPAddress MQTT_BROKER(192, 168, 10, 2);
constexpr uint16_t MQTT_PORT = 1883;
constexpr char TOPIC_PREFIX[] = "labauto/pp/photoreactor/sensor-test-";

constexpr uint8_t SENSOR_ADDRESS = 0x39;
constexpr unsigned long READ_TIMEOUT_MS = 1000;
constexpr uint8_t SMUX_LOW[20] = {
    0x30, 0x01, 0x00, 0x00, 0x00, 0x42, 0x00, 0x00, 0x50, 0x00,
    0x00, 0x00, 0x20, 0x04, 0x00, 0x30, 0x01, 0x50, 0x00, 0x06};
constexpr uint8_t SMUX_HIGH[20] = {
    0x00, 0x00, 0x00, 0x40, 0x02, 0x00, 0x10, 0x03, 0x50, 0x10,
    0x03, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0x50, 0x00, 0x06};
constexpr size_t F2_CHANNEL_INDEX = 1;
static_assert(GAIN_CODE <= 10, "Invalid AS7341 gain");
static_assert(ATIME < 255 && ASTEP < 65535, "Invalid integration settings");

TwoWire secondWire(1);
WiFiClient transport;
MQTTClient mqtt(1024);
char clientId[32];
char mqttTopic[96];

struct Sensor {
  TwoWire *bus;
  float scale;
  bool busReady = false;
  uint16_t raw[10] = {};
  bool saturated = false;
};
Sensor sensors[2] = {{&Wire, SENSOR_1_SCALE}, {&secondWire, SENSOR_2_SCALE}};

bool writeRegister(Sensor &sensor, uint8_t reg, uint8_t value) {
  sensor.bus->beginTransmission(SENSOR_ADDRESS);
  sensor.bus->write(reg);
  sensor.bus->write(value);
  return sensor.bus->endTransmission() == 0;
}

bool readRegisters(Sensor &sensor, uint8_t reg, uint8_t *data, size_t count) {
  sensor.bus->beginTransmission(SENSOR_ADDRESS);
  sensor.bus->write(reg);
  if (sensor.bus->endTransmission(false) != 0) return false;
  if (sensor.bus->requestFrom(SENSOR_ADDRESS, count) != count) return false;
  for (size_t i = 0; i < count; ++i) data[i] = sensor.bus->read();
  return true;
}

bool waitRegister(Sensor &sensor, uint8_t reg, uint8_t mask, bool set) {
  const unsigned long start = millis();
  do {
    uint8_t value;
    if (!readRegisters(sensor, reg, &value, 1)) return false;
    if (((value & mask) != 0) == set) return true;
    if (mqtt.connected()) mqtt.loop();
    delay(2);
  } while (millis() - start < READ_TIMEOUT_MS);
  return false;
}

bool initializeSensor(Sensor &sensor) {
  if (!sensor.busReady || !std::isfinite(sensor.scale) || sensor.scale <= 0) return false;
  // Select register bank 0 without changing the other CFG0 bits.
  uint8_t config;
  if (!readRegisters(sensor, 0xA9, &config, 1) ||
      !writeRegister(sensor, 0xA9, config & ~0x10)) return false;
  uint8_t id;
  if (!readRegisters(sensor, 0x92, &id, 1) || (id & 0xFC) != 0x24) return false;
  if (!writeRegister(sensor, 0x80, 0x01)) return false;  // PON; spectral disabled.
  delay(3);
  return writeRegister(sensor, 0x81, ATIME) &&
         writeRegister(sensor, 0xCA, ASTEP & 0xFF) &&
         writeRegister(sensor, 0xCB, ASTEP >> 8) &&
         writeRegister(sensor, 0xAA, GAIN_CODE);
}

bool readGroup(Sensor &sensor, const uint8_t *routing, uint16_t *channels) {
  if (!writeRegister(sensor, 0x80, 0x01) ||
      !writeRegister(sensor, 0xAF, 0x10)) return false;  // SMUX write command.
  sensor.bus->beginTransmission(SENSOR_ADDRESS);
  sensor.bus->write(0x00);
  sensor.bus->write(routing, 20);
  if (sensor.bus->endTransmission() != 0) return false;
  if (!writeRegister(sensor, 0x80, 0x11) ||
      !waitRegister(sensor, 0x80, 0x10, false)) return false;
  if (!writeRegister(sensor, 0x80, 0x03) ||
      !waitRegister(sensor, 0xA3, 0x40, true)) return false;  // AVALID.
  uint8_t status;
  uint8_t bytes[12];
  if (!readRegisters(sensor, 0xA3, &status, 1) ||
      !readRegisters(sensor, 0x95, bytes, sizeof(bytes))) return false;
  sensor.saturated |= (status & 0x80) != 0;
  const uint32_t cycles = (static_cast<uint32_t>(ATIME) + 1) * (ASTEP + 1UL);
  const uint32_t limit = cycles < 65535UL ? cycles : 65535UL;
  for (size_t i = 0; i < 6; ++i) {
    channels[i] = bytes[2 * i] | (static_cast<uint16_t>(bytes[2 * i + 1]) << 8);
    sensor.saturated |= channels[i] >= limit;
  }
  return writeRegister(sensor, 0x80, 0x01);
}

bool measure(Sensor &sensor) {
  sensor.saturated = false;
  uint16_t low[6], high[6];
  const bool ok = initializeSensor(sensor) && readGroup(sensor, SMUX_LOW, low) &&
                  readGroup(sensor, SMUX_HIGH, high);
  if (!ok) {
    if (sensor.busReady) writeRegister(sensor, 0x80, 0x01);
    return false;
  }
  for (size_t i = 0; i < 4; ++i) {
    sensor.raw[i] = low[i];
    sensor.raw[i + 4] = high[i];
  }
  // Clear/NIR from the second exposure (F5-F8); groups are sequential.
  sensor.raw[8] = high[4];
  sensor.raw[9] = high[5];
  return true;
}

String correctedF2Json(const Sensor &sensor, bool ok) {
  if (!ok || sensor.saturated) return "null";
  const float value = sensor.raw[F2_CHANNEL_INDEX] * sensor.scale;
  return std::isfinite(value) ? String(value, 2) : String("null");
}

void measureAndPublish() {
  const bool firstOk = measure(sensors[0]);
  const bool secondOk = measure(sensors[1]);
  Serial.printf("[AS7341] sensor1=%s sensor2=%s\n", firstOk ? "OK" : "FAIL",
                secondOk ? "OK" : "FAIL");
  // The backend uses these field names for both corrected F2 readings.
  const String payload = String("{\"is_running\":false,\"temp_pv\":") + correctedF2Json(sensors[0], firstOk) +
      ",\"temp_sp\":" + correctedF2Json(sensors[1], secondOk) + "}";
  Serial.println(payload);
  if (!WiFi.isConnected()) {
    Serial.println("[MQTT] Wi-Fi disconnected; skip publish");
    return;
  }
  if (!mqtt.connected() && !mqtt.connect(clientId)) {
    Serial.printf("[MQTT] Connect failed: %d\n", mqtt.lastError());
    return;
  }
  if (mqtt.publish(mqttTopic, payload, false, 1)) Serial.println("[MQTT] PUBACK");
  else Serial.printf("[MQTT] Publish failed: %d\n", mqtt.lastError());
}
}  // namespace

void setup() {
  // Keep Rev.M LED and Peltier outputs disabled during this sensor test.
  digitalWrite(2, LOW);
  pinMode(2, OUTPUT);
  digitalWrite(13, HIGH);
  pinMode(13, OUTPUT);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  sensors[0].busReady = Wire.begin(SENSOR_1_SDA, SENSOR_1_SCL, 100000);
  sensors[1].busReady = secondWire.begin(SENSOR_2_SDA, SENSOR_2_SCL, 100000);
  Wire.setTimeOut(25);
  secondWire.setTimeOut(25);
  const auto chipId = static_cast<unsigned long long>(ESP.getEfuseMac() & 0xffffffffffffULL);
  snprintf(clientId, sizeof(clientId), "sensor-test-%012llX", chipId);
  snprintf(mqttTopic, sizeof(mqttTopic), "%s%012llX", TOPIC_PREFIX, chipId);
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
  if (!WiFi.isConnected() && now - lastWifiRetry >= 10000) {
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
