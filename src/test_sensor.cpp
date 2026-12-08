#include <Arduino.h>
#include <DHT.h>
#include <MQTT.h>
#include <WiFi.h>
#include <Wire.h>
#include <atomic>
#include <cmath>
#include <driver/gpio.h>
#include <esp_wifi.h>

namespace {
constexpr uint8_t SDA_PIN = 4;
constexpr uint8_t SCL_PIN = 5;
// Separate I2C controller for the SEN0322; leave the SHT3x bus unchanged.
constexpr uint8_t O2_SDA_PIN = 40;
constexpr uint8_t O2_SCL_PIN = 41;
constexpr uint8_t O2_ADDRESSES[] = {0x73, 0x72, 0x71, 0x70};
constexpr uint8_t DHT22_PIN = 21;
constexpr uint8_t SHT3X_ADDRESSES[] = {0x44, 0x45};
constexpr uint8_t PELTIER_ENABLE_PIN = 2;
constexpr uint8_t LED_OUTPUT_ENABLE_PIN = 13;
constexpr unsigned long SAMPLE_INTERVAL_MS = 5000;
constexpr unsigned long DHT22_STARTUP_MS = 2000;
constexpr unsigned long WIFI_RETRY_INTERVAL_MS = 10000;
constexpr char WIFI_SSID[] = "VORONOI_7F";
constexpr char WIFI_PASSWORD[] = "qhfhshdl0!";
const IPAddress MQTT_BROKER(192, 168, 10, 2);
constexpr uint16_t MQTT_PORT = 1883;
constexpr char TOPIC_PREFIX[] = "labauto/pp/photoreactor/sensor-test-";

WiFiClient transport;
MQTTClient mqtt(256);
TwoWire oxygenWire(1);
DHT dht(DHT22_PIN, DHT22);
char mqttClientId[sizeof("sensor-test-") + 12];
char mqttTopic[sizeof(TOPIC_PREFIX) + 12];
bool i2cReady = false;
bool oxygenI2cReady = false;
uint8_t oxygenAddress = 0;
uint8_t sht3xAddress = 0;
std::atomic<uint8_t> wifiDisconnectReason{0};

constexpr uint8_t sht3xCrc(uint8_t high, uint8_t low) {
  uint8_t crc = 0xff;
  const uint8_t word[] = {high, low};
  for (uint8_t byte : word) {
    crc ^= byte;
    for (int bit = 0; bit < 8; ++bit) {
      crc = static_cast<uint8_t>((crc << 1) ^ ((crc & 0x80) ? 0x31 : 0));
    }
  }
  return crc;
}

static_assert(sht3xCrc(0xbe, 0xef) == 0x92, "SHT3x datasheet CRC example");

uint8_t findSensorAddress() {
  for (uint8_t address : SHT3X_ADDRESSES) {
    Wire.beginTransmission(address);
    const uint8_t result = Wire.endTransmission();
    Serial.printf("[I2C] Probe 0x%02X result=%u\n", address, result);
    if (result == 0) return address;
  }
  Serial.printf("[I2C] Idle SDA=%d SCL=%d\n", gpio_get_level(static_cast<gpio_num_t>(SDA_PIN)),
                gpio_get_level(static_cast<gpio_num_t>(SCL_PIN)));
  return 0;
}

const char *measure(double &temperature, double &humidity) {
  if (!i2cReady) return "I2C initialization failed";
  if (sht3xAddress == 0) sht3xAddress = findSensorAddress();
  if (sht3xAddress == 0) return "No response at 0x44 or 0x45";

  // High-repeatability single shot with clock stretching disabled.
  Wire.beginTransmission(sht3xAddress);
  Wire.write(0x24);
  Wire.write(0x00);
  const uint8_t result = Wire.endTransmission();
  if (result != 0) {
    Serial.printf("[I2C] Write 0x%02X result=%u\n", sht3xAddress, result);
    sht3xAddress = 0;
    return "I2C measurement command failed";
  }
  delay(16);

  uint8_t data[6];
  if (Wire.requestFrom(sht3xAddress, sizeof(data)) != sizeof(data)) {
    sht3xAddress = 0;
    return "Incomplete I2C reply";
  }
  for (auto &byte : data) byte = static_cast<uint8_t>(Wire.read());
  if (sht3xCrc(data[0], data[1]) != data[2] || sht3xCrc(data[3], data[4]) != data[5]) {
    return "Sensor CRC mismatch";
  }

  const uint16_t rawTemperature = (static_cast<uint16_t>(data[0]) << 8) | data[1];
  const uint16_t rawHumidity = (static_cast<uint16_t>(data[3]) << 8) | data[4];
  temperature = -45.0 + 175.0 * rawTemperature / 65535.0;
  humidity = 100.0 * rawHumidity / 65535.0;
  return nullptr;
}

const char *measureOxygen(double &percent) {
  if (!oxygenI2cReady) return "I2C initialization failed";
  if (oxygenAddress == 0) {
    for (uint8_t address : O2_ADDRESSES) {
      oxygenWire.beginTransmission(address);
      const uint8_t result = oxygenWire.endTransmission();
      Serial.printf("[O2 I2C] Probe 0x%02X result=%u\n", address, result);
      if (result == 0) {
        oxygenAddress = address;
        break;
      }
    }
  }
  if (oxygenAddress == 0) return "No response at 0x70 through 0x73";

  // SEN0322 stored calibration key, followed by one oxygen measurement.
  // Register timing/decoding follows DFRobot_OxygenSensor; no calibration writes.
  auto readRegister = [](uint8_t reg, unsigned long waitMs, uint8_t *bytes, size_t count) {
    oxygenWire.beginTransmission(oxygenAddress);
    oxygenWire.write(reg);
    if (oxygenWire.endTransmission() != 0) return false;
    delay(waitMs);
    if (oxygenWire.requestFrom(oxygenAddress, count) != count) return false;
    for (size_t i = 0; i < count; ++i) bytes[i] = static_cast<uint8_t>(oxygenWire.read());
    return true;
  };

  uint8_t key[2];
  uint8_t data[3];
  if (!readRegister(0x0A, 50, key, sizeof(key)) ||
      !readRegister(0x03, 100, data, sizeof(data))) {
    oxygenAddress = 0;
    return "I2C register read failed";
  }
  const uint16_t rawKey = key[0] | (static_cast<uint16_t>(key[1]) << 8);
  const double coefficient = rawKey ? rawKey / 1000.0 : 20.9 / 120.0;
  const double value = coefficient * (data[0] + data[1] / 10.0 + data[2] / 100.0);
  if (!std::isfinite(value) || value < 0.0 || value > 25.0) return "Out of range";
  percent = value;
  return nullptr;
}

void measureAndPublish() {
  double temperature = 0.0;
  double humidity = 0.0;
  double oxygenPercent = 0.0;
  char oxygenValue[16] = "null";
  if (const char *error = measureOxygen(oxygenPercent)) {
    Serial.printf("[O2] %s\n", error);
  } else {
    snprintf(oxygenValue, sizeof(oxygenValue), "%.2f", oxygenPercent);
  }
  const float dhtHumidity = dht.readHumidity();
  char ductPwmValue[16] = "null";
  if (std::isfinite(dhtHumidity)) {
    snprintf(ductPwmValue, sizeof(ductPwmValue), "%.1f", dhtHumidity);
  } else {
    Serial.println("[DHT22] Humidity read failed");
  }

  char payload[160];
  if (const char *error = measure(temperature, humidity)) {
    Serial.printf("[SHT3X] %s\n", error);
    snprintf(payload, sizeof(payload),
             "{\"is_running\":false,\"temp_air\":null,\"humidity\":null,\"duct_pwm\":%s,\"o2_conc\":%s}",
             ductPwmValue, oxygenValue);
  } else {
    snprintf(payload, sizeof(payload),
             "{\"is_running\":false,\"temp_air\":%.2f,\"humidity\":%.2f,\"duct_pwm\":%s,\"o2_conc\":%s}",
             temperature, humidity, ductPwmValue, oxygenValue);
  }

  Serial.printf("[MQTT] Attempt %s %s\n", mqttTopic, payload);
  if (!WiFi.isConnected()) {
    const uint8_t reason = wifiDisconnectReason.load(std::memory_order_relaxed);
    if (reason != 0) {
      Serial.printf("[MQTT] Skip publish: Wi-Fi disconnected, reason=%u (%s)\n", reason,
                    WiFi.STA.disconnectReasonName(static_cast<wifi_err_reason_t>(reason)));
    } else {
      Serial.println("[MQTT] Skip publish: waiting for Wi-Fi");
    }
  } else if (!mqtt.connected() && !mqtt.connect(mqttClientId)) {
    Serial.printf("[MQTT] Broker connection failed (error %d)\n", mqtt.lastError());
  } else if (!mqtt.publish(mqttTopic, payload, false, 1)) {
    Serial.printf("[MQTT] Publish failed (error %d)\n", mqtt.lastError());
  } else {
    Serial.println("[MQTT] PUBACK");
  }
}

void retryWifiAfterStaLeaving(unsigned long now) {
  static bool waitingToRetry = false;
  static unsigned long lastRetryMs = 0;
  if (WiFi.isConnected() || wifiDisconnectReason.load(std::memory_order_relaxed) != WIFI_REASON_STA_LEAVING) {
    waitingToRetry = false;
    return;
  }
  if (!waitingToRetry) {
    waitingToRetry = true;
    lastRetryMs = now;
  }
  if (now - lastRetryMs < WIFI_RETRY_INTERVAL_MS) return;

  lastRetryMs = now;
  const esp_err_t result = esp_wifi_connect();
  Serial.printf("[Wi-Fi] Retry after STA_LEAVING: %s\n", esp_err_to_name(result));
}
}  // namespace

void setup() {
  // Keep the Rev.M outputs disabled while this firmware owns the board.
  pinMode(PELTIER_ENABLE_PIN, OUTPUT);
  digitalWrite(PELTIER_ENABLE_PIN, LOW);
  pinMode(LED_OUTPUT_ENABLE_PIN, OUTPUT);
  digitalWrite(LED_OUTPUT_ENABLE_PIN, HIGH);

  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  dht.begin();
  i2cReady = Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(25);
  oxygenI2cReady = oxygenWire.begin(O2_SDA_PIN, O2_SCL_PIN, 100000);
  oxygenWire.setTimeOut(25);
  Serial.printf("[O2 I2C] SDA=%u SCL=%u ready=%s\n", O2_SDA_PIN, O2_SCL_PIN,
                oxygenI2cReady ? "yes" : "no");

  const auto chipId = static_cast<unsigned long long>(ESP.getEfuseMac() & 0xffffffffffffULL);
  snprintf(mqttClientId, sizeof(mqttClientId), "sensor-test-%012llX", chipId);
  snprintf(mqttTopic, sizeof(mqttTopic), "%s%012llX", TOPIC_PREFIX, chipId);
  transport.setConnectionTimeout(1500);
  mqtt.begin(MQTT_BROKER, MQTT_PORT, transport);
  mqtt.setTimeout(1500);
  WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t info) {
    wifiDisconnectReason.store(info.wifi_sta_disconnected.reason, std::memory_order_relaxed);
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.onEvent([](arduino_event_id_t) {
    wifiDisconnectReason.store(0, std::memory_order_relaxed);
  }, ARDUINO_EVENT_WIFI_STA_GOT_IP);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void loop() {
  static unsigned long lastSampleMs = millis() - (SAMPLE_INTERVAL_MS - DHT22_STARTUP_MS);
  const unsigned long now = millis();
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;
    measureAndPublish();
  }
  retryWifiAfterStaLeaving(now);
  if (mqtt.connected()) mqtt.loop();
  delay(10);
}
