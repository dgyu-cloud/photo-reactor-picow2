#include <Arduino.h>
#include <Adafruit_MAX31855.h>
#include <Adafruit_SSD1306.h>
#include <LittleFS.h>
#include <MQTT.h>
#include <WiFi.h>
#include <Wire.h>
#include <pico/mutex.h>
#include "temperature_ui.h"
#include "oxygen_sensor.h"
#include "sht3x_sensor.h"

// Startup defaults and selectable temperature range (degrees C).
constexpr bool DEFAULT_EXPERIMENT_RUNNING = false;
constexpr int DEFAULT_TARGET_C = 15;
constexpr int MIN_TARGET_C = 5;
constexpr int MAX_TARGET_C = 30;
static_assert(MIN_TARGET_C <= DEFAULT_TARGET_C && DEFAULT_TARGET_C <= MAX_TARGET_C,
              "Default target must be within the selectable range");

bool core1_separate_stack = true;

// MAX31855 wiring: DO -> GP16, CS -> GP17, CLK -> GP18
constexpr uint8_t MAX31855_DO_PIN = 16;
constexpr uint8_t MAX31855_CS_PIN = 17;
constexpr uint8_t MAX31855_CLK_PIN = 18;
constexpr uint8_t MOTOR_INA_PIN = 13;
constexpr uint8_t MOTOR_INB_PIN = 14;
constexpr uint8_t MOTOR_PWM_PIN = 15;
constexpr unsigned long SAMPLE_INTERVAL_MS = 50;
// Default Wire on Pico 2: SDA GP4, SCL GP5.
constexpr uint8_t ENCODER_CLK_PIN = 6;
constexpr uint8_t ENCODER_DT_PIN = 7;
constexpr uint8_t ENCODER_SW_PIN = 8;
constexpr int ENCODER_DIRECTION = 1; // Set to -1 if clockwise decreases.
constexpr unsigned long DISPLAY_INTERVAL_MS = 100;
constexpr unsigned long I2C_WRITE_TIMEOUT_MS = 10;
constexpr uint8_t DISPLAY_WIDTH = 128;
constexpr uint8_t DISPLAY_HEIGHT = 64;
constexpr unsigned long BUTTON_DEBOUNCE_MS = 30;

// User settings: temperature in degrees C; PID time units are seconds.
constexpr double PID_KP = 10.0; // Output percent per degree C.
constexpr double PID_KI = 0.3;  // Output percent per (degree C * second).
constexpr double PID_KD = 1;  // Output percent * second per degree C.
constexpr bool COOLING_MODE = true; // true: cooling, false: heating.
static_assert(PID_KP >= 0 && PID_KI >= 0 && PID_KD >= 0,
              "PID gains must be nonnegative");
static_assert(SAMPLE_INTERVAL_MS > 0, "Sample interval must be positive");

Adafruit_MAX31855 thermocouple(MAX31855_CLK_PIN, MAX31855_CS_PIN,
                               MAX31855_DO_PIN);

unsigned long lastSampleMs = 0;
double integralPercent = 0.0;
double previousTemperatureC = 0.0;
bool hasPreviousTemperature = false;
TemperatureUi ui{2 * DEFAULT_TARGET_C, 2 * MIN_TARGET_C, 2 * MAX_TARGET_C};
bool experimentSelected = false;
bool isRunning = DEFAULT_EXPERIMENT_RUNNING;
RotaryDecoder rotary;
volatile int pendingEncoderSteps = 0;
Adafruit_SSD1306 display(DISPLAY_WIDTH, DISPLAY_HEIGHT, &Wire, -1);
uint8_t displayAddress = 0;
OxygenSensor oxygen;
Sht3xSensor airSensor;
double lastPowerPercent = 0.0;
unsigned long lastDisplayMs = 0;
bool buttonRaw = HIGH;
bool buttonStable = HIGH;
unsigned long buttonChangedMs = 0;

namespace {
// Set these to the WPA2 Wi-Fi network that can reach the MQTT broker.
constexpr char STATION_SSID[] = "VORONOI_7F";
constexpr char STATION_PASSWORD[] = "qhfhshdl0!";
constexpr bool MQTT_ENABLED = STATION_SSID[0] && STATION_PASSWORD[0];
const IPAddress MQTT_BROKER(192, 168, 10, 2);
constexpr uint16_t MQTT_PORT = 1883;
constexpr char MQTT_TOPIC_PREFIX[] = "labauto/pp/photoreactor/";
constexpr char REACTOR_MAP_PATH[] = "/reactors.ini";
constexpr size_t MAX_REACTOR_NAME_LENGTH = 32;
constexpr unsigned long MQTT_PUBLISH_INTERVAL_MS = 5000;
constexpr unsigned long MQTT_RETRY_INTERVAL_MS = 10000;
constexpr unsigned long CONTROL_SAMPLE_MAX_AGE_MS = 500;

struct ControlSample {
  unsigned long sampledAt;
  bool isRunning;
  bool experimentSelected;
  bool targetVisible;
  double temperatureC;
  double targetC;
  double displayedTargetC;
  double pwmPercent;
};

// Core 1 publishes control and UI state. Core 0 owns I2C and MQTT.
auto_init_mutex(controlMutex);
ControlSample latestControl{};
bool hasControlSample = false;

bool copyControlSample(ControlSample &sample) {
  if (!mutex_try_enter(&controlMutex, nullptr)) return false;
  sample = latestControl;
  const bool ready = hasControlSample;
  mutex_exit(&controlMutex);
  return ready;
}

bool controlSampleIsFresh(const ControlSample &sample, unsigned long now) {
  return now - sample.sampledAt <= CONTROL_SAMPLE_MAX_AGE_MS;
}

WiFiClient transport;
MQTTClient mqtt(256);
char clientId[24];
char mqttTopic[sizeof(MQTT_TOPIC_PREFIX) + MAX_REACTOR_NAME_LENGTH];
const char *reactorMapStatus = "LittleFS unavailable";
unsigned long lastPublishMs = 0;
unsigned long lastWifiAttemptMs = 0;
unsigned long lastBrokerAttemptMs = 0;
bool wifiConnected = false;

String findReactorName(File &map, const char *chipId) {
  constexpr char nameCharacters[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-";
  map.setTimeout(0);
  while (map.available()) {
    String line = map.readStringUntil('\n');
    if (line.startsWith("\xEF\xBB\xBF")) line.remove(0, 3);
    line.trim();
    if (line.startsWith("#") || line.startsWith(";")) continue;

    const int separator = line.indexOf('=');
    if (separator < 0) continue;
    String entryId = line.substring(0, separator);
    entryId.trim();
    if (!entryId.equalsIgnoreCase(chipId)) continue;

    String name = line.substring(separator + 1);
    name.trim();
    if (name.length() > 0 && name.length() <= MAX_REACTOR_NAME_LENGTH &&
        strspn(name.c_str(), nameCharacters) == name.length()) {
      return name;
    }
  }
  return {};
}

// Resolve the topic once at boot, without formatting or writing flash.
void configureMqttTopic(const char *chipId) {
  String reactorName;
  LittleFS.setConfig(LittleFSConfig(false));
  if (LittleFS.begin()) {
    File map = LittleFS.open(REACTOR_MAP_PATH, "r");
    if (map) {
      reactorName = findReactorName(map, chipId);
      reactorMapStatus = reactorName.length() ? "reactors.ini match" : "no valid Chip ID entry";
    } else {
      reactorMapStatus = "reactors.ini missing";
    }
    map.close();
    LittleFS.end();
  }

  const char *suffix = reactorName.length() ? reactorName.c_str() : chipId;
  snprintf(mqttTopic, sizeof(mqttTopic), "%s%s", MQTT_TOPIC_PREFIX, suffix);
}

void formatSensorValue(char (&value)[16], double reading) {
  if (isfinite(reading)) {
    const int length = snprintf(value, sizeof(value), "%.2f", reading);
    if (length > 0 && static_cast<size_t>(length) < sizeof(value)) return;
  }
  strcpy(value, "null");
}

void publishTelemetry(const ControlSample &sample, unsigned long now) {
  const bool controlFresh = controlSampleIsFresh(sample, now);
  const auto air = airSensor.reading(now);
  char temperature[16];
  char oxygenValue[16];
  char pwm[16];
  char tempAir[16];
  char humidity[16];
  formatSensorValue(temperature, controlFresh ? sample.temperatureC : NAN);
  formatSensorValue(oxygenValue, oxygen.reading(now));
  formatSensorValue(pwm, controlFresh ? sample.pwmPercent : NAN);
  formatSensorValue(tempAir, air.tempAirC);
  formatSensorValue(humidity, air.humidity);

  char payload[192];
  const int length = snprintf(payload, sizeof(payload),
      "{\"is_running\":%s,\"temp_pv\":%s,\"temp_sp\":%.2f,"
      "\"o2_conc\":%s,\"peltier_pwm\":%s,\"humidity\":%s,\"temp_air\":%s}",
      sample.isRunning ? "true" : "false", temperature, sample.targetC,
      oxygenValue, pwm, humidity, tempAir);
  if (length <= 0 || static_cast<size_t>(length) >= sizeof(payload)) {
    if (Serial) Serial.println("[MQTT] Publish failed: JSON formatting error");
    return;
  }

  const bool acknowledged = mqtt.publish(mqttTopic, payload, length, false, 1);
  if (!Serial) return;
  if (acknowledged) {
    Serial.printf("[MQTT] PUBACK %s %s\n", mqttTopic, payload);
  } else {
    Serial.printf("[MQTT] Publish failed on %s (error %d)\n", mqttTopic, mqtt.lastError());
  }
}

// Wi-Fi joins, TCP connections, and QoS 1 acknowledgements wait on core 0.
void pollMqtt() {
  const unsigned long now = millis();
  const bool hadWifi = wifiConnected;
  const bool connectedToWifi = WiFi.connected();
  wifiConnected = connectedToWifi;
  if (!connectedToWifi) {
    if (hadWifi) {
      transport.stop();
      if (Serial) Serial.println("[MQTT] Wi-Fi disconnected");
    }
    if (now - lastWifiAttemptMs >= MQTT_RETRY_INTERVAL_MS) {
      Serial.println("[MQTT] Connecting to Wi-Fi");
      WiFi.begin(STATION_SSID, STATION_PASSWORD);
      lastWifiAttemptMs = millis();
    }
    return;
  }

  if (!hadWifi) {
    lastBrokerAttemptMs = now - MQTT_RETRY_INTERVAL_MS;
    Serial.println("[MQTT] Wi-Fi connected");
  }
  if (!mqtt.connected()) {
    if (now - lastBrokerAttemptMs < MQTT_RETRY_INTERVAL_MS) return;
    const bool connected = mqtt.connect(clientId);
    lastBrokerAttemptMs = millis();
    if (!connected) {
      Serial.printf("[MQTT] Broker connection failed (%d)\n", mqtt.lastError());
      return;
    }
    Serial.println("[MQTT] Broker connected");
  }
  if (!mqtt.loop()) {
    if (Serial) Serial.printf("[MQTT] Connection lost (error %d)\n", mqtt.lastError());
    return;
  }
  if (millis() - lastPublishMs < MQTT_PUBLISH_INTERVAL_MS) return;

  ControlSample sample;
  if (!copyControlSample(sample)) return;

  lastPublishMs = millis();
  publishTelemetry(sample, lastPublishMs);
}
}  // namespace

void encoderChanged() {
  const uint8_t state = (digitalRead(ENCODER_CLK_PIN) << 1) |
                        digitalRead(ENCODER_DT_PIN);
  const int step = rotary.update(state);
  // Bound the interrupt mailbox if the foreground is temporarily busy.
  if (step > 0 && pendingEncoderSteps < 1000) ++pendingEncoderSteps;
  if (step < 0 && pendingEncoderSteps > -1000) --pendingEncoderSteps;
}

void updateControls(unsigned long now) {
  noInterrupts();
  const int steps = pendingEncoderSteps;
  pendingEncoderSteps = 0;
  interrupts();
  if (ui.editing) {
    ui.turn(steps * ENCODER_DIRECTION, now);
  } else if (steps % 2 != 0) {
    experimentSelected = !experimentSelected;
  }

  const bool raw = digitalRead(ENCODER_SW_PIN);
  if (raw != buttonRaw) {
    buttonRaw = raw;
    buttonChangedMs = now;
  }
  if (raw != buttonStable && now - buttonChangedMs >= BUTTON_DEBOUNCE_MS) {
    buttonStable = raw;
    if (buttonStable != LOW) return;
    if (ui.editing) {
      // Discard integral effort accumulated for the old target.
      if (ui.draftHalfC != ui.appliedHalfC) integralPercent = 0.0;
      ui.confirm();
    } else if (experimentSelected) {
      isRunning = !isRunning;
    } else {
      ui.beginEdit(now);
    }
  }
}

void drawWifiIcon(bool connected) {
  constexpr int x = 120;
  constexpr int y = 11;
  display.drawCircleHelper(x, y, 7, 0x03, SSD1306_WHITE);
  display.drawCircleHelper(x, y, 4, 0x03, SSD1306_WHITE);
  display.drawPixel(x, y - 7, SSD1306_WHITE);
  display.drawPixel(x, y - 4, SSD1306_WHITE);
  display.drawPixel(x, y, SSD1306_WHITE);
  if (!connected) display.drawLine(113, 3, 127, 13, SSD1306_WHITE);
}

void drawExperimentSpinner(unsigned long now) {
  constexpr int8_t offsets[][2] = {
      {0, -6}, {4, -4}, {6, 0}, {4, 4}, {0, 6}, {-4, 4}, {-6, 0}, {-4, -4}
  };
  const unsigned int activeDot = now / DISPLAY_INTERVAL_MS % 8;
  for (unsigned int i = 0; i < 8; ++i) {
    const int x = 117 + offsets[i][0];
    const int y = 53 + offsets[i][1];
    if (i == activeDot) display.fillCircle(x, y, 2, SSD1306_WHITE);
    else display.drawPixel(x, y, SSD1306_WHITE);
  }
}

void writeDisplayFrame() {
  // SSD1306 horizontal addressing. Stop sending this frame at the first error.
  constexpr uint8_t addressWindow[] = {
      0x00, SSD1306_PAGEADDR, 0, DISPLAY_HEIGHT / 8 - 1,
      SSD1306_COLUMNADDR, 0, DISPLAY_WIDTH - 1};
  Wire.setClock(400000);
  Wire.beginTransmission(displayAddress);
  Wire.write(addressWindow, sizeof(addressWindow));
  if (Wire.endTransmission() == 0) {
    const uint8_t *page = display.getBuffer();
    for (uint8_t index = 0; index < DISPLAY_HEIGHT / 8; ++index, page += DISPLAY_WIDTH) {
      Wire.beginTransmission(displayAddress);
      Wire.write(uint8_t{0x40});
      Wire.write(page, DISPLAY_WIDTH);
      if (Wire.endTransmission() != 0) break;
    }
  }
  Wire.setClock(100000);
}

void updateDisplay() {
  const unsigned long now = millis();
  if (!displayAddress || now - lastDisplayMs < DISPLAY_INTERVAL_MS) return;
  ControlSample sample;
  if (!copyControlSample(sample)) return;
  const bool controlFresh = controlSampleIsFresh(sample, millis());
  lastDisplayMs = now;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.drawFastVLine(64, 0, 64, SSD1306_WHITE);
  display.drawFastHLine(0, 31, 128, SSD1306_WHITE);
  display.drawRect(sample.experimentSelected ? 64 : 0, 31,
                   sample.experimentSelected ? 64 : 65, 33, SSD1306_WHITE);
  const auto printReading = [](double reading, int16_t x, int16_t y, int decimals) {
    char value[16];
    if (isfinite(reading)) {
      snprintf(value, sizeof(value), "%.*f", decimals, reading);
    } else {
      strcpy(value, "ERROR");
    }
    display.setTextSize(strlen(value) <= 5 ? 2 : 1);
    display.setCursor(x, y);
    display.print(value);
  };
  display.setTextSize(1);
  display.setCursor(3, 3);
  display.print("CURRENT C");
  printReading(controlFresh ? sample.temperatureC : NAN, 3, 13, 1);

  display.setTextSize(1);
  display.setCursor(3, 35);
  display.print("TARGET C");
  if (sample.targetVisible || !controlFresh) {
    printReading(controlFresh ? sample.displayedTargetC : sample.targetC, 3, 45, 1);
  }

  display.setTextSize(1);
  display.setCursor(68, 3);
  display.print("O2 (%)");
  printReading(oxygen.reading(now), 68, 13, 2);
  drawWifiIcon(wifiConnected);

  display.setTextSize(1);
  display.setCursor(68, 35);
  display.print("EXPERIMENT");
  display.setTextSize(1, 2);
  display.setCursor(68, 45);
  display.print(controlFresh ? (sample.isRunning ? "ON EXP" : "OFF EXP") : "ERROR");
  if (controlFresh && sample.isRunning) drawExperimentSpinner(now);
  writeDisplayFrame();
}

void setupDisplay() {
  Wire.begin();
  Wire.setTimeout(I2C_WRITE_TIMEOUT_MS, true);
  // SSD1306 begin() does not test for a connected panel. Probe first.
  for (const uint8_t address : {0x3C, 0x3D}) {
    Wire.beginTransmission(address);
    // Mbed Wire probes an empty write using a read, unsupported by some
    // OLEDs. Send a valid display-off command to check the write ACK instead.
    Wire.write(0x00);
    Wire.write(SSD1306_DISPLAYOFF);
    if (Wire.endTransmission() == 0 &&
        display.begin(SSD1306_SWITCHCAPVCC, address, false, false)) {
      displayAddress = address;
      display.setRotation(0);
      display.setTextWrap(false);
      return;
    }
  }
}

double clampPower(double percent) {
  return constrain(percent, 0.0, 100.0);
}

void setPower(double percent) {
  const int pwmValue = static_cast<int>(clampPower(percent) * 255.0 / 100.0 + 0.5);
  analogWrite(MOTOR_PWM_PIN, pwmValue);
  lastPowerPercent = clampPower(percent);
}

double calculatePid(double temperatureC, double dtSeconds) {
  const double direction = COOLING_MODE ? 1.0 : -1.0;
  const double error = direction * (temperatureC - ui.targetC());
  const double proportional = PID_KP * error;
  // Derivative on measurement avoids a kick when the target changes.
  const double derivative = hasPreviousTemperature
      ? direction * PID_KD * (temperatureC - previousTemperatureC) / dtSeconds
      : 0.0;
  const double integralChange = PID_KI * error * dtSeconds;
  const double candidateIntegral = integralPercent + integralChange;
  const double candidateOutput = proportional + candidateIntegral + derivative;
  // Stop integrating into saturation, but allow the integral to unwind.
  if ((candidateOutput >= 0.0 && candidateOutput <= 100.0) ||
      (candidateOutput > 100.0 && integralChange < 0.0) ||
      (candidateOutput < 0.0 && integralChange > 0.0)) {
    integralPercent = candidateIntegral;
  }
  previousTemperatureC = temperatureC;
  hasPreviousTemperature = true;
  return clampPower(proportional + integralPercent + derivative);
}

void setup() {
  Serial.begin(115200);
  setupDisplay();
  const char *chipId = rp2040.getChipID();
  configureMqttTopic(chipId);
  if (!MQTT_ENABLED) return;

  WiFi.mode(WIFI_STA);
  WiFi.setTimeout(5000);
  mqtt.begin(MQTT_BROKER, MQTT_PORT, transport);
  mqtt.setTimeout(1000);
  snprintf(clientId, sizeof(clientId), "pp-%s", chipId);
  lastPublishMs = millis();
  lastWifiAttemptMs = lastPublishMs - MQTT_RETRY_INTERVAL_MS;
}

void loop() {
  static bool monitorWasOpen = false;
  const bool monitorOpen = static_cast<bool>(Serial);
  if (monitorOpen && !monitorWasOpen) {
    Serial.printf("[MQTT] Chip ID %s, topic %s\n", rp2040.getChipID(), mqttTopic);
    Serial.printf("[MQTT] Topic selection: %s\n", reactorMapStatus);
    if (!MQTT_ENABLED) {
      Serial.println("[MQTT] Configure STATION_SSID and STATION_PASSWORD to enable telemetry");
    }
  }
  monitorWasOpen = monitorOpen;
  oxygen.update(millis());
  if (oxygen.readPending()) {
    // Poll DMA promptly and leave the shared bus free of other transfers.
    delay(1);
    return;
  }
  airSensor.update(millis());
  updateDisplay();
  if (MQTT_ENABLED) pollMqtt();
  delay(20);
}

void setup1() {
  thermocouple.begin();
  // An unplugged data line reads all ones, which the MAX31855 library flags.
  pinMode(MAX31855_DO_PIN, INPUT_PULLUP);

  pinMode(MOTOR_INA_PIN, OUTPUT);
  pinMode(MOTOR_INB_PIN, OUTPUT);
  pinMode(MOTOR_PWM_PIN, OUTPUT);
  digitalWrite(MOTOR_INA_PIN, HIGH);
  digitalWrite(MOTOR_INB_PIN, LOW);

  analogWriteResolution(8);
  setPower(0.0);
  pinMode(ENCODER_CLK_PIN, INPUT_PULLUP);
  pinMode(ENCODER_DT_PIN, INPUT_PULLUP);
  pinMode(ENCODER_SW_PIN, INPUT_PULLUP);
  rotary.previous = (digitalRead(ENCODER_CLK_PIN) << 1) |
                    digitalRead(ENCODER_DT_PIN);
  buttonRaw = buttonStable = digitalRead(ENCODER_SW_PIN);
  attachInterrupt(digitalPinToInterrupt(ENCODER_CLK_PIN), encoderChanged, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_DT_PIN), encoderChanged, CHANGE);
  lastSampleMs = millis();
}

void loop1() {
  const unsigned long now = millis();
  updateControls(now);
  const unsigned long elapsedMs = now - lastSampleMs;
  if (elapsedMs < SAMPLE_INTERVAL_MS) {
    return;
  }
  lastSampleMs = now;

  const double temperatureC = thermocouple.readCelsius();
  if (!isfinite(temperatureC)) {
    setPower(0.0);
    
    integralPercent = 0.0;
    hasPreviousTemperature = false;
  } else {
    setPower(calculatePid(temperatureC, elapsedMs / 1000.0));
  }

  if (mutex_try_enter(&controlMutex, nullptr)) {
    latestControl = {millis(), isRunning, experimentSelected, ui.targetVisible(now),
                     temperatureC, ui.targetC(),
                     ui.editing ? ui.draftHalfC * 0.5 : ui.targetC(), lastPowerPercent};
    hasControlSample = true;
    mutex_exit(&controlMutex);
  }
}
