#include <Arduino.h>
#include <Adafruit_MAX31855.h>
#include <LittleFS.h>
#include <MQTT.h>
#include <WiFi.h>
#include <Wire.h>
#include <atomic>
#include <esp_system.h>
#include "board_rev_m.h"
#include "led_pwm.h"
#include "rev_m_display.h"
#include <Fonts/TomThumb.h>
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

constexpr unsigned long SAMPLE_INTERVAL_MS = 50;
constexpr unsigned long DISPLAY_INTERVAL_MS = 100;
constexpr int ENCODER_DIRECTION = 1; // Set to -1 if clockwise decreases.
constexpr unsigned long DISPLAY_INTERVAL_MS = 100;
constexpr unsigned long I2C_TIMEOUT_MS = 10;
constexpr uint8_t DISPLAY_WIDTH = 128;
constexpr uint8_t DISPLAY_HEIGHT = 64;
constexpr unsigned long BUTTON_DEBOUNCE_MS = 30;
// Startup PWM settings, in percent (0–100).
constexpr int DEFAULT_LED_PWM_PERCENT = 100;
constexpr int DEFAULT_DUCT_FAN_PWM_PERCENT = 50;
static_assert(DEFAULT_LED_PWM_PERCENT >= 0 && DEFAULT_LED_PWM_PERCENT <= 100);
static_assert(DEFAULT_DUCT_FAN_PWM_PERCENT >= 0 && DEFAULT_DUCT_FAN_PWM_PERCENT <= 100);
constexpr uint32_t DUCT_PWM_HZ = 25000;
constexpr unsigned long DUCT_FAN_RPM_INTERVAL_MS = 1000;
constexpr uint32_t DUCT_FAN_TACH_PULSES_PER_REV = 2;
constexpr uint32_t DUCT_FAN_LED_CUTOFF_RPM = 500;
constexpr uint32_t DUCT_FAN_LED_RESTART_RPM = 600;

enum class MenuItem : uint8_t { Target, Experiment, DuctPwm, LedPwm, Count };

// User settings: temperature in degrees C; PID time units are seconds.
constexpr double PID_KP = 10.0; // Output percent per degree C.
constexpr double PID_KI = 0.3;  // Output percent per (degree C * second).
constexpr double PID_KD = 1;  // Output percent * second per degree C.
constexpr bool COOLING_MODE = true; // true: cooling, false: heating.
static_assert(PID_KP >= 0 && PID_KI >= 0 && PID_KD >= 0,
              "PID gains must be nonnegative");
static_assert(SAMPLE_INTERVAL_MS > 0, "Sample interval must be positive");

Adafruit_MAX31855 thermocouple(RevM::MAX31855_CLK, RevM::MAX31855_CS,
                               RevM::MAX31855_DO);

unsigned long lastSampleMs = 0;
double integralPercent = 0.0;
double previousTemperatureC = 0.0;
bool hasPreviousTemperature = false;
EditableSetting target{2 * DEFAULT_TARGET_C, 2 * MIN_TARGET_C, 2 * MAX_TARGET_C};
EditableSetting ledPwm{DEFAULT_LED_PWM_PERCENT, 0, 100};
EditableSetting ductPwm{DEFAULT_DUCT_FAN_PWM_PERCENT, 0, 100};
MenuItem selection = MenuItem::Target;
bool isRunning = DEFAULT_EXPERIMENT_RUNNING;
RotaryDecoder rotary;
int pendingEncoderSteps = 0;
portMUX_TYPE encoderMutex = portMUX_INITIALIZER_UNLOCKED;
OxygenSensor oxygen;
Sht3xSensor airSensor;
LedPwm leds;
bool i2cReady = false;
bool peltierReady = false;
bool ductReady = false;
int appliedDuctPercent = -1;
bool controlReady = false;
double lastPowerPercent = 0.0;
bool buttonRaw = HIGH;
bool buttonStable = HIGH;
unsigned long buttonChangedMs = 0;

namespace {
// Set these to the WPA2 Wi-Fi network that can reach the MQTT broker.
constexpr char STATION_SSID[] = "VORONOI_7F";
constexpr char STATION_PASSWORD[] = "qhfhshdl0!";
// constexpr char STATION_SSID[] = "VORONOI10F";
// constexpr char STATION_PASSWORD[] = "qhfhshdl0!";
constexpr bool MQTT_ENABLED = STATION_SSID[0] && STATION_PASSWORD[0];
const IPAddress MQTT_BROKER(192, 168, 10, 2);
constexpr uint16_t MQTT_PORT = 1883;
constexpr char MQTT_TOPIC_PREFIX[] = "labauto/pp/photoreactor/";
constexpr char REACTOR_MAP_PATH[] = "/reactors.ini";
constexpr size_t MAX_REACTOR_NAME_LENGTH = 32;
constexpr size_t TELEMETRY_PAYLOAD_SIZE = 224;
constexpr unsigned long MQTT_PUBLISH_INTERVAL_MS = 5000;
constexpr unsigned long SERIAL_TELEMETRY_INTERVAL_MS = 5000;
constexpr unsigned long MQTT_RETRY_INTERVAL_MS = 10000;
constexpr unsigned long WIFI_RETRY_INTERVAL_MS = 20000;
constexpr unsigned long CONTROL_SAMPLE_MAX_AGE_MS = 500;
constexpr unsigned long SENSOR_SAMPLE_MAX_AGE_MS = 2500;
constexpr BaseType_t NETWORK_CORE = 0;
static_assert(ARDUINO_EVENT_RUNNING_CORE == NETWORK_CORE,
              "Arduino network events must run on the network core");
static_assert(ARDUINO_RUNNING_CORE == 1, "Local hardware must run on core 1");

struct ControlSample {
  unsigned long sampledAt;
  bool isRunning;
  MenuItem selection;
  bool editing;
  bool valueVisible;
  double temperatureC;
  double targetC;
  double displayedTargetC;
  double pwmPercent;
  uint8_t ledPercent;
  uint8_t ductPercent;
  uint8_t displayedLedPercent;
  uint8_t displayedDuctPercent;
};

// The control task publishes a snapshot for the display and MQTT tasks.
portMUX_TYPE controlMutex = portMUX_INITIALIZER_UNLOCKED;
ControlSample latestControl{};
bool hasControlSample = false;

bool copyControlSample(ControlSample &sample) {
  portENTER_CRITICAL(&controlMutex);
  sample = latestControl;
  const bool ready = hasControlSample;
  portEXIT_CRITICAL(&controlMutex);
  return ready;
}

bool controlSampleIsFresh(const ControlSample &sample, unsigned long now) {
  return now - sample.sampledAt <= CONTROL_SAMPLE_MAX_AGE_MS;
}

portMUX_TYPE ductFanTachMutex = portMUX_INITIALIZER_UNLOCKED;
uint32_t ductFanTachPulses = 0;
unsigned long ductFanRpmWindowStartedMs = 0;

void ARDUINO_ISR_ATTR ductFanTachFalling() {
  portENTER_CRITICAL_ISR(&ductFanTachMutex);
  ++ductFanTachPulses;
  portEXIT_CRITICAL_ISR(&ductFanTachMutex);
}

bool updateDuctFanRpm(uint64_t &rpm) {
  if (millis() - ductFanRpmWindowStartedMs < DUCT_FAN_RPM_INTERVAL_MS) {
    return false;
  }

  portENTER_CRITICAL(&ductFanTachMutex);
  const unsigned long now = millis();
  const uint32_t pulses = ductFanTachPulses;
  ductFanTachPulses = 0;
  portEXIT_CRITICAL(&ductFanTachMutex);

  const unsigned long elapsedMs = now - ductFanRpmWindowStartedMs;
  ductFanRpmWindowStartedMs = now;
  rpm = (60000ULL * pulses) /
        (static_cast<uint64_t>(elapsedMs) * DUCT_FAN_TACH_PULSES_PER_REV);
  return true;
}

struct SensorSample {
  double oxygenPercent = NAN;
  Sht3xSensor::Reading air;
  unsigned long oxygenSampledAt = 0;
  unsigned long airSampledAt = 0;
};

portMUX_TYPE sensorMutex = portMUX_INITIALIZER_UNLOCKED;
SensorSample latestSensors;

void updateSensors() {
  const bool oxygenUpdated = oxygen.update(millis());
  const bool airUpdated = airSensor.update(millis());
  if (!oxygenUpdated && !airUpdated) return;

  const unsigned long now = millis();
  const double oxygenPercent = oxygen.reading(now);
  const auto air = airSensor.reading(now);
  portENTER_CRITICAL(&sensorMutex);
  if (oxygenUpdated) {
    latestSensors.oxygenPercent = oxygenPercent;
    latestSensors.oxygenSampledAt = now;
  }
  if (airUpdated) {
    latestSensors.air = air;
    latestSensors.airSampledAt = now;
  }
  portEXIT_CRITICAL(&sensorMutex);
}

WiFiClient transport;
MQTTClient mqtt(256);
char clientId[24];
char mqttTopic[sizeof(MQTT_TOPIC_PREFIX) + MAX_REACTOR_NAME_LENGTH];
const char *reactorMapStatus = "LittleFS unavailable";
char chipId[13];
unsigned long lastPublishMs = 0;
unsigned long lastWifiAttemptMs = 0;
unsigned long lastBrokerAttemptMs = 0;
std::atomic<bool> wifiConnected{false};
bool mqttTaskReady = false;
RevMDisplay display;
bool displayReady = false;
constexpr int16_t DISPLAY_COLUMN_WIDTH = 80;
constexpr int16_t DISPLAY_ROW_HEIGHT = 120;
constexpr int16_t DISPLAY_TEXT_MARGIN = 6;
constexpr int16_t DISPLAY_TEXT_WIDTH = 16;
constexpr int16_t DISPLAY_TEXT_HEIGHT = DISPLAY_ROW_HEIGHT - 2 * DISPLAY_TEXT_MARGIN;
constexpr int16_t DISPLAY_TITLE_X = 58;
constexpr int16_t DISPLAY_VALUE_X = 32;
constexpr int16_t DISPLAY_STATUS_X = 7;
GFXcanvas16 displayTextCanvas(DISPLAY_TEXT_WIDTH, DISPLAY_TEXT_HEIGHT);

void drawRotatedText(int column, int row, int16_t x, uint8_t size, const char *text,
                     uint16_t color = ST77XX_WHITE, const GFXfont *font = nullptr) {
  displayTextCanvas.fillScreen(ST77XX_BLACK);
  displayTextCanvas.setFont(font);
  displayTextCanvas.setTextSize(size);
  displayTextCanvas.setTextColor(color);
  displayTextCanvas.setCursor(0, font ? 12 : 0);
  displayTextCanvas.print(text);
  display.drawRGBBitmap(column * DISPLAY_COLUMN_WIDTH + x,
                        row * DISPLAY_ROW_HEIGHT + DISPLAY_TEXT_MARGIN,
                        displayTextCanvas.getBuffer(), DISPLAY_TEXT_WIDTH, DISPLAY_TEXT_HEIGHT);
}

void setupDisplay() {
  displayReady = display.initPanel();
  if (!displayReady) return;
  displayTextCanvas.setRotation(1);
  displayTextCanvas.setTextWrap(false);
  constexpr const char *titles[][4] = {
      {"CURRENT C", "O2 (%)", "TEMP_AIR C", "HUMIDITY %RH"},
      {"TARGET C", "EXPERIMENT", "DUCT PWM", "LED PWM"},
  };
  for (int column = 0; column < 4; ++column) {
    drawRotatedText(column, 0, DISPLAY_TITLE_X, 1, titles[0][column]);
    drawRotatedText(column, 1, DISPLAY_TITLE_X, 2, titles[1][column], ST77XX_CYAN, &TomThumb);
  }
  display.drawFastHLine(0, DISPLAY_ROW_HEIGHT, display.width(), ST77XX_WHITE);
  for (int column = 1; column < 4; ++column) {
    display.drawFastVLine(column * DISPLAY_COLUMN_WIDTH, 0, display.height(), ST77XX_WHITE);
  }
}

void updateDisplay(const ControlSample &sample, bool hasSample, bool ledEnabled,
                   unsigned long now) {
  enum Field { Current, Oxygen, Wifi, Humidity, Target, Experiment, AirTemperature,
               Led, Duct, LedStatus, DuctStatus, FieldCount };
  static unsigned long lastDrawMs = 0;
  static int selectedCell = -1;
  static char lastText[FieldCount][16]{};
  if (!displayReady || now - lastDrawMs < DISPLAY_INTERVAL_MS) return;
  lastDrawMs = now;

  // Only redraw changed fields. Each bitmap clears the previous text in its strip.
  const auto drawText = [](Field field, int column, int row, int16_t x, uint8_t size,
                           const char *text) {
    if (strcmp(lastText[field], text) == 0) return;
    strcpy(lastText[field], text);
    drawRotatedText(column, row, x, size, text);
  };
  const auto drawReading = [&](Field field, int column, int row, double reading, int decimals) {
    char value[16];
    if (isfinite(reading)) snprintf(value, sizeof(value), "%-6.*f", decimals, reading);
    else strcpy(value, "ERROR ");
    drawText(field, column, row, DISPLAY_VALUE_X, 2, value);
  };

  const bool fresh = hasSample && controlSampleIsFresh(sample, now);
  const int selected = fresh ? static_cast<int>(sample.selection) : -1;
  const auto drawSelection = [](int column, uint16_t color) {
    display.drawRect(2 + DISPLAY_COLUMN_WIDTH * column, 2 + DISPLAY_ROW_HEIGHT,
                     DISPLAY_COLUMN_WIDTH - 2, DISPLAY_ROW_HEIGHT - 4, color);
  };
  if (selectedCell != selected) {
    if (selectedCell >= 0) drawSelection(selectedCell, ST77XX_BLACK);
    if (selected >= 0) drawSelection(selected, ST77XX_CYAN);
    selectedCell = selected;
  }

  const auto air = airSensor.reading(now);
  drawReading(Current, 0, 0, fresh ? sample.temperatureC : NAN, 1);
  drawReading(Oxygen, 1, 0, oxygen.reading(now), 2);
  drawText(Wifi, 1, 0, DISPLAY_STATUS_X, 1,
           wifiConnected.load(std::memory_order_relaxed) ? "Wi-Fi ON " : "Wi-Fi OFF");
  drawReading(AirTemperature, 2, 0, air.tempAirC, 1);
  drawReading(Humidity, 3, 0, air.humidity, 1);
  if (fresh && sample.selection == MenuItem::Target && !sample.valueVisible) {
    drawText(Target, 0, 1, DISPLAY_VALUE_X, 2, "      ");
  } else {
    drawReading(Target, 0, 1, fresh ? sample.displayedTargetC : NAN, 1);
  }
  drawText(Experiment, 1, 1, DISPLAY_VALUE_X, 2,
           fresh ? (sample.isRunning ? "ON    " : "OFF   ") : "ERROR ");
  const auto drawPwm = [&](Field field, MenuItem item, uint8_t percent) {
    char value[8] = "ERROR ";
    if (fresh) {
      if (sample.selection == item && !sample.valueVisible) strcpy(value, "      ");
      else snprintf(value, sizeof(value), "%3u%%  ", static_cast<unsigned>(percent));
    }
    drawText(field, static_cast<int>(item), 1, DISPLAY_VALUE_X, 2, value);
  };
  drawPwm(Led, MenuItem::LedPwm, sample.displayedLedPercent);
  drawPwm(Duct, MenuItem::DuctPwm, sample.displayedDuctPercent);
  const bool ledOn = ledEnabled && sample.ledPercent;
  drawText(LedStatus, static_cast<int>(MenuItem::LedPwm), 1, DISPLAY_STATUS_X, 1,
           leds.fault() ? "UNAVAILABLE" : (ledOn ? "           " : "OUTPUT OFF "));
  drawText(DuctStatus, static_cast<int>(MenuItem::DuctPwm), 1, DISPLAY_STATUS_X, 1,
           ductReady ? "           " : "FULL SPEED ");
}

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

// Load the reactor name and LED map once without formatting or writing flash.
void loadConfiguration() {
  String reactorName;
  if (LittleFS.begin(false)) {
    File map = LittleFS.open(REACTOR_MAP_PATH, "r");
    if (map) {
      reactorName = findReactorName(map, chipId);
      reactorMapStatus = reactorName.length() ? "reactors.ini match" : "no valid Chip ID entry";
    } else {
      reactorMapStatus = "reactors.ini missing";
    }
    map.close();
    if (i2cReady) {
      File ledConfig = LittleFS.open("/led_config.json", "r");
      leds.begin(ledConfig, DEFAULT_LED_PWM_PERCENT);
      ledConfig.close();
    }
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

int formatTelemetry(char (&payload)[TELEMETRY_PAYLOAD_SIZE], const ControlSample &sample, bool hasSample) {
  portENTER_CRITICAL(&sensorMutex);
  const SensorSample sensors = latestSensors;
  portEXIT_CRITICAL(&sensorMutex);
  const unsigned long now = millis();
  const bool controlFresh = hasSample && controlSampleIsFresh(sample, now);
  const auto air = now - sensors.airSampledAt <= SENSOR_SAMPLE_MAX_AGE_MS
      ? sensors.air : Sht3xSensor::Reading{};
  char temperature[16];
  char oxygenValue[16];
  char pwm[16];
  char ledPwmValue[16];
  char ductPwmValue[16];
  char tempAir[16];
  char humidity[16];
  formatSensorValue(temperature, controlFresh ? sample.temperatureC : NAN);
  formatSensorValue(oxygenValue, now - sensors.oxygenSampledAt <= SENSOR_SAMPLE_MAX_AGE_MS
      ? sensors.oxygenPercent : NAN);
  formatSensorValue(pwm, controlFresh ? sample.pwmPercent : NAN);
  formatSensorValue(ledPwmValue, controlFresh ? sample.ledPercent : NAN);
  formatSensorValue(ductPwmValue, controlFresh ? sample.ductPercent : NAN);
  formatSensorValue(tempAir, air.tempAirC);
  formatSensorValue(humidity, air.humidity);

  const int length = snprintf(payload, sizeof(payload),
      "{\"is_running\":%s,\"temp_pv\":%s,\"temp_sp\":%.2f,"
      "\"o2_conc\":%s,\"peltier_pwm\":%s,\"humidity\":%s,\"temp_air\":%s,"
      "\"led_pwm\":%s,\"duct_pwm\":%s}",
      hasSample && sample.isRunning ? "true" : "false", temperature,
      hasSample ? sample.targetC : static_cast<double>(DEFAULT_TARGET_C),
      oxygenValue, pwm, humidity, tempAir, ledPwmValue, ductPwmValue);
  return length > 0 && static_cast<size_t>(length) < sizeof(payload) ? length : 0;
}

void publishTelemetry(const ControlSample &sample) {
  char payload[TELEMETRY_PAYLOAD_SIZE];
  const int length = formatTelemetry(payload, sample, true);
  if (!length) {
    if (Serial) Serial.println("[MQTT] Publish failed: JSON formatting error");
    return;
  }

  const bool acknowledged = mqtt.publish(mqttTopic, payload, length, false, 1);
  if (!Serial) return;
  if (acknowledged) {
    Serial.printf("[MQTT] PUBACK %s\n", mqttTopic);
  } else {
    Serial.printf("[MQTT] Publish failed on %s (error %d)\n", mqttTopic, mqtt.lastError());
  }
}

void pollMqtt() {
  const unsigned long now = millis();
  const bool connectedToWifi = WiFi.isConnected();
  const bool hadWifi = wifiConnected.exchange(connectedToWifi, std::memory_order_relaxed);
  if (!connectedToWifi) {
    if (hadWifi) {
      transport.stop();
      lastWifiAttemptMs = now;
      if (Serial) Serial.println("[MQTT] Wi-Fi disconnected");
    }
    if (now - lastWifiAttemptMs >= WIFI_RETRY_INTERVAL_MS) {
      // Give Arduino's auto-reconnect a window, then stop any in-flight join
      // before WiFi.begin() applies the station configuration again.
      if (WiFi.mode(WIFI_OFF)) {
        if (Serial) Serial.println("[MQTT] Connecting to Wi-Fi");
        WiFi.begin(STATION_SSID, STATION_PASSWORD);
      } else if (Serial) {
        Serial.println("[MQTT] Could not stop Wi-Fi before retry");
      }
      lastWifiAttemptMs = millis();
    }
    return;
  }

  if (!hadWifi) {
    lastBrokerAttemptMs = now - MQTT_RETRY_INTERVAL_MS;
    if (Serial) Serial.println("[MQTT] Wi-Fi connected");
  }
  if (!mqtt.connected()) {
    if (now - lastBrokerAttemptMs < MQTT_RETRY_INTERVAL_MS) return;
    const bool connected = mqtt.connect(clientId);
    lastBrokerAttemptMs = millis();
    if (!connected) {
      if (Serial) Serial.printf("[MQTT] Broker connection failed (%d)\n", mqtt.lastError());
      return;
    }
    if (Serial) Serial.println("[MQTT] Broker connected");
  }
  if (!mqtt.loop()) {
    if (Serial) Serial.printf("[MQTT] Connection lost (error %d)\n", mqtt.lastError());
    return;
  }
  if (millis() - lastPublishMs < MQTT_PUBLISH_INTERVAL_MS) return;

  ControlSample sample;
  if (!copyControlSample(sample)) return;

  lastPublishMs = millis();
  publishTelemetry(sample);
}

// Network operations can block here without holding either snapshot lock.
void networkingTask(void *) {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  transport.setConnectionTimeout(3000);
  mqtt.begin(MQTT_BROKER, MQTT_PORT, transport);
  mqtt.setTimeout(1000);
  snprintf(clientId, sizeof(clientId), "pp-%s", chipId);
  lastPublishMs = millis();
  lastWifiAttemptMs = lastPublishMs - WIFI_RETRY_INTERVAL_MS;
  for (;;) {
    pollMqtt();
    delay(20);
  }
}
}  // namespace

void encoderChanged() {
  portENTER_CRITICAL_ISR(&encoderMutex);
  const uint8_t state = (digitalRead(RevM::ENCODER_CLK) << 1) |
                        digitalRead(RevM::ENCODER_DT);
  const int step = rotary.update(state);
  // Bound the interrupt mailbox if the foreground is temporarily busy.
  if (step > 0 && pendingEncoderSteps < 1000) ++pendingEncoderSteps;
  if (step < 0 && pendingEncoderSteps > -1000) --pendingEncoderSteps;
  portEXIT_CRITICAL_ISR(&encoderMutex);
}

EditableSetting *selectedSetting() {
  switch (selection) {
    case MenuItem::Target: return &target;
    case MenuItem::LedPwm: return &ledPwm;
    case MenuItem::DuctPwm: return &ductPwm;
    default: return nullptr;
  }
}

void updateControls(unsigned long now) {
  portENTER_CRITICAL(&encoderMutex);
  const int steps = pendingEncoderSteps * ENCODER_DIRECTION;
  pendingEncoderSteps = 0;
  portEXIT_CRITICAL(&encoderMutex);
  auto *setting = selectedSetting();
  if (setting && setting->editing) {
    setting->turn(steps, now);
  } else if (steps) {
    constexpr int count = static_cast<int>(MenuItem::Count);
    selection = static_cast<MenuItem>((static_cast<int>(selection) + steps % count + count) % count);
    setting = selectedSetting();
  }

  const bool raw = digitalRead(RevM::ENCODER_SW);
  if (raw != buttonRaw) {
    buttonRaw = raw;
    buttonChangedMs = now;
  }
  if (raw != buttonStable && now - buttonChangedMs >= BUTTON_DEBOUNCE_MS) {
    buttonStable = raw;
    if (buttonStable != LOW) return;
    if (!setting) {
      isRunning = !isRunning;
    } else if (setting->editing) {
      // Discard integral effort accumulated for the old target.
      if (setting == &target && setting->draft != setting->applied) integralPercent = 0.0;
      setting->confirm();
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
  lastPowerPercent = peltierReady ? clampPower(percent) : 0.0;
  const auto duty = static_cast<uint32_t>(lround(lastPowerPercent * 255.0 / 100.0));
  if (!duty) digitalWrite(RevM::PELTIER_EN, LOW);
  if (peltierReady && ledcWrite(RevM::PELTIER_RPWM, duty)) {
    if (duty) digitalWrite(RevM::PELTIER_EN, HIGH);
  } else {
    digitalWrite(RevM::PELTIER_EN, LOW);
    lastPowerPercent = 0.0;
  }
}

double calculatePid(double temperatureC, double dtSeconds) {
  const double direction = COOLING_MODE ? 1.0 : -1.0;
  const double error = direction * (temperatureC - target.applied * 0.5);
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

void controlTask(void *) {
  const bool thermocoupleReady = thermocouple.begin();
  // An unplugged data line reads all ones, which the MAX31855 library flags.
  pinMode(RevM::MAX31855_DO, INPUT_PULLUP);

  pinMode(RevM::ENCODER_CLK, INPUT_PULLUP);
  pinMode(RevM::ENCODER_DT, INPUT_PULLUP);
  pinMode(RevM::ENCODER_SW, INPUT_PULLUP);
  rotary.previous = (digitalRead(RevM::ENCODER_CLK) << 1) |
                    digitalRead(RevM::ENCODER_DT);
  buttonRaw = buttonStable = digitalRead(RevM::ENCODER_SW);
  attachInterrupt(digitalPinToInterrupt(RevM::ENCODER_CLK), encoderChanged, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RevM::ENCODER_DT), encoderChanged, CHANGE);

  lastSampleMs = millis();
  for (;;) {
    const unsigned long now = millis();
    updateControls(now);
    const unsigned long elapsedMs = now - lastSampleMs;
    if (elapsedMs >= SAMPLE_INTERVAL_MS) {
      lastSampleMs = now;
      const double temperatureC = thermocoupleReady ? thermocouple.readCelsius() : NAN;
      if (!isfinite(temperatureC)) {
        setPower(0.0);
        integralPercent = 0.0;
        hasPreviousTemperature = false;
      } else {
        setPower(calculatePid(temperatureC, elapsedMs / 1000.0));
      }
      const auto *setting = selectedSetting();
      const ControlSample sample{millis(), isRunning, selection, setting && setting->editing,
                                 !setting || setting->visible(now), temperatureC,
                                 target.applied * 0.5, target.displayed() * 0.5, lastPowerPercent,
                                 static_cast<uint8_t>(ledPwm.applied),
                                 static_cast<uint8_t>(ductPwm.applied),
                                 static_cast<uint8_t>(ledPwm.displayed()),
                                 static_cast<uint8_t>(ductPwm.displayed())};
      portENTER_CRITICAL(&controlMutex);
      latestControl = sample;
      hasControlSample = true;
      portEXIT_CRITICAL(&controlMutex);
    }
    vTaskDelay(1);
  }
}

void updateDuctPwm(uint8_t percent) {
  if (!ductReady || percent == appliedDuctPercent) return;
  // Q1 inverts GPIO14: the fan input is high while the transistor is off.
  const uint32_t duty = ((100 - percent) * 255 + 50) / 100;
  if (ledcWrite(RevM::FAN_PWM, duty)) {
    appliedDuctPercent = percent;
    return;
  }
  ductReady = false;
  ledcDetach(RevM::FAN_PWM);
  pinMode(RevM::FAN_PWM, OUTPUT);
  digitalWrite(RevM::FAN_PWM, LOW);
}

void setup() {
  RevM::configureOutputs();
  ductFanRpmWindowStartedMs = millis();
  attachInterrupt(digitalPinToInterrupt(RevM::FAN_TACH), ductFanTachFalling, FALLING);
  Serial.begin(115200);
  Wire.begin();
  Wire.setTimeout(I2C_TIMEOUT_MS, true);
  setupDisplay();

  if (!MQTT_ENABLED) return;
  mqttTaskReady = xTaskCreatePinnedToCore(networkingTask, "network", 6144, nullptr, 1,
                                        nullptr, NETWORK_CORE) == pdPASS;
}

void loop() {
  static bool monitorWasOpen = false;
  static bool fanSpeedSufficient = false;
  static ControlSample lastShown{};
  static unsigned long lastSerialTelemetryMs = 0;
  static uint32_t loopCount = 0;
  ++loopCount;
  const bool monitorOpen = static_cast<bool>(Serial);
  if (monitorOpen && !monitorWasOpen) {
    Serial.printf("[MQTT] Chip ID %s, topic %s\n", chipId, mqttTopic);
    Serial.printf("[MQTT] Topic selection: %s\n", reactorMapStatus);
    const auto resetReason = esp_reset_reason();
    Serial.printf("[Rev.M] Local core=%d, network core=%d, reset reason=%d%s\n",
                  ARDUINO_RUNNING_CORE, static_cast<int>(NETWORK_CORE),
                  static_cast<int>(resetReason), resetReason == ESP_RST_BROWNOUT ? " (brownout)" : "");
    Serial.printf("[Rev.M] I2C %s, Peltier PWM %s, LED bank %s\n",
                  i2cReady ? "ready" : "unavailable",
                  controlReady && peltierReady ? "ready" : "disabled",
                  controlReady && !leds.fault() ? "ready" : "disabled");
    leds.printStatus(Serial);
    if (!displayReady) Serial.println("[Rev.M] TFT SPI initialization failed");
    if (!MQTT_ENABLED) {
      Serial.println("[MQTT] Configure STATION_SSID and STATION_PASSWORD to enable telemetry");
    } else if (!mqttTaskReady) {
      Serial.println("[MQTT] Network task could not start");
    }
  }
  const int serialCommand = Serial.available() ? Serial.read() : -1;
  if (serialCommand == 'l') leds.printStatus(Serial);
  ControlSample sample;
  const bool hasSample = copyControlSample(sample);
  if (serialCommand == 'u') {
    const unsigned long now = millis();
    Serial.printf("[Rev.M] uptime_ms=%lu local_loops=%lu control_age_ms=%ld reset_reason=%d\n", now,
                  static_cast<unsigned long>(loopCount),
                  hasSample ? static_cast<long>(now - sample.sampledAt) : -1L,
                  static_cast<int>(esp_reset_reason()));
  }
  if (monitorOpen && hasSample &&
      (!monitorWasOpen || !lastShown.sampledAt ||
       sample.selection != lastShown.selection || sample.editing != lastShown.editing ||
       sample.displayedTargetC != lastShown.displayedTargetC ||
       sample.displayedLedPercent != lastShown.displayedLedPercent ||
       sample.displayedDuctPercent != lastShown.displayedDuctPercent ||
       sample.isRunning != lastShown.isRunning)) {
    constexpr const char *names[] = {"TARGET C", "EXPERIMENT", "DUCT PWM", "LED PWM"};
    Serial.printf("[UI] %s%s | Target %.1f C | LED %u%% | Duct %u%% | %s EXP\n",
                  names[static_cast<int>(sample.selection)], sample.editing ? " (editing)" : "",
                  sample.displayedTargetC, static_cast<unsigned>(sample.displayedLedPercent),
                  static_cast<unsigned>(sample.displayedDuctPercent),
                  sample.isRunning ? "ON" : "OFF");
    lastShown = sample;
  }
  if (i2cReady) updateSensors();
  const unsigned long now = millis();
  const bool fresh = hasSample && controlSampleIsFresh(sample, now);
  if (fresh) updateDuctPwm(sample.ductPercent);
  uint64_t ductRpm = 0;
  const bool ductRpmUpdated = updateDuctFanRpm(ductRpm);
  if (ductRpmUpdated) {
    const uint32_t minimumRpm = fanSpeedSufficient ? DUCT_FAN_LED_CUTOFF_RPM
                                                   : DUCT_FAN_LED_RESTART_RPM;
    fanSpeedSufficient = ductRpm >= minimumRpm;
  }
  const bool ledEnabled = fresh && isfinite(sample.temperatureC) && fanSpeedSufficient;
  leds.update(hasSample ? sample.ledPercent : DEFAULT_LED_PWM_PERCENT, ledEnabled, now);
  updateDisplay(sample, hasSample, ledEnabled, now);
  if (monitorOpen && ductRpmUpdated) {
    Serial.printf("[DUCT] duct_rpm=%llu\n", static_cast<unsigned long long>(ductRpm));
  }
  if (monitorOpen && (!monitorWasOpen || now - lastSerialTelemetryMs >= SERIAL_TELEMETRY_INTERVAL_MS)) {
    lastSerialTelemetryMs = now;
    char payload[TELEMETRY_PAYLOAD_SIZE];
    if (formatTelemetry(payload, sample, hasSample)) Serial.printf("[DATA] %s %s\n", mqttTopic, payload);
  }
  monitorWasOpen = monitorOpen;
  delay(20);
}
