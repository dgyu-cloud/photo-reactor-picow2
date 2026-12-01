// Standalone Rev.M hardware diagnostic. Peltier and LED outputs stay disabled.
#include <Adafruit_MAX31855.h>
#include <driver/gpio.h>
#include "board_rev_m.h"
#include "oxygen_sensor.h"
#include "rev_m_display.h"
#include "sht3x_sensor.h"

namespace {
Adafruit_MAX31855 thermocouple(RevM::MAX31855_CLK, RevM::MAX31855_CS,
                              RevM::MAX31855_DO);
OxygenSensor oxygen;
Sht3xSensor airSensor;
RevMDisplay display;
bool i2cReady = false;
bool displayReady = false;
uint32_t lastReport = 0;
uint32_t tachEdges = 0;
portMUX_TYPE tachMutex = portMUX_INITIALIZER_UNLOCKED;

void onTachEdge() {
  portENTER_CRITICAL_ISR(&tachMutex);
  ++tachEdges;
  portEXIT_CRITICAL_ISR(&tachMutex);
}

void scanBus() {
  Serial.printf("[DBG] Idle I2C SDA GPIO%u=%d SCL GPIO%u=%d\n",
                RevM::I2C_SDA, gpio_get_level(static_cast<gpio_num_t>(RevM::I2C_SDA)),
                RevM::I2C_SCL, gpio_get_level(static_cast<gpio_num_t>(RevM::I2C_SCL)));
  Serial.print("[DBG] I2C ACK:");
  bool found = false;
  for (uint8_t address = 0x08; address <= 0x77; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() != 0) continue;
    Serial.printf(" 0x%02X", address);
    found = true;
  }
  if (!found) Serial.print(" none");
  Serial.println();
}

void testDisplay(uint8_t mode) {
  displayReady = display.initPanel(mode);
  if (!displayReady) {
    Serial.println("[DBG] TFT SPI initialization failed");
    return;
  }
  const unsigned int modeNumber = mode == SPI_MODE3 ? 3 : 0;
  display.setCursor(12, 16);
  display.setTextSize(2);
  display.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  display.printf("Rev.M TFT SPI mode %u", modeNumber);
  display.fillRect(12, 52, 96, 24, ST77XX_RED);
  display.fillRect(112, 52, 96, 24, ST77XX_GREEN);
  display.fillRect(212, 52, 96, 24, ST77XX_BLUE);
  Serial.printf("[DBG] Sent TFT RGB test in SPI mode %u. Send 0 or 3 to retry.\n", modeNumber);
}
} // namespace

void setup() {
  RevM::configureOutputs();
  attachInterrupt(digitalPinToInterrupt(RevM::FAN_TACH), onTachEdge, FALLING);
  Serial.begin(115200);
  delay(1500);
  Serial.println("[DBG] Rev.M sensor-debug; Peltier and LEDs disabled");
  testDisplay(SPI_MODE3);
  const bool thermocoupleReady = thermocouple.begin();
  pinMode(RevM::MAX31855_DO, INPUT_PULLUP);
  Serial.printf("[DBG] MAX31855 init=%s (CLK=%u SO=%u CS=%u)\n",
                thermocoupleReady ? "ok" : "failed",
                RevM::MAX31855_CLK, RevM::MAX31855_DO, RevM::MAX31855_CS);
  i2cReady = RevM::beginI2c();
  if (i2cReady) {
    scanBus();
    Serial.println("[DBG] Send s to scan again");
  } else {
    Serial.println("[DBG] I2C initialization failed");
  }
  portENTER_CRITICAL(&tachMutex);
  tachEdges = 0;
  lastReport = millis();
  portEXIT_CRITICAL(&tachMutex);
}

void loop() {
  if (Serial.available()) {
    const int command = Serial.read();
    if (command == 's' && i2cReady) scanBus();
    if (command == '0') testDisplay(SPI_MODE0);
    if (command == '3') testDisplay(SPI_MODE3);
  }
  const uint32_t now = millis();
  if (i2cReady) {
    oxygen.update(now);
    airSensor.update(millis());
  }

  const uint32_t elapsedMs = now - lastReport;
  if (elapsedMs >= 2000) {
    lastReport = now;
    portENTER_CRITICAL(&tachMutex);
    const uint32_t edges = tachEdges;
    tachEdges = 0;
    portEXIT_CRITICAL(&tachMutex);

    const double temperature = thermocouple.readCelsius();
    const double internal = thermocouple.readInternal();
    const uint8_t fault = thermocouple.readError();
    Serial.printf("[DBG] MAX31855 C=%.2f internal=%.2f fault=0x%02X\n",
                  temperature, internal, fault);
    Serial.printf("[DBG] MAX31855 SO GPIO%u idle=%d\n", RevM::MAX31855_DO,
                  gpio_get_level(static_cast<gpio_num_t>(RevM::MAX31855_DO)));
    Serial.printf("[DBG] Fan TACH GPIO%u: %.2f pulses/s\n",
                  RevM::FAN_TACH, edges * 1000.0 / elapsedMs);

    if (displayReady) {
      display.setCursor(12, 100);
      display.printf("Temp C: %-8.2f", temperature);
      display.setCursor(12, 130);
      display.printf("O2 %%: %-8.2f", oxygen.reading(now));
      display.setCursor(12, 160);
      display.printf("Fan pulses/s: %-8.2f", edges * 1000.0 / elapsedMs);
    }

    if (i2cReady) {
      const auto air = airSensor.reading(now);
      Serial.printf("[DBG] O2 addr=0x%02X status=%s percent=%.2f\n",
                    oxygen.address, oxygen.status, oxygen.reading(now));
      if (isfinite(air.tempAirC)) {
        Serial.printf("[DBG] SHT3x addr=0x44 moisture=%.2f %%RH temp_air=%.2f C\n",
                      air.humidity, air.tempAirC);
      } else {
        Serial.println("[DBG] SHT3x addr=0x44 moisture=null temp_air=null");
      }
    }
  }
  delay(20);
}
