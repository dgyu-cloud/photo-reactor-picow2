#pragma once

#include <FS.h>
#include <Wire.h>
#include <cJSON.h>
#include <cmath>
#include <cstdlib>
#include <memory>
#include "board_rev_m.h"

class LedPwm {
 public:
  bool begin(fs::File &file, uint8_t initialPercent) {
    setupStatus = "led_config.json missing";
    if (!file) return false;
    setupStatus = "could not read led_config.json";
    if (file.size() > 8192) return false;
    file.setTimeout(0);
    const String source = file.readString();
    if (source.length() != file.size()) return false;
    const std::unique_ptr<cJSON, decltype(&cJSON_Delete)> config(
        cJSON_ParseWithOpts(source.c_str(), nullptr, true), cJSON_Delete);
    setupStatus = "invalid led_config.json";
    if (!config) return false;

    const cJSON *root = config.get();
    const cJSON *polarity = field(root, "active_low");
    const cJSON *expanders = field(root, "expanders");
    const cJSON *leds = field(root, "leds");
    const cJSON *duty = field(root, "optimized_pwm_pct");
    const cJSON *sda = field(root, "sda");
    const cJSON *scl = field(root, "scl");
    const int frequency = integer(field(root, "pwm_frequency_hz"));
    if ((sda && integer(sda) != RevM::I2C_SDA) || (scl && integer(scl) != RevM::I2C_SCL)) {
      setupStatus = "JSON I2C pins do not match Rev.M";
      return false;
    }
    if (frequency < 24 || frequency > 1526 || !cJSON_IsBool(polarity) ||
        !hasCount(expanders, BANKS) || !hasCount(leds, LED_COUNT) ||
        !hasCount(duty, LED_COUNT)) return false;

    const cJSON *entry = nullptr;
    cJSON_ArrayForEach(entry, expanders) {
      const int id = integer(field(entry, "id"));
      const char *address = cJSON_GetStringValue(field(entry, "address"));
      if (id < 1 || id > BANKS || addresses[id - 1] || !address) return false;
      char *end = nullptr;
      const long value = strtol(address, &end, 16);
      if (*end || value < 0x40 || value > 0x6F) return false;
      addresses[id - 1] = static_cast<uint8_t>(value);
    }
    if (addresses[0] == addresses[1]) return false;

    // Each channel starts at full-off, including the eight unused outputs.
    bool seen[LED_COUNT]{};
    bool occupied[BANKS][CHANNELS]{};
    cJSON_ArrayForEach(entry, leds) {
      const int led = integer(field(entry, "led"));
      const int bank = integer(field(entry, "expander")) - 1;
      const int channel = integer(field(entry, "channel"));
      if (led < 1 || led > LED_COUNT || seen[led - 1] || bank < 0 || bank >= BANKS ||
          channel < 0 || channel >= CHANNELS || occupied[bank][channel]) return false;
      const cJSON *percent = cJSON_GetArrayItem(duty, led - 1);
      if (!cJSON_IsNumber(percent) || !std::isfinite(percent->valuedouble) ||
          percent->valuedouble < 0 || percent->valuedouble > 100) return false;
      seen[led - 1] = true;
      occupied[bank][channel] = true;
      baseCounts[bank][channel] = lround(percent->valuedouble * 4096 / 100);
    }

    prescale = static_cast<uint8_t>(
        constrain(lround(25000000.0 / (4096.0 * frequency)) - 1, 3L, 255L));
    mode2 = cJSON_IsTrue(polarity) ? 0x15 : 0x04;
    configReady = true;
    initializeHardware(millis(), initialPercent);
    return ready;
  }

  void update(uint8_t percent, bool enabled, uint32_t now) {
    if (configReady && !ready && now - lastAttemptMs >= 2000) {
      initializeHardware(now, percent);
    }
    if (!ready || !enabled || percent == 0) {
      digitalWrite(RevM::PCA9685_OE, HIGH);
      return;
    }
    if (percent != appliedPercent) {
      digitalWrite(RevM::PCA9685_OE, HIGH);
      if (writeFailed && now - lastAttemptMs < 1000) return;
      lastAttemptMs = now;
      writeFailed = !writeDuties(percent);
      appliedPercent = writeFailed ? -1 : percent;
      if (writeFailed) return;
    }
    digitalWrite(RevM::PCA9685_OE, LOW);
  }

  bool fault() const { return !ready || writeFailed; }

  void printStatus(Print &out) const {
    out.printf("[LED] %s\n", writeFailed ? "PWM write failed" : setupStatus);
    if (!configReady) return;
    for (int bank = 0; bank < BANKS; ++bank) {
      out.printf("[LED] Expander %d at 0x%02X: %s (Wire=%u)\n", bank + 1,
                 addresses[bank], probeResult[bank] == 0 ? "ACK" : "no ACK",
                 probeResult[bank]);
    }
  }

 private:
  static constexpr int BANKS = 2;
  static constexpr int CHANNELS = 16;
  static constexpr int LED_COUNT = 24;
  bool ready = false;
  bool writeFailed = false;
  bool configReady = false;
  const char *setupStatus = "not checked (LittleFS or I2C unavailable)";
  int appliedPercent = -1;
  uint32_t lastAttemptMs = 0;
  uint8_t prescale = 0;
  uint8_t mode2 = 0;
  uint8_t addresses[BANKS]{};
  uint8_t probeResult[BANKS]{};
  uint16_t baseCounts[BANKS][CHANNELS]{};

  void initializeHardware(uint32_t now, uint8_t percent) {
    lastAttemptMs = now;
    // Check both addresses before configuring either PWM bank.
    bool allResponded = true;
    for (int bank = 0; bank < BANKS; ++bank) {
      Wire.beginTransmission(addresses[bank]);
      probeResult[bank] = Wire.endTransmission();
      if (probeResult[bank] != 0) allResponded = false;
    }
    if (!allResponded) {
      setupStatus = "PCA9685 address probe failed";
      return;
    }

    setupStatus = "PCA9685 register setup failed";
    for (int bank = 0; bank < BANKS; ++bank) {
      const uint8_t address = addresses[bank];
      // MODE1: disable ALLCALL, enable register auto-increment and sleep
      // before changing the PWM prescaler. MODE2 selects polarity and OE level.
      if (!write(address, 0x00, 0x30) || !write(address, 0x01, mode2) ||
          !write(address, 0xFE, prescale) || !write(address, 0x00, 0x20)) return;
      delayMicroseconds(500); // Let the oscillator stabilize before writing PWM.
    }
    ready = writeDuties(percent);
    setupStatus = ready ? "ready" : "initial PWM write failed";
    if (ready) appliedPercent = percent;
  }

  bool writeDuties(uint8_t percent) const {
    for (int bank = 0; bank < BANKS; ++bank) {
      Wire.beginTransmission(addresses[bank]);
      Wire.write(uint8_t{0x06}); // LED0_ON_L, followed by all 16 outputs.
      for (const uint16_t base : baseCounts[bank]) {
        const uint16_t count = (uint32_t{base} * percent + 50) / 100;
        Wire.write(uint8_t{0});
        Wire.write(uint8_t(count == 4096 ? 0x10 : 0));
        Wire.write(uint8_t(count));
        Wire.write(uint8_t(count == 0 ? 0x10 : (count >> 8) & 0x0F));
      }
      if (Wire.endTransmission() != 0) return false;
    }
    return true;
  }

  static const cJSON *field(const cJSON *object, const char *name) {
    return cJSON_GetObjectItemCaseSensitive(object, name);
  }

  static int integer(const cJSON *item) {
    if (!cJSON_IsNumber(item) || item->valuedouble < 0 ||
        item->valuedouble != item->valueint) return -1;
    return item->valueint;
  }

  static bool hasCount(const cJSON *item, int count) {
    return cJSON_IsArray(item) && cJSON_GetArraySize(item) == count;
  }

  static bool write(uint8_t address, uint8_t reg, uint8_t value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
  }
};
