#pragma once

#include <Arduino.h>
#include <Wire.h>

class Sht3xSensor {
 public:
  struct Reading {
    double tempAirC = NAN;
    double humidity = NAN;
  };

  Reading reading(uint32_t now) const {
    return now - lastReadingMs <= MAX_READING_AGE_MS ? latest : Reading{};
  }

  // Call only when the shared I2C bus is free. True on a completed attempt.
  bool update(uint32_t now) {
    if (!converting) {
      if (attempted && now - lastAttemptMs < attemptIntervalMs) return false;
      attempted = true;
      lastAttemptMs = now;
      // An absent or failing sensor should only occasionally use the shared bus.
      attemptIntervalMs = RETRY_INTERVAL_MS;
      Wire.beginTransmission(ADDRESS);
      Wire.write(uint8_t{0x24});
      Wire.write(uint8_t{0x00}); // High repeatability, no clock stretching.
      if (Wire.endTransmission() != 0) {
        latest = {};
        return true;
      }
      conversionStartedMs = millis();
      converting = true;
      return false;
    }

    if (now - conversionStartedMs < CONVERSION_MS) return false;
    converting = false;
    latest = {};
    uint8_t bytes[6];
    if (Wire.requestFrom(ADDRESS, sizeof(bytes)) != sizeof(bytes)) return true;
    for (uint8_t &byte : bytes) byte = static_cast<uint8_t>(Wire.read());
    if (crc(bytes) != bytes[2] || crc(bytes + 3) != bytes[5]) return true;

    const uint16_t rawTemp = (uint16_t(bytes[0]) << 8) | bytes[1];
    const uint16_t rawHumidity = (uint16_t(bytes[3]) << 8) | bytes[4];
    latest = {-45.0 + 175.0 * rawTemp / 65535.0,
              100.0 * rawHumidity / 65535.0};
    lastReadingMs = millis();
    attemptIntervalMs = SAMPLE_INTERVAL_MS;
    return true;
  }

 private:
  static constexpr uint8_t ADDRESS = 0x44;
  static constexpr uint32_t SAMPLE_INTERVAL_MS = 1000;
  static constexpr uint32_t RETRY_INTERVAL_MS = 5000;
  static constexpr uint32_t CONVERSION_MS = 20;
  static constexpr uint32_t MAX_READING_AGE_MS = 2500;

  static uint8_t crc(const uint8_t *word) {
    uint8_t value = 0xFF;
    for (uint8_t index = 0; index < 2; ++index) {
      value ^= word[index];
      for (uint8_t bit = 0; bit < 8; ++bit) {
        value = (value & 0x80) ? (value << 1) ^ 0x31 : value << 1;
      }
    }
    return value;
  }

  Reading latest;
  uint32_t lastReadingMs = 0;
  uint32_t lastAttemptMs = 0;
  uint32_t attemptIntervalMs = SAMPLE_INTERVAL_MS;
  uint32_t conversionStartedMs = 0;
  bool attempted = false;
  bool converting = false;
};
