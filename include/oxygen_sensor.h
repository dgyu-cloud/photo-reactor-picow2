#pragma once

#include <Arduino.h>
#include <Wire.h>

// SEN0322 protocol reference:
// https://github.com/DFRobot/DFRobot_OxygenSensor
// Split the documented 50/100 ms register waits across loop() calls.
// No calibration writes: use the sensor's stored calibration coefficient.
class OxygenSensor {
 public:
  double percent = NAN;
  const char* status = "starting";
  uint8_t address = 0;

  double reading(uint32_t now) const {
    constexpr uint32_t MAX_READING_AGE_MS = 2500;
    return now - lastReadingMs <= MAX_READING_AGE_MS ? percent : NAN;
  }

  // True when a new measurement or error should be reported.
  bool update(uint32_t now) {
    if (now - phaseStarted < waitMs) return false;
    if (phase == 0) {
      // Probe using the calibration register that this measurement needs.
      if (!address) {
        // On Rev.M, PCA9685 responds to ALLCALL 0x70 at power-up.
        for (uint8_t candidate : {0x73, 0x72, 0x71}) {
          if (selectRegister(candidate, 0x0A)) {
            address = candidate;
            break;
          }
        }
        if (!address) return fail(now, "not connected");
      } else if (!selectRegister(address, 0x0A)) {
        return fail(now, "I2C write failed");
      }
      phase = 1;
      phaseStarted = millis();
      waitMs = 50;
      return false;
    }

    uint8_t bytes[3];
    const size_t count = phase == 1 ? 2 : 3;
    if (Wire.requestFrom(address, count) != count) {
      return fail(now, "I2C read failed");
    }
    for (size_t index = 0; index < count; ++index) bytes[index] = Wire.read();

    if (phase == 1) {
      const uint16_t rawKey = bytes[0] | (uint16_t(bytes[1]) << 8);
      coefficient = rawKey ? rawKey / 1000.0 : 20.9 / 120.0;
      if (!selectRegister(address, 0x03)) return fail(now, "I2C write failed");
      phase = 2;
      phaseStarted = millis();
      waitMs = 100;
      return false;
    }

    const double value = coefficient *
        (bytes[0] + bytes[1] / 10.0 + bytes[2] / 100.0);
    if (!isfinite(value) || value < 0 || value > 25.0) {
      return fail(now, "out of range");
    }
    percent = value;
    lastReadingMs = now;
    status = "ok";
    phase = 0;
    // 150 ms register waits + 850 ms idle = approximately 1 s per sample.
    phaseStarted = now;
    waitMs = 850;
    return true;
  }

 private:
  uint8_t phase = 0;
  uint32_t phaseStarted = 0;
  uint32_t waitMs = 0;
  uint32_t lastReadingMs = 0;
  double coefficient = 0;

  bool selectRegister(uint8_t addr, uint8_t reg) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    return Wire.endTransmission() == 0;
  }

  bool fail(uint32_t now, const char* reason) {
    percent = NAN;
    status = reason;
    address = 0;
    phase = 0;
    phaseStarted = now;
    waitMs = 1000;
    return true;
  }
};
