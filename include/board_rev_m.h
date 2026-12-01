#pragma once

#include <Arduino.h>
#include <Wire.h>

namespace RevM {
// Photoreactor Mk4 Rev.M assembly guide, W05–W21.
constexpr uint8_t I2C_SDA = 4;
constexpr uint8_t I2C_SCL = 5;
constexpr uint8_t MAX31855_CLK = 15;
constexpr uint8_t MAX31855_DO = 16;
constexpr uint8_t MAX31855_CS = 17;
constexpr uint8_t ENCODER_CLK = 6;
constexpr uint8_t ENCODER_DT = 7;
constexpr uint8_t ENCODER_SW = 18;
constexpr uint8_t TFT_DC = 8;
constexpr uint8_t TFT_RST = 9;
constexpr uint8_t TFT_MOSI = 11;
constexpr uint8_t TFT_SCK = 12;
constexpr uint8_t PELTIER_RPWM = 1;
constexpr uint8_t PELTIER_EN = 2;
constexpr uint8_t FAN_PWM = 14;
constexpr uint8_t FAN_TACH = 10;
constexpr uint8_t PCA9685_OE = 13;

inline void configureOutputs() {
  pinMode(PELTIER_EN, OUTPUT);
  digitalWrite(PELTIER_EN, LOW);
  pinMode(PELTIER_RPWM, OUTPUT);
  digitalWrite(PELTIER_RPWM, LOW);
  pinMode(PCA9685_OE, OUTPUT);
  digitalWrite(PCA9685_OE, HIGH);

  // Q1 off leaves the open-collector PWM input high for full fan speed.
  pinMode(FAN_PWM, OUTPUT);
  digitalWrite(FAN_PWM, LOW);
  // W44 supplies the external 3.3 V tach pull-up.
  pinMode(FAN_TACH, INPUT);

  // Keep the TFT in reset until hardware SPI is ready.
  pinMode(TFT_RST, OUTPUT);
  digitalWrite(TFT_RST, LOW);
  pinMode(TFT_DC, INPUT);
  pinMode(TFT_MOSI, INPUT);
  pinMode(TFT_SCK, INPUT);
}

inline bool beginI2c() {
  Wire.setTimeOut(10);
  return Wire.begin(I2C_SDA, I2C_SCL, 100000);
}
} // namespace RevM
