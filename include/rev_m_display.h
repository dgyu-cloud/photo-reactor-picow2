#pragma once

#include <Adafruit_ST7789.h>
#include <SPI.h>
#include "board_rev_m.h"

class RevMDisplay : public Adafruit_ST7789 {
 public:
  // Rev.M dedicates this SPI bus to the TFT. CS is held low at the module.
  RevMDisplay() : Adafruit_ST7789(&SPI, -1, RevM::TFT_DC, RevM::TFT_RST) {}

  bool initPanel(uint8_t mode = SPI_MODE3) {
    digitalWrite(RevM::TFT_RST, LOW);
    if (!SPI.begin(RevM::TFT_SCK, -1, RevM::TFT_MOSI, -1)) return false;
    // Set the clock idle level before the library releases reset. With CS
    // permanently low, a clock transition after reset can be seen as data.
    SPI.beginTransaction(SPISettings(CLOCK_HZ, MSBFIRST, mode));
    SPI.endTransaction();
    init(240, 320, mode);
    setRotation(1);
    setTextWrap(false);
    fillScreen(ST77XX_BLACK);
    return true;
  }

  // The library's init() calls begin() before sending panel commands.
  void begin(uint32_t frequency = 0) override {
    Adafruit_ST7789::begin(frequency ? frequency : CLOCK_HZ);
  }

 private:
  static constexpr uint32_t CLOCK_HZ = 4000000;
};
