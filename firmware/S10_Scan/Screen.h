#pragma once
#include <Wire.h>
#if USE_SH1106
#include <Adafruit_SH110X.h>
Adafruit_SH1106G screen(128, 64, &Wire, -1, 100000, 100000);
#else
#include <Adafruit_SSD1306.h>
Adafruit_SSD1306 screen(128, 64, &Wire, -1, 100000, 100000);
#endif

bool responds(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

bool beginScreen() {
  uint8_t address = 0x3C;
  if (!responds(address)) address = 0x3D;
  if (!responds(address)) {
    Serial.println("OLED MISSING (0x3C/0x3D)");
    return false;
  }
#if USE_SH1106
  bool ready = screen.begin(address, false);
#else
  bool ready = screen.begin(SSD1306_SWITCHCAPVCC, address, false, false);
#endif
  if (!ready) {
    Serial.println("OLED INIT ERROR");
    return false;
  }
  Serial.printf("OLED at 0x%02X\n", address);
  screen.setTextColor(1);
  screen.setTextSize(1);
  return true;
}
