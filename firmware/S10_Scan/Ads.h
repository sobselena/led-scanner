#pragma once
#include <Wire.h>

// ADS1115: ADDR к GND, SDA на GPIO21, SCL на GPIO22.
constexpr uint8_t ADS_ADDRESS = 0x48;

void beginBus() {
  if (!Wire.begin(21, 22, 100000)) {
    Serial.println("I2C INIT ERROR");
    while (true) delay(1000);
  }
  Wire.setTimeOut(25);
}

bool readAdsRegister(uint8_t reg, uint16_t &value) {
  Wire.beginTransmission(ADS_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(ADS_ADDRESS, uint8_t(2)) != 2) {
    Serial.println("ADS READ ERROR (0x48)");
    return false;
  }
  value = uint16_t(Wire.read()) << 8;
  value |= Wire.read();
  return true;
}

bool readVolts(uint8_t channel, float &volts) {
  // Single-shot, AINx относительно GND, ±4.096 В, 128 отсчётов/с.
  const uint16_t config = 0xC383 | (uint16_t(channel) << 12);
  Wire.beginTransmission(ADS_ADDRESS);
  Wire.write(uint8_t(1));
  Wire.write(uint8_t(config >> 8));
  Wire.write(uint8_t(config));
  const uint8_t error = Wire.endTransmission();
  if (error) {
    Serial.printf("ADS MISSING / I2C ERROR at 0x48 (code %u)\n", error);
    return false;
  }
  const uint32_t started = millis();
  do {
    delay(2);
    uint16_t status;
    if (!readAdsRegister(1, status)) return false;
    if (status & 0x8000) {
      uint16_t raw;
      if (!readAdsRegister(0, raw)) return false;
      volts = int16_t(raw) * 0.000125f;
      return true;
    }
  } while (millis() - started < 60);
  Serial.println("ADS CONVERSION TIMEOUT");
  return false;
}
