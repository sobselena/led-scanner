#pragma once
#include "Ads.h"

constexpr uint8_t LED_PIN = 23;

bool readLight(float &millivolts) {
  float signal, reference;
  if (!readVolts(0, signal) || !readVolts(1, reference)) return false;
  millivolts = 1000.0f * (signal - reference);
  return true;
}

// Сначала фон, затем сигнал при одной короткой вспышке.
bool measureFlash(float &dark, float &lit) {
  digitalWrite(LED_PIN, LOW);
  delay(30);
  if (!readLight(dark)) return false;
  digitalWrite(LED_PIN, HIGH);
  delay(80);
  bool ok = readLight(lit);
  digitalWrite(LED_PIN, LOW);
  return ok;
}
