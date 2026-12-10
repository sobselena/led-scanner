#pragma once
#include <Arduino.h>

constexpr uint8_t EN_PIN = 27, STEP_PIN = 25, DIR_PIN = 26, HOME_PIN = 33;

void beginMotor() {
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);  // A4988: HIGH отключает силовые выходы.
  pinMode(STEP_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(DIR_PIN, LOW);
  pinMode(HOME_PIN, INPUT_PULLUP);
}

bool homeClear() {
  if (digitalRead(HOME_PIN) == HIGH) return true;
  digitalWrite(EN_PIN, HIGH);
  Serial.println("HOME STOP");
  return false;
}

bool enableMotor(bool forward) {
  if (!homeClear()) return false;
  digitalWrite(DIR_PIN, forward ? HIGH : LOW);
  digitalWrite(EN_PIN, LOW);
  delay(2);
  return true;
}

bool move16() {
  for (int i = 0; i < 16; ++i) {
    if (!homeClear()) return false;
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(4);
    digitalWrite(STEP_PIN, LOW);
    delay(4);
  }
  return homeClear();
}
