// Лист 10. Каждый START выдаёт до 64 микроимпульсов вперёд, без автовозврата.
// Для SH1106G 128×64 установите 1, для SSD1306 128×64 оставьте 0.
#ifndef USE_SH1106
#define USE_SH1106 0
#endif
#include "Screen.h"
#include "Light.h"
#include "Motor.h"

constexpr uint8_t START_PIN = 32;
bool armed = false;
bool screenReady;
bool lastStartLevel;
uint32_t changedAt;

void scan() {
  if (!screenReady) {
    Serial.println("OLED ERROR: check wiring and controller, then reset ESP32.");
    return;
  }
  if (!enableMotor(true)) return;

  const char *error = nullptr;
  for (int position = 0; position <= 64; position += 16) {
    if (!homeClear() || (position > 0 && !move16())) {
      error = "HOME STOP";
      break;
    }
    float dark, lit;
    if (!measureFlash(dark, lit)) {
      error = "ADS ERROR";
      break;
    }
    if (!homeClear()) {
      error = "HOME STOP";
      break;
    }
    float delta = lit - dark;
    Serial.printf("POS=%d  DELTA=%.2f mV\n", position, delta);
    screen.clearDisplay();
    screen.setCursor(0, 4);
    screen.printf("POS %d\nDELTA %.2f mV", position, delta);
    screen.display();
  }
  digitalWrite(EN_PIN, HIGH);
  digitalWrite(LED_PIN, LOW);
  if (error) {
    screen.clearDisplay();
    screen.setCursor(0, 4);
    screen.print(error);
    screen.display();
    Serial.println(error);
  } else {
    Serial.println("DONE (no automatic return)");
  }
}

void setup() {
  beginMotor();
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(START_PIN, INPUT_PULLUP);
  Serial.begin(115200);
  beginBus();
  screenReady = beginScreen();
  if (screenReady) {
    screen.clearDisplay();
    screen.setCursor(0, 4);
    screen.println("Press START");
    screen.display();
  }
  Serial.println("Release START and HOME, then press START.");
  lastStartLevel = digitalRead(START_PIN);
  changedAt = millis();
}

void loop() {
  bool level = digitalRead(START_PIN);
  uint32_t now = millis();
  if (level != lastStartLevel) {
    lastStartLevel = level;
    changedAt = now;
  }
  if (digitalRead(HOME_PIN) == LOW) {
    armed = false;
  } else if (now - changedAt >= 30) {
    if (level == HIGH) {
      armed = true;
    } else if (armed) {
      armed = false;
      scan();
    }
  }
  delay(1);
}
