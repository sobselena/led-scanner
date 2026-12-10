/*
 * Сканер диаграммы направленности LED — схема, ревизия 5.
 * Плата: ESP32 Dev Module (классический ESP32 DevKit V1).
 * Откройте этот файл в Arduino IDE. Вся папка является одним скетчем.
 * Инструкция, калибровка и назначение выводов: README_RU.md.
 */
#include "Scanner.h"

void setup() { scannerSetup(); }
void loop() { scannerLoop(); }
