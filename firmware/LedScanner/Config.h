#pragma once
#include <stdint.h>

namespace Hardware {
// Прослежено по проводам схемы ревизии 5, а не по порядку выводов.
constexpr uint8_t SDA_PIN = 21, SCL_PIN = 22;
constexpr uint8_t STEP_PIN = 25, DIR_PIN = 26, ENABLE_PIN = 27;
constexpr uint8_t LED_PIN = 23, START_PIN = 32;
constexpr uint8_t ADC_ADDRESS = 0x48; // ADDR соединён с GND.
constexpr uint8_t OLED_ADDRESS = 0x3C; // Автопроверка также 0x3D.
constexpr int OLED_WIDTH = 128, OLED_HEIGHT = 64;
constexpr char AP_NAME[] = "LED-Scanner";
constexpr char AP_PASSWORD[] = "ledscanner";
constexpr uint32_t I2C_HZ = 100000;
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t OLED_RETRY_MS = 250;
constexpr uint32_t SETTLE_MS = 35;
constexpr uint32_t LED_WARMUP_MS = 35;
constexpr uint32_t SCAN_TIMEOUT_MS = 120000;
constexpr float MOVE_SPEED = 600.0f; // Микрошагов в секунду.
constexpr float START_SPEED = 100.0f;
constexpr float ACCELERATION = 900.0f;
constexpr uint8_t FILTER_SAMPLES = 7;
constexpr float MIN_SIGNAL_V = 0.002f;
}
