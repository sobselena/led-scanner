#include "Scanner.h"
#include "Config.h"
#include "Analysis.h"
#include "WebPage.h"
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <atomic>
#include <ctype.h>
#include <stdlib.h>
#include <new>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

using namespace Hardware;
using namespace LedAnalysis;
namespace {
struct Settings {
  uint32_t version = 3;
  float stepsPerDegree = 3200.0f / 360.0f; // 200 шагов/оборот, 1/16, прямая передача.
  float homeAngle = -90.0f;
  int32_t homeDirection = -1;
  int32_t invertDirection = 0;
  int32_t signalSign = 1;
  int32_t scanStep = 1;
};
struct Status {
  bool busy = false, homed = false, adc = false, oled = false, storage = false;
  float angle = 0;
  uint16_t done = 0, total = 0;
  uint32_t startedMs = 0, durationMs = 0, revision = 0;
  uint8_t slot = 0;
  char phase[24] = "initializing";
  char message[192] = "";
};
enum class Action : uint8_t { Scan, Home, Settings };
struct Command {
  Action action = Action::Scan;
  uint8_t slot = 0, step = 1;
  char label[48] = "LED A";
  Settings settings;
};
WebServer server(80);
Preferences preferences;
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1, I2C_HZ, I2C_HZ);
SemaphoreHandle_t stateMutex;
QueueHandle_t commands;
Settings settings;
Status status;
Dataset results[2], work;
bool hasResult[2] = {false, false};
std::atomic<bool> stopRequested{false};
bool storageReady = false, oledReady = false, positionKnown = false;
uint8_t oledAddress = OLED_ADDRESS;
uint32_t lastOledCheck = 0;
long positionSteps = 0;
uint32_t operationStart = 0, operationLimit = SCAN_TIMEOUT_MS, nextRunId = 1;
const char *operationError = nullptr;
bool buttonRaw = false, buttonStable = false;
uint32_t buttonChangedAt = 0;

struct Lock {
  Lock() { xSemaphoreTake(stateMutex, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(stateMutex); }
};
bool validSettings(const Settings &s) {
  return s.version == 3 && isfinite(s.stepsPerDegree) && s.stepsPerDegree >= 1 &&
    s.stepsPerDegree <= 100 && isfinite(s.homeAngle) && s.homeAngle >= -100 &&
    s.homeAngle <= 100 && (s.homeDirection == -1 || s.homeDirection == 1) &&
    (s.invertDirection == 0 || s.invertDirection == 1) &&
    (s.signalSign == -1 || s.signalSign == 1) &&
    (s.scanStep == 1 || s.scanStep == 2 || s.scanStep == 5);
}
bool validDataset(const Dataset &d) {
  if (d.magic != DATA_MAGIC || (d.step != 1 && d.step != 2 && d.step != 5) ||
      d.count != 180/d.step+1 || d.label[47] != 0 ||
      !isfinite(d.stepsPerDegree) || d.stepsPerDegree < 1 || d.stepsPerDegree > 100 ||
      !isfinite(d.homeAngle) || fabsf(d.homeAngle) > 100 ||
      (d.signalSign != 1 && d.signalSign != -1)) return false;
  for (unsigned i=0; i<d.count; ++i) {
    const Point &p = d.points[i];
    if (!isfinite(p.angle) || !isfinite(p.dark) || !isfinite(p.light) ||
        !isfinite(p.signal) || !isfinite(p.noise) || p.noise < 0 ||
        fabsf(p.angle - (-90.0f+i*d.step)) > 0.51f/d.stepsPerDegree ||
        (i && p.angle <= d.points[i-1].angle)) return false;
  }
  return true;
}
void phase(const char *name, const char *message = "") {
  Lock lock;
  snprintf(status.phase, sizeof(status.phase), "%s", name);
  snprintf(status.message, sizeof(status.message), "%s", message);
}
void publishPosition() {
  Lock lock;
  status.angle = positionSteps / settings.stepsPerDegree;
  status.homed = positionKnown;
}
bool buttonPressed() {
  const bool raw = digitalRead(START_PIN) == LOW;
  const uint32_t now = millis();
  if (raw != buttonRaw) { buttonRaw = raw; buttonChangedAt = now; }
  if (now-buttonChangedAt >= 30 && raw != buttonStable) {
    buttonStable = raw;
    return raw;
  }
  return false;
}
bool running() {
  if (buttonPressed()) stopRequested.store(true);
  if (stopRequested.load()) { operationError = "Остановлено пользователем. Перед новым запуском выставьте механизм на -90 градусов."; return false; }
  if (millis()-operationStart > operationLimit) {
    operationError = "Превышено время операции. Проверьте механику и параметры.";
    return false;
  }
  return true;
}
bool pauseMs(uint32_t duration) {
  const uint32_t start = millis();
  while (millis()-start < duration) {
    if (!running()) return false;
    vTaskDelay(1);
  }
  return running();
}
bool fail(const char *message) { operationError = message; return false; }
void outputsOff() {
  digitalWrite(LED_PIN, LOW);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(ENABLE_PIN, HIGH);
  positionKnown = false;
  publishPosition();
}
bool ping(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}
void wakeDisplay() {
  // Match SSD1306_SWITCHCAPVCC used by begin(). Repeating these commands
  // keeps the panel enabled without clearing its RAM or blanking each frame.
  display.ssd1306_command(SSD1306_CHARGEPUMP);
  display.ssd1306_command(0x14);
  display.ssd1306_command(SSD1306_DISPLAYALLON_RESUME);
  display.ssd1306_command(SSD1306_NORMALDISPLAY);
  display.ssd1306_command(SSD1306_DISPLAYON);
}
// Called during setup and by the worker while idle, before an operation,
// and between completed measurement points.
// Keep OLED probes and initialization out of stepping and ADC measurements.
// A powered/reset OLED can still ACK after losing its display configuration.
void checkDisplayConnection(bool forceInit = false) {
  lastOledCheck = millis();
  if (!forceInit && oledReady && ping(oledAddress)) {
    wakeDisplay();
    return;
  }
  const bool wasReady = oledReady;
  oledReady = false;
  const uint8_t addresses[] = {OLED_ADDRESS, 0x3D};
  for (uint8_t address : addresses) {
    if (ping(address) && display.begin(SSD1306_SWITCHCAPVCC, address, false, false) && ping(address)) {
      oledAddress = address;
      oledReady = true;
      wakeDisplay();
      Serial.printf("OLED connected at 0x%02X\n", unsigned(address));
      break;
    }
  }
  { Lock lock; status.oled = oledReady; }
  if (wasReady && !oledReady) Serial.println("OLED disconnected; retrying while idle.");
}
bool writeRegister(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(ADC_ADDRESS);
  Wire.write(reg); Wire.write(uint8_t(value >> 8)); Wire.write(uint8_t(value));
  return Wire.endTransmission() == 0;
}
bool readRegister(uint8_t reg, uint16_t &value) {
  Wire.beginTransmission(ADC_ADDRESS); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ADC_ADDRESS, uint8_t(2)) != 2) return false;
  value = uint16_t(Wire.read()) << 8;
  value |= Wire.read();
  return true;
}
// Однократное преобразование, 128 SPS, comparator выключен. A0-A1: ±2.048 V.
// Отдельные измерения A0/GND и A1/GND: ±4.096 V для контроля насыщения тракта.
bool conversion(uint8_t mux, float &volts) {
  const uint16_t pga = mux == 0 ? 0x0400 : 0x0200;
  const uint16_t config = 0x8183 | (uint16_t(mux) << 12) | pga;
  if (!writeRegister(1, config)) return fail("ADS1115 не отвечает при запуске преобразования.");
  const uint32_t start = millis();
  while (true) {
    if (!pauseMs(2)) return false;
    uint16_t reg;
    if (!readRegister(1, reg)) return fail("Ошибка чтения ADS1115. Проверьте I2C.");
    if (reg & 0x8000) break;
    if (millis()-start > 35) return fail("ADS1115: тайм-аут преобразования.");
  }
  uint16_t raw;
  if (!readRegister(0, raw)) return fail("Не удалось получить отсчёт ADS1115.");
  const int16_t value = int16_t(raw);
  if (mux == 0 && (value > 32000 || value < -32000))
    return fail("Перегрузка ADS1115. Уменьшите усиление или световой поток.");
  volts = value * (mux == 0 ? 0.0000625f : 0.000125f);
  return true;
}
bool filtered(float &mean, float &uncertainty) {
  float values[FILTER_SAMPLES], sum=0, sum2=0;
  for (unsigned i=0; i<FILTER_SAMPLES; ++i) {
    if (!conversion(0, values[i])) return false;
    sum += values[i]; sum2 += values[i]*values[i];
  }
  for (unsigned i=1; i<FILTER_SAMPLES; ++i) {
    const float v=values[i]; int j=int(i)-1;
    while (j>=0 && values[j]>v) { values[j+1]=values[j]; --j; }
    values[j+1]=v;
  }
  mean=(sum-values[0]-values[FILTER_SAMPLES-1])/(FILTER_SAMPLES-2);
  const float variance=fmaxf(0, (sum2-sum*sum/FILTER_SAMPLES)/(FILTER_SAMPLES-1));
  uncertainty=sqrtf(variance/(FILTER_SAMPLES-2));
  return true;
}
bool checkAnalogRails() {
  float output, reference;
  if (!conversion(4, output) || !conversion(5, reference)) return false;
  if (reference < 1.3f || reference > 2.0f)
    return fail("A1: неверное опорное напряжение. Ожидается около 1.65 В.");
  if (output < 0.03f || output > 3.27f)
    return fail("Насыщение MCP6002: A0 у шины питания. Уменьшите свет/усиление.");
  return true;
}
// Все импульсы формирует отдельная задача. HTTP не блокирует движение.
bool moveSteps(long target, float speed) {
  const long startPosition = positionSteps;
  const int direction = target >= positionSteps ? 1 : -1;
  digitalWrite(DIR_PIN, ((direction > 0) != bool(settings.invertDirection)) ? HIGH : LOW);
  if (!pauseMs(2)) return false;
  uint32_t lastStep = micros();
  while (true) {
    if (!running()) return false;
    if (positionSteps == target) break;
    const long travelled = labs(positionSteps-startPosition);
    const long remaining = labs(target-positionSteps);
    const float ramp = sqrtf(START_SPEED*START_SPEED + 2*ACCELERATION*float(min(travelled,remaining)));
    const uint32_t interval = uint32_t(1000000.0f/fminf(speed,ramp));
    if (uint32_t(micros()-lastStep) >= interval) {
      digitalWrite(STEP_PIN, HIGH);
      delayMicroseconds(3); // A4988 требует не менее 1 мкс.
      digitalWrite(STEP_PIN, LOW);
      lastStep = micros();
      positionSteps += direction;
      if (labs(positionSteps-startPosition) % 64 == 0) publishPosition();
    }
    vTaskDelay(1);
  }
  publishPosition();
  return true;
}
bool moveAngle(float angle) {
  if (!positionKnown) return fail("Положение неизвестно: выставьте механизм на -90 градусов.");
  if (angle < -90 || angle > 90) return fail("Угол за пределами диапазона сканирования.");
  return moveSteps(angleToSteps(angle,settings.stepsPerDegree), MOVE_SPEED);
}
void setManualStart() {
  // The user places the mechanism at -90 degrees. No switch or motion is used.
  digitalWrite(LED_PIN, LOW);
  digitalWrite(ENABLE_PIN, LOW);
  positionSteps=angleToSteps(-90.0f,settings.stepsPerDegree);
  positionKnown=true;
  publishPosition();
}
void paintDisplay() {
  if (!oledReady) return;
  Status s;
  { Lock lock; s=status; }
  display.clearDisplay(); display.setTextSize(1); display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0); display.println("LED SCANNER  /  REV5");
  display.setCursor(0,13); display.println(s.phase);
  display.setCursor(0,25); display.print("Angle: ");
  if (s.homed) display.print(s.angle,1); else display.print("Set -90 deg");
  display.setCursor(0,37); display.print(s.done); display.print('/'); display.print(s.total);
  display.print("  LED "); display.print(s.slot ? 'B' : 'A');
  display.setCursor(0,49); display.print("192.168.4.1");
  display.display();
}
bool scan(const Command &command) {
  if (!ping(ADC_ADDRESS)) {
    { Lock lock; status.adc=false; }
    return fail("ADS1115 отсутствует по адресу 0x48.");
  }
  { Lock lock; status.adc=true; }
  work=Dataset{};
  work.step=command.step;
  work.stepsPerDegree=settings.stepsPerDegree;
  work.homeAngle=-90.0f;
  work.signalSign=settings.signalSign;
  snprintf(work.label,sizeof(work.label),"%s",command.label);
  work.runId=nextRunId++;
  // Preserve the tracked position between successful scans; after STOP/reset
  // the user must place the mechanism at -90 degrees before starting again.
  if (!positionKnown) setManualStart();
  digitalWrite(ENABLE_PIN,LOW);
  phase("moving");
  if (!moveAngle(-90)) return false;
  const unsigned total=180/command.step+1;
  for (unsigned i=0; i<total; ++i) {
    digitalWrite(LED_PIN,LOW);
    phase("moving");
    if (!moveAngle(-90+int(i)*command.step) || !pauseMs(SETTLE_MS)) return false;
    Point p{};
    p.angle=positionSteps/settings.stepsPerDegree;
    float darkNoise, lightNoise;
    phase("dark");
    if (!checkAnalogRails() || !filtered(p.dark,darkNoise)) return false;
    digitalWrite(LED_PIN,HIGH);
    phase("measuring");
    if (!pauseMs(LED_WARMUP_MS) || !filtered(p.light,lightNoise) || !checkAnalogRails()) return false;
    digitalWrite(LED_PIN,LOW);
    p.signal=settings.signalSign*(p.light-p.dark);
    p.noise=sqrtf(darkNoise*darkNoise+lightNoise*lightNoise);
    work.points[work.count++]=p;
    {
      Lock lock; status.done=work.count;
      status.durationMs=millis()-operationStart;
    }
    if (millis()-lastOledCheck>=OLED_RETRY_MS) {
      checkDisplayConnection();
      paintDisplay();
    } else if (i%3==0) paintDisplay();
  }
  phase("returning");
  if (!moveAngle(0)) return false;
  work.durationMs=millis()-operationStart;
  const Metrics metrics=analyze(work,MIN_SIGNAL_V);
  // Публикуем только завершённый цикл. При STOP прежние A/B остаются доступны.
  {
    Lock lock; results[command.slot]=work; hasResult[command.slot]=true;
    status.revision++;
  }
  const bool saved=storageReady && preferences.putBytes(command.slot ? "resultB" : "resultA",&work,sizeof(work))==sizeof(work);
  if (!saved) phase("done","Измерение готово, но запись во flash не удалась. Скачайте CSV до отключения питания.");
  else if (!metrics.valid) phase("done","Сигнал ниже порога шума. Проверьте LED, знак сигнала, расстояние и усиление.");
  else if (!metrics.leftFound || !metrics.rightFound) phase("done","Не найдено одно из пересечений 50%: пучок выходит за диапазон либо максимум на краю.");
  else phase("done");
  return true;
}
void execute(const Command &command) {
  if (command.action != Action::Settings) {
    checkDisplayConnection(true);
    paintDisplay();
  }
  operationStart=millis(); operationLimit=SCAN_TIMEOUT_MS; operationError=nullptr;
  {
    Lock lock; status.startedMs=operationStart; status.durationMs=0;
    status.slot=command.slot; status.done=0;
    status.total=command.action==Action::Scan ? 180/command.step+1 : 0;
  }
  bool ok=false;
  if (command.action==Action::Settings) {
    outputsOff();
    const bool saved=storageReady && preferences.putBytes("settings",&command.settings,sizeof(Settings))==sizeof(Settings);
    { Lock lock; settings=command.settings; }
    phase("idle",saved ? "Настройки сохранены. Перед запуском выставьте механизм на -90 градусов." : "Настройки применены до перезагрузки. Перед запуском выставьте -90 градусов.");
    ok=true;
  } else if (command.action==Action::Home) {
    setManualStart();
    ok=true;
    phase("ready","Текущая позиция принята за -90 градусов. Концевик не используется.");
  } else ok=scan(command);
  digitalWrite(LED_PIN,LOW);
  if (!ok) {
    outputsOff();
    phase(stopRequested.load() ? "stopped" : "error",operationError ? operationError : "Неизвестная ошибка.");
    Serial.println(operationError ? operationError : "Error");
  }
  { Lock lock; status.durationMs=millis()-operationStart; status.busy=false; }
  paintDisplay();
}
bool enqueue(Command &command) {
  Lock lock;
  if (status.busy) return false;
  stopRequested.store(false);
  status.busy=true;
  status.startedMs=millis();
  if (xQueueSend(commands,&command,0)!=pdTRUE) { status.busy=false; return false; }
  return true;
}
void worker(void *) {
  uint32_t lastDisplay=0;
  for (;;) {
    Command command;
    if (xQueueReceive(commands,&command,0)==pdTRUE) execute(command);
    else if (stopRequested.exchange(false)) {
      outputsOff(); phase("stopped","Драйвер отключён. Перед запуском выставьте механизм на -90 градусов.");
    } else if (buttonPressed()) {
      { Lock lock; command.step=settings.scanStep; }
      enqueue(command);
    }
    bool idle;
    { Lock lock; idle=!status.busy; }
    if (idle && millis()-lastOledCheck>=OLED_RETRY_MS) {
      checkDisplayConnection();
      paintDisplay();
      lastDisplay=millis();
    }
    if (millis()-lastDisplay>700) { paintDisplay(); lastDisplay=millis(); }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}
String quote(const char *value) {
  String out="\"";
  for (const unsigned char *p=(const unsigned char*)value; *p; ++p) {
    if (*p=='"' || *p=='\\') { out+='\\'; out+=char(*p); }
    else if (*p<32) { char buffer[7]; snprintf(buffer,sizeof(buffer),"\\u%04x",*p); out+=buffer; }
    else out+=char(*p);
  }
  return out+'"';
}
String number(float value, unsigned decimals=6) { return isfinite(value) ? String(value,decimals) : String("null"); }
void json(int code, const String &body) {
  server.sendHeader("Cache-Control","no-store");
  server.send(code,"application/json; charset=utf-8",body);
}
void apiError(int code,const char *message) { json(code,"{\"error\":"+quote(message)+"}"); }
void statusApi() {
  Status s; bool a,b;
  { Lock lock; s=status; a=hasResult[0]; b=hasResult[1]; }
  String out; out.reserve(800);
  out="{\"phase\":"+quote(s.phase)+",\"message\":"+quote(s.message);
  out+=",\"busy\":"+String(s.busy?"true":"false")+",\"homed\":"+String(s.homed?"true":"false");
  out+=",\"adc\":"+String(s.adc?"true":"false")+",\"oled\":"+String(s.oled?"true":"false");
  out+=",\"storage\":"+String(s.storage?"true":"false")+",\"angle\":"+number(s.angle,3);
  out+=",\"done\":"+String(s.done)+",\"total\":"+String(s.total)+",\"slot\":"+String(s.slot);
  out+=",\"elapsed\":"+String(s.busy?millis()-s.startedMs:s.durationMs);
  out+=",\"revision\":"+String(s.revision)+",\"hasA\":"+String(a?"true":"false")+",\"hasB\":"+String(b?"true":"false")+"}";
  json(200,out);
}
bool parseNumber(const char *key, float &out) {
  if (!server.hasArg(key)) return false;
  String raw=server.arg(key); char *end=nullptr;
  out=strtof(raw.c_str(),&end);
  return end!=raw.c_str() && *end==0 && isfinite(out);
}
int requestedSlot() {
  const String slot=server.arg("slot");
  if (slot=="A") return 0;
  if (slot=="B") return 1;
  return -1;
}
void startApi() {
  Command command;
  float step;
  const int slot=requestedSlot();
  if (slot<0 || !parseNumber("step",step) || (step!=1 && step!=2 && step!=5)) {
    apiError(400,"Нужны slot=A/B и step=1/2/5."); return;
  }
  command.slot=slot; command.step=uint8_t(step);
  const String label=server.hasArg("label") ? server.arg("label") : String(slot?"LED B":"LED A");
  if (label.length()==0 || label.length()>47) { apiError(400,"Название должно занимать от 1 до 47 байт UTF-8."); return; }
  for (unsigned i=0;i<label.length();++i) if ((unsigned char)label[i]<32) { apiError(400,"Недопустимый символ в названии."); return; }
  label.toCharArray(command.label,sizeof(command.label));
  if (!enqueue(command)) { apiError(409,"Устройство занято."); return; }
  json(202,"{\"ok\":true}");
}
void settingsApi() {
  Settings cfg; { Lock lock; cfg=settings; }
  if (server.method()==HTTP_GET) {
    String out="{\"stepsPerDegree\":"+number(cfg.stepsPerDegree)+",\"homeAngle\":"+number(cfg.homeAngle,3);
    out+=",\"homeDirection\":"+String(cfg.homeDirection)+",\"invertDirection\":"+String(cfg.invertDirection);
    out+=",\"signalSign\":"+String(cfg.signalSign)+",\"scanStep\":"+String(cfg.scanStep)+"}";
    json(200,out); return;
  }
  float direction,invert,sign,step;
  if (!parseNumber("stepsPerDegree",cfg.stepsPerDegree) || !parseNumber("homeAngle",cfg.homeAngle) ||
      !parseNumber("homeDirection",direction) || !parseNumber("invertDirection",invert) ||
      !parseNumber("signalSign",sign) || !parseNumber("scanStep",step) ||
      (direction!=-1 && direction!=1) || (invert!=0 && invert!=1) ||
      (sign!=-1 && sign!=1) || (step!=1 && step!=2 && step!=5)) {
    apiError(400,"Некорректные числовые параметры."); return;
  }
  cfg.homeDirection=int(direction); cfg.invertDirection=int(invert);
  cfg.signalSign=int(sign); cfg.scanStep=int(step);
  if (!validSettings(cfg)) { apiError(400,"Микрошагов/градус: 1..100; угол HOME: -100..100."); return; }
  Command command; command.action=Action::Settings; command.settings=cfg;
  if (!enqueue(command)) { apiError(409,"Дождитесь завершения операции."); return; }
  json(202,"{\"ok\":true}");
}
void datasetApi(bool csv) {
  const int slot=requestedSlot();
  if (slot<0) { apiError(400,"Нужен slot=A или B."); return; }
  // Снимок на куче, без удержания mutex во время HTTP-передачи.
  Dataset *data=new(std::nothrow) Dataset;
  if (!data) { apiError(503,"Недостаточно памяти."); return; }
  bool exists;
  { Lock lock; exists=hasResult[slot]; if (exists) *data=results[slot]; }
  if (!exists) { delete data; apiError(404,"В этом слоте ещё нет измерений."); return; }
  const Metrics m=analyze(*data,MIN_SIGNAL_V);
  String out; out.reserve(data->count*(csv?105:95)+700);
  if (csv) {
    // Числовая таблица без произвольного текста: совместима с импортом браузера.
    out="target_angle_deg,actual_angle_deg,dark_v,light_v,signal_v,normalized,noise_v\r\n";
    for (unsigned i=0;i<data->count;++i) {
      const Point &p=data->points[i];
      out+=String(-90+int(i)*data->step)+','+number(p.angle)+','+number(p.dark)+','+number(p.light)+','+number(p.signal)+',';
      out+=(m.valid?number(normalized(p,m)):String(""));
      out+=','+number(p.noise)+"\r\n";
    }
    server.sendHeader("Content-Disposition",String("attachment; filename=LED_")+(slot?'B':'A')+"_"+String(data->runId)+".csv");
    server.sendHeader("Cache-Control","no-store");
    server.send(200,"text/csv; charset=utf-8",out);
  } else {
    out="{\"label\":"+quote(data->label)+",\"step\":"+String(data->step)+",\"count\":"+String(data->count);
    out+=",\"runId\":"+String(data->runId)+",\"durationMs\":"+String(data->durationMs);
    out+=",\"stepsPerDegree\":"+number(data->stepsPerDegree)+",\"homeAngle\":"+number(data->homeAngle);
    out+=",\"signalSign\":"+String(data->signalSign)+",\"valid\":"+String(m.valid?"true":"false");
    out+=",\"peak\":"+number(m.peak)+",\"peakAngle\":"+(m.valid?number(m.peakAngle):String("null"));
    out+=",\"left50\":"+number(m.left50)+",\"right50\":"+number(m.right50)+",\"fwhm\":"+number(m.fwhm);
    out+=",\"asymmetry\":"+number(m.asymmetry)+",\"noiseThreshold\":"+number(m.noiseThreshold)+",\"points\":[";
    for (unsigned i=0;i<data->count;++i) {
      const Point &p=data->points[i]; if (i) out+=',';
      out+='['+number(p.angle)+','+number(p.dark)+','+number(p.light)+','+number(p.signal)+',';
      out+=(m.valid?number(normalized(p,m)):String("null"));
      out+=','+number(p.noise)+']';
    }
    out+="]}"; json(200,out);
  }
  delete data;
}
void routes() {
  server.on("/",HTTP_GET,[] { server.send_P(200,"text/html; charset=utf-8",WEB_PAGE); });
  server.on("/api/status",HTTP_GET,statusApi);
  server.on("/api/config",HTTP_GET,settingsApi);
  server.on("/api/config",HTTP_POST,settingsApi);
  server.on("/api/scan",HTTP_POST,startApi);
  server.on("/api/home",HTTP_POST,[] {
    Command command; command.action=Action::Home;
    if (!enqueue(command)) apiError(409,"Устройство занято."); else json(202,"{\"ok\":true}");
  });
  server.on("/api/stop",HTTP_POST,[] { stopRequested.store(true); json(202,"{\"ok\":true}"); });
  server.on("/api/data",HTTP_GET,[] { datasetApi(false); });
  server.on("/api/csv",HTTP_GET,[] { datasetApi(true); });
  server.onNotFound([] { apiError(404,"Страница не найдена."); });
  server.begin();
}
}

void scannerSetup() {
  // Уровни заданы до OUTPUT, чтобы при старте не включать LED и силовой драйвер.
  digitalWrite(LED_PIN,LOW); pinMode(LED_PIN,OUTPUT);
  digitalWrite(ENABLE_PIN,HIGH); pinMode(ENABLE_PIN,OUTPUT);
  digitalWrite(STEP_PIN,LOW); pinMode(STEP_PIN,OUTPUT);
  digitalWrite(DIR_PIN,LOW); pinMode(DIR_PIN,OUTPUT);
  pinMode(START_PIN,INPUT_PULLUP);
  Serial.begin(SERIAL_BAUD);
  Serial.println("Endstop disabled; manually place mechanism at -90 degrees before first START.");
  stateMutex=xSemaphoreCreateMutex(); commands=xQueueCreate(1,sizeof(Command));
  if (!stateMutex || !commands) { Serial.println("Cannot allocate task synchronization"); return; }
  Wire.begin(SDA_PIN,SCL_PIN,I2C_HZ); Wire.setTimeOut(25);
  status.adc=ping(ADC_ADDRESS);
  checkDisplayConnection();
  if (!oledReady) Serial.printf("OLED not found; retrying every %lu ms while idle.\n", static_cast<unsigned long>(OLED_RETRY_MS));
  storageReady=preferences.begin("ledscanner",false); status.storage=storageReady;
  if (storageReady) {
    Settings loaded;
    if (preferences.getBytesLength("settings")==sizeof(loaded) &&
        preferences.getBytes("settings",&loaded,sizeof(loaded))==sizeof(loaded) && validSettings(loaded)) settings=loaded;
    for (unsigned i=0;i<2;++i) {
      const char *key=i?"resultB":"resultA";
      if (preferences.getBytesLength(key)==sizeof(Dataset) &&
          preferences.getBytes(key,&results[i],sizeof(Dataset))==sizeof(Dataset) && validDataset(results[i])) {
        hasResult[i]=true; nextRunId=max(nextRunId,results[i].runId+1);
      }
    }
  }
  buttonRaw=buttonStable=digitalRead(START_PIN)==LOW; buttonChangedAt=millis();
  phase("idle",status.adc ? "Концевик отключён. Перед первым запуском выставьте механизм на -90 градусов." : "ADS1115 не найден. Проверьте подключение; перед запуском выставьте -90 градусов.");
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192,168,4,1),IPAddress(192,168,4,1),IPAddress(255,255,255,0));
  if (!WiFi.softAP(AP_NAME,AP_PASSWORD)) Serial.println("WiFi AP failed");
  Serial.printf("\nLED Scanner rev5\nWiFi: %s\nPassword: %s\nhttp://192.168.4.1\n",AP_NAME,AP_PASSWORD);
  paintDisplay();
  if (xTaskCreatePinnedToCore(worker,"scanner",12288,nullptr,2,nullptr,1)!=pdPASS) {
    phase("error","Не удалось создать задачу измерения. Перезагрузите ESP32.");
    status.busy=true;
  }
  routes();
}
void scannerLoop() {
  if (stateMutex && commands) server.handleClient();
  delay(2);
}
