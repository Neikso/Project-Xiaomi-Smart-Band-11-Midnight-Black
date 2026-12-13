#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <RTClib.h>
#include "esp32-hal-cpu.h"

// ---------- Пины ----------
#define LED_PWM_PIN     13
#define VIBRO_PIN       14
#define TOUCH_PIN       27
#define ERROR_PIN       25
#define BATTERY_PIN     34
#define IMU_PIN         35
#define I2C_SDA         21
#define I2C_SCL         22

// ---------- PPG ----------
#define PPG_ADDR               0x22
#define PPG_INTERVAL_MS        20
#define PPG_PEAK               150
#define PPG_VALLEY             100
#define PPG_MIN_BEAT_MS        250
#define PPG_MAX_BEAT_MS        3000
#define BPM_ALERT_THRESHOLD    100

// ---------- IMU ----------
#define IMU_THRESHOLD          3000

// ---------- Ночной режим ----------
#define NIGHT_START  23
#define NIGHT_END    7
#define NIGHT_BRIGHT 25
#define DAY_BRIGHT   255

// ---------- Батарея ----------
#define ADC_REF          3.3f
#define ADC_MAX          4095.0f
#define BAT_DIVIDER      2.0f
const float V_LOW      = 3.30f;
const float V_RECOVER  = 3.50f;
const float V_CRITICAL = 3.10f;
const unsigned long BAT_CHECK_MS = 5000;

// ---------- ШИМ ----------
#define LEDC_FREQ  5000
#define LEDC_BITS  8

// ---------- Объекты ----------
Adafruit_SSD1306 display(128, 64, &Wire, -1);
RTC_DS1307 rtc;
bool rtcOk = false;
bool ppgPresent = false;

// ---------- Состояния ----------
enum ErrState { ERR_NONE = 0, ERR_PPG, ERR_IMU, ERR_TOUCH, ERR_COUNT };
ErrState currentError = ERR_NONE;

enum BatState { BAT_NORMAL, BAT_LOW, BAT_CRITICAL };
BatState batState = BAT_NORMAL;
float lastVoltage = 0.0f;
unsigned long lastBatCheck = 0;

bool screenOn = false;
unsigned long screenOnTime = 0;
const unsigned long SCREEN_TIMEOUT_MS = 5000;

bool userNight = false, forceNight = false, effectiveNight = false;
int lastHour = -1, cachedHour = 22;
unsigned long lastHourRead = 0;
int cpuFreq = 240;
int lastTouch = HIGH, lastErrorBtn = HIGH;
unsigned long lastErrorPress = 0;

unsigned long vibroStart = 0, vibroDur = 0;
bool vibroActive = false;

bool ppgEnabled = true;
uint8_t prevPPG = 0;
unsigned long lastBeatMs = 0, lastPPGRead = 0;
int beatAvg = 0;
bool ppgFailed = false, bpmAlert = false;
unsigned long bpmAlertStart = 0;

int displayPage = 0;
unsigned long lastPageSwitch = 0;

// =====================================================
// PPG
// =====================================================
bool readPPG(uint8_t &v) {
  int n = Wire.requestFrom(PPG_ADDR, 1);
  if (n == 1 && Wire.available()) { v = Wire.read(); return true; }
  return false;
}

bool probePPG() {
  Wire.beginTransmission(PPG_ADDR);
  return Wire.endTransmission() == 0;
}

void updatePPG() {
  if (!ppgEnabled || !ppgPresent || currentError == ERR_PPG) {
    ppgFailed = true; beatAvg = 0; return;
  }
  uint8_t v;
  if (!readPPG(v)) { ppgFailed = true; return; }
  ppgFailed = false;

  if (prevPPG < PPG_VALLEY && v > PPG_PEAK) {
    unsigned long now = millis();
    if (lastBeatMs > 0) {
      unsigned long dt = now - lastBeatMs;
      if (dt > PPG_MIN_BEAT_MS && dt < PPG_MAX_BEAT_MS) {
        int inst = (int)(60000.0f / dt);
        beatAvg = (beatAvg == 0) ? inst : (beatAvg * 3 + inst) / 4;
      }
    }
    lastBeatMs = now;
  }
  prevPPG = v;

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    lastPrint = millis();
    Serial.printf("[PPG] raw=%d avg=%d\n", v, beatAvg);
  }
}

void updateAlert() {
  if (ppgFailed || currentError != ERR_NONE) { bpmAlert = false; return; }
  if (beatAvg > BPM_ALERT_THRESHOLD) {
    if (!bpmAlert) {
      bpmAlert = true;
      bpmAlertStart = millis();
      Serial.printf("[ALERT] HIGH BPM=%d -> vibrate\n", beatAvg);
      startVibrate(200, 255);
    } else if (millis() - bpmAlertStart > 2000) {
      bpmAlertStart = millis();
      startVibrate(100, 200);
    }
  } else {
    bpmAlert = false;
  }
}

// =====================================================
// Батарея
// =====================================================
float readBatteryVoltage() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) { sum += analogRead(BATTERY_PIN); delayMicroseconds(200); }
  return (sum / 16.0f) * (ADC_REF / ADC_MAX) * BAT_DIVIDER;
}

int batPercent(float v) {
  if (v >= 4.15f) return 100;
  if (v >= 3.95f) return 75 + (int)((v - 3.95f) / 0.20f * 25);
  if (v >= 3.75f) return 50 + (int)((v - 3.75f) / 0.20f * 25);
  if (v >= 3.50f) return 25 + (int)((v - 3.50f) / 0.25f * 25);
  if (v >= 3.30f) return 10 + (int)((v - 3.30f) / 0.20f * 15);
  if (v >= 3.10f) return  2 + (int)((v - 3.10f) / 0.20f *  8);
  return 0;
}

void setCpu(int mhz) {
  if (mhz == cpuFreq) return;
  setCpuFrequencyMhz(mhz);
  cpuFreq = mhz;
  Serial.printf("[CPU] freq=%d MHz\n", mhz);
}

void checkBattery() {
  float v = readBatteryVoltage();
  lastVoltage = v;
  Serial.printf("[BAT] V=%.2f state=%d pct=%d%%\n", v, batState, batPercent(v));

  switch (batState) {
    case BAT_NORMAL:
      if (v < V_CRITICAL) batState = BAT_CRITICAL;
      else if (v < V_LOW) {
        batState = BAT_LOW;
        Serial.println("[BAT] NORMAL -> LOW");
        setCpu(80);
        startVibrate(120, 180); delay(140);
        startVibrate(120, 180);
      }
      break;
    case BAT_LOW:
      if (v < V_CRITICAL) batState = BAT_CRITICAL;
      else if (v > V_RECOVER) {
        batState = BAT_NORMAL;
        Serial.println("[BAT] LOW -> NORMAL");
        setCpu(240);
      }
      break;
    case BAT_CRITICAL: break;
  }
}

void shutdown() {
  ledcWrite(LED_PWM_PIN, 0);
  Serial.println("[BAT] CRITICAL -> shutdown");
  for (int i = 0; i < 3; i++) {
    startVibrate(150, 255); delay(170);
  }
  delay(1000);
  Serial.println("[BAT] halt (Wokwi)");
  while (true) delay(1000);
}

// =====================================================
// Режим / яркость
// =====================================================
void applyBrightness(int hour) {
  userNight = (hour >= NIGHT_START || hour < NIGHT_END);
  forceNight = (batState == BAT_LOW);
  effectiveNight = userNight || forceNight;

  int target = !screenOn ? 0 : (effectiveNight ? NIGHT_BRIGHT : DAY_BRIGHT);

  static int lastTarget = -1;
  if (target != lastTarget) {
    lastTarget = target;
    ledcWrite(LED_PWM_PIN, target);
    Serial.printf("[BRIGHT] target=%d screenOn=%d night=%d force=%d\n",
                  target, screenOn, effectiveNight, forceNight);
  }
}

// =====================================================
// Вибрация
// =====================================================
void startVibrate(unsigned long dur, uint8_t intensity) {
  ledcWrite(VIBRO_PIN, intensity);
  vibroStart = millis();
  vibroDur = dur;
  vibroActive = true;
}

void updateVibrate() {
  if (vibroActive && (millis() - vibroStart >= vibroDur)) {
    ledcWrite(VIBRO_PIN, 0);
    vibroActive = false;
  }
}

// =====================================================
// Экран / касания / IMU
// =====================================================
void activateScreen(const char* reason) {
  if (!screenOn) {
    screenOn = true;
    screenOnTime = millis();
    Serial.printf("[SCREEN] ON (%s)\n", reason);
  } else {
    screenOnTime = millis();
  }
}

void handleTouch() {
  int ts = digitalRead(TOUCH_PIN);
  bool newTouch = (ts == LOW && lastTouch == HIGH);
  lastTouch = ts;
  if (!newTouch) return;

  if (currentError == ERR_TOUCH) {
    Serial.println("[TOUCH] ERROR - controller not responding");
    return;
  }
  activateScreen("touch");
  startVibrate(30, 128);
  Serial.println("[TOUCH] tap -> haptic");
}

void handleIMU() {
  if (currentError == ERR_IMU) return;
  if (screenOn) return;
  int v = analogRead(IMU_PIN);
  if (v > IMU_THRESHOLD) activateScreen("wrist raise");
}

void updateTimeout() {
  if (screenOn && (millis() - screenOnTime > SCREEN_TIMEOUT_MS)) {
    screenOn = false;
    Serial.println("[SCREEN] OFF (timeout)");
  }
}

// =====================================================
// Кнопка ошибок
// =====================================================
void handleErrorBtn() {
  int bs = digitalRead(ERROR_PIN);
  if (bs == LOW && lastErrorBtn == HIGH) {
    if (millis() - lastErrorPress > 350) {
      lastErrorPress = millis();
      currentError = (ErrState)((currentError + 1) % ERR_COUNT);
      const char* names[] = {"NONE", "PPG failed", "IMU failed", "Touch failed"};
      Serial.printf("[ERROR] Inject: %s\n", names[currentError]);
      startVibrate(80, 200);
    }
  }
  lastErrorBtn = bs;
}

// =====================================================
// Время
// =====================================================
int getHour() {
  if (millis() - lastHourRead < 250) return cachedHour;
  lastHourRead = millis();
  if (rtcOk) cachedHour = rtc.now().hour();
  else       cachedHour = (22 + (int)(millis() / 1000)) % 24;
  return cachedHour;
}

// =====================================================
// OLED
// =====================================================
void updateDisplay(int hour) {
  static unsigned long last = 0;
  if (millis() - last < 300) return;
  last = millis();

  if (!screenOn) {
    display.clearDisplay();
    display.display();
    return;
  }

  if (millis() - lastPageSwitch > 3000) {
    lastPageSwitch = millis();
    displayPage = (displayPage + 1) % 2;
    Serial.printf("[OLED] page -> %d\n", displayPage);
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Smart Band 11");

  if (displayPage == 0) {
    display.printf("Time : %d:00\n", hour);
    display.printf("Mode : %s\n", effectiveNight ? "NIGHT" : "DAY");
    display.printf("Bright: %d\n", effectiveNight ? NIGHT_BRIGHT : DAY_BRIGHT);
    display.printf("PPG  : %s\n", (ppgPresent && !ppgFailed) ? "OK" : "FAIL");
  } else {
    display.printf("Bat  : %.2fV %d%%\n", lastVoltage, batPercent(lastVoltage));
    display.printf("HR   : %d BPM\n", beatAvg);
    display.printf("Alert: %s\n", bpmAlert ? "HIGH BPM!" : "-");
  }
  if (currentError != ERR_NONE) {
    const char* msgs[] = {"", "PPG FAIL", "IMU FAIL", "TOUCH FAIL"};
    display.setCursor(0, 56);
    display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    display.println(msgs[currentError]);
  }
  display.display();
}

// =====================================================
// setup
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("=== Smart Band 11 BOOT ===");
  Serial.flush();

  Wire.begin(I2C_SDA, I2C_SCL);
  Serial.println("[I2C] OK");

  ledcAttach(LED_PWM_PIN, LEDC_FREQ, LEDC_BITS);
  ledcAttach(VIBRO_PIN,   LEDC_FREQ, LEDC_BITS);
  ledcWrite(LED_PWM_PIN, 0);
  ledcWrite(VIBRO_PIN, 0);

  pinMode(TOUCH_PIN, INPUT_PULLUP);
  pinMode(ERROR_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  Serial.println("[GPIO] configured");

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C))
    Serial.println("[OLED] init FAILED");
  else
    Serial.println("[OLED] init OK");

  if (!rtc.begin()) {
    Serial.println("[RTC] not found -> simulated time (1s=1h)");
    rtcOk = false;
  } else {
    if (!rtc.isrunning()) rtc.adjust(DateTime(2026, 12, 12, 22, 0, 0));
    rtcOk = true;
    Serial.println("[RTC] OK");
  }

  ppgPresent = probePPG();
  Serial.println(ppgPresent ? "[PPG] detected at 0x22" : "[PPG] not found");

  Serial.println("[SYS] ready");
  Serial.flush();
}

// =====================================================
// loop
// =====================================================
void loop() {
  unsigned long now = millis();

  if (now - lastPPGRead >= PPG_INTERVAL_MS) {
    lastPPGRead = now;
    updatePPG();
    updateAlert();
  }

  if (now - lastBatCheck >= BAT_CHECK_MS) {
    lastBatCheck = now;
    checkBattery();
    if (batState == BAT_CRITICAL) shutdown();
  }

  int hour = getHour();
  if (hour != lastHour) {
    Serial.printf("[TIME] hour=%d\n", hour);
    lastHour = hour;
  }

  handleErrorBtn();
  handleTouch();
  handleIMU();
  updateTimeout();
  applyBrightness(hour);
  updateVibrate();
  updateDisplay(hour);

  static unsigned long lastHB = 0;
  if (now - lastHB > 2000) {
    lastHB = now;
    Serial.printf("[HB] t=%lus scr=%d bat=%.2fV HR=%d err=%d btn_touch=%d btn_err=%d\n",
                  now / 1000, screenOn, lastVoltage, beatAvg, currentError,
                  digitalRead(TOUCH_PIN), digitalRead(ERROR_PIN));
  }

  delay(2);
}
