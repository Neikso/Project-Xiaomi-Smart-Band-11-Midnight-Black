#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <RTClib.h>
#include "esp32-hal-cpu.h"

// ---------- Пины ----------
#define LED_PWM_PIN     13
#define VIBRO_PIN       14
#define TOUCH_INT_PIN   27
#define ERROR_BTN_PIN   25
#define BATTERY_PIN     34
#define IMU_SIGNAL_PIN  35
#define I2C_SDA         21
#define I2C_SCL         22

// ---------- PPG ----------
#define PPG_ADDR               0x22
#define PPG_READ_INTERVAL_MS   20
#define PPG_PEAK_THRESHOLD     150
#define PPG_VALLEY_THRESHOLD   100
#define PPG_MIN_BEAT_MS        250
#define PPG_MAX_BEAT_MS        3000
#define BPM_ALERT_THRESHOLD    100
#define PPG_FAIL_TIMEOUT_MS    2000

// ---------- IMU ----------
#define IMU_WRIST_THRESHOLD    3000

// ---------- Ночной режим ----------
#define NIGHT_START_HOUR  23
#define NIGHT_END_HOUR    7
#define NIGHT_BRIGHTNESS  25
#define DAY_BRIGHTNESS    255

// ---------- Батарея ----------
#define ADC_REF          3.3f
#define ADC_MAX          4095.0f
#define BATTERY_DIVIDER  2.0f
const float V_LOW      = 3.30f;
const float V_RECOVER  = 3.50f;
const float V_CRITICAL = 3.10f;
const unsigned long BATTERY_CHECK_INTERVAL_MS = 5000;

// ---------- ШИМ ----------
#define LEDC_FREQ_HZ     5000
#define LEDC_RES_BITS    8

// ---------- Wokwi ----------
#define WOKWI_DEMO 1

// ---------- Состояния ошибок ----------
enum ErrorState { ERR_NONE = 0, ERR_PPG, ERR_IMU, ERR_TOUCH, ERR_COUNT };
ErrorState currentError = ERR_NONE;

// ---------- Объекты ----------
Adafruit_SSD1306 display(128, 64, &Wire, -1);
RTC_DS1307 rtc;
bool rtcOk      = false;
bool ppgPresent = false;

// ---------- Батарея ----------
enum BatteryState { BAT_NORMAL, BAT_LOW, BAT_CRITICAL };
BatteryState batteryState = BAT_NORMAL;
unsigned long lastBatteryCheck = 0;
float lastVoltage = 0.0f;

// ---------- Экран / режим ----------
bool screenOn = false;
unsigned long screenOnTime = 0;
const unsigned long SCREEN_TIMEOUT_MS = 5000;

bool userNight = false, forceNight = false, effectiveNight = false;
int  lastHour = -1, cachedHour = 22;
unsigned long lastHourRead = 0;
int  cpuFreqMhz = 240;

int lastTouchState     = HIGH;
int lastErrorBtnState  = HIGH;
unsigned long lastErrorBtnPress = 0;

// ---------- Вибрация ----------
unsigned long vibroStartMs = 0, vibroDurMs = 0;
bool vibroActive = false;

// ---------- PPG ----------
bool ppgEnabled = true;
uint8_t prevPPG = 0;
unsigned long lastBeatMs = 0, lastPPGRead = 0;
unsigned long lastValidPPG = 0;
float bpm = 0;
int   beatAvg = 0;
bool  ppgFailed = false;
bool  bpmAlert  = false;
unsigned long bpmAlertStart = 0;

// ---------- Дисплей ----------
int displayPage = 0;
unsigned long lastDisplayPage = 0;

// =====================================================
// PPG
// =====================================================
bool readPPGRaw(uint8_t &value) {
  int n = Wire.requestFrom(PPG_ADDR, 1);
  if (n == 1 && Wire.available() >= 1) { value = Wire.read(); return true; }
  return false;
}

bool probePPG() {
  Wire.beginTransmission(PPG_ADDR);
  return Wire.endTransmission() == 0;
}

void updatePPG() {
  if (!ppgEnabled || !ppgPresent || currentError == ERR_PPG) {
    ppgFailed = true;
    beatAvg   = 0;
    return;
  }

  uint8_t v;
  if (!readPPGRaw(v)) {
    ppgFailed = true;
    return;
  }

  lastValidPPG = millis();
  ppgFailed    = false;

  if (prevPPG < PPG_VALLEY_THRESHOLD && v > PPG_PEAK_THRESHOLD) {
    unsigned long now = millis();
    if (lastBeatMs > 0) {
      unsigned long dt = now - lastBeatMs;
      if (dt > PPG_MIN_BEAT_MS && dt < PPG_MAX_BEAT_MS) {
        float inst = 60000.0f / dt;
        bpm = inst;
        beatAvg = (beatAvg == 0) ? (int)inst : (beatAvg * 3 + (int)inst) / 4;
      }
    }
    lastBeatMs = now;
  }
  prevPPG = v;

  // ---------- Раз в секунду — сырое значение ----------
  static unsigned long lastPPGPrint = 0;
  if (millis() - lastPPGPrint > 1000) {
    lastPPGPrint = millis();
    Serial.printf("[PPG] raw=%d avg=%d\n", v, beatAvg);
  }
}
void updateBPMAlert() {
  if (ppgFailed || currentError != ERR_NONE) { bpmAlert = false; return; }

  if (beatAvg > BPM_ALERT_THRESHOLD) {
    if (!bpmAlert) {
      bpmAlert = true;
      bpmAlertStart = millis();
      Serial.printf("[ALERT] HIGH BPM=%d\n", beatAvg);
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
  return (sum / 16.0f) * (ADC_REF / ADC_MAX) * BATTERY_DIVIDER;
}

int estimateBatteryPercent(float v) {
  if (v >= 4.15f) return 100;
  if (v >= 3.95f) return 75 + (int)((v - 3.95f) / 0.20f * 25);
  if (v >= 3.75f) return 50 + (int)((v - 3.75f) / 0.20f * 25);
  if (v >= 3.50f) return 25 + (int)((v - 3.50f) / 0.25f * 25);
  if (v >= 3.30f) return 10 + (int)((v - 3.30f) / 0.20f * 15);
  if (v >= 3.10f) return  2 + (int)((v - 3.10f) / 0.20f *  8);
  return 0;
}

void setCpuFreq(int mhz) {
  if (mhz == cpuFreqMhz) return;
  setCpuFrequencyMhz(mhz);
  cpuFreqMhz = mhz;
  Serial.printf("[CPU] freq=%d MHz\n", mhz);
}

void checkBattery() {
  float v = readBatteryVoltage();
  lastVoltage = v;
  Serial.printf("[BAT] V=%.2f state=%d\n", v, batteryState);

  switch (batteryState) {
    case BAT_NORMAL:
      if (v < V_CRITICAL) batteryState = BAT_CRITICAL;
      else if (v < V_LOW) {
        batteryState = BAT_LOW;
        Serial.println("[BAT] NORMAL -> LOW");
        setCpuFreq(80);
        startVibrate(120, 180); delay(140);
        startVibrate(120, 180);
      }
      break;
    case BAT_LOW:
      if (v < V_CRITICAL) batteryState = BAT_CRITICAL;
      else if (v > V_RECOVER) {
        batteryState = BAT_NORMAL;
        Serial.println("[BAT] LOW -> NORMAL");
        setCpuFreq(240);
      }
      break;
    case BAT_CRITICAL: break;
  }
}

void enterCriticalShutdown() {
  ledcWrite(LED_PWM_PIN, 0);
  Serial.println("[BAT] CRITICAL -> shutdown");
  startVibrate(150, 255); delay(170);
  startVibrate(150, 255); delay(170);
  startVibrate(150, 255); delay(170);
  delay(1000);
#ifdef WOKWI_DEMO
  Serial.println("[BAT] CRITICAL halt (Wokwi demo)");
  while (true) delay(1000);
#else
  esp_deep_sleep_start();
#endif
}

// =====================================================
// Режим / подсветка
// =====================================================
void applyBrightness(int hour) {
   userNight      = (hour >= NIGHT_START_HOUR || hour < NIGHT_END_HOUR);
  forceNight     = (batteryState == BAT_LOW);
  effectiveNight = userNight || forceNight;

  int target;
  if (!screenOn)             target = 0;
  else if (effectiveNight)   target = NIGHT_BRIGHTNESS;
  else                       target = DAY_BRIGHTNESS;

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
  vibroStartMs = millis();
  vibroDurMs   = dur;
  vibroActive  = true;
}

void updateVibrate() {
  if (vibroActive && (millis() - vibroStartMs >= vibroDurMs)) {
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

void handleTouchInput() {
  int ts = digitalRead(TOUCH_INT_PIN);
  bool newTouch = (ts == LOW && lastTouchState == HIGH);
  lastTouchState = ts;
  if (!newTouch) return;

  if (currentError == ERR_TOUCH) {
    Serial.println("[TOUCH] ERROR - controller not responding");
    return;
  }
  activateScreen("touch");
  startVibrate(30, 128);
  Serial.println("[TOUCH] tap -> haptic");
}

void handleWristRaise() {
  if (currentError == ERR_IMU) return;
  if (screenOn) return;
  int v = analogRead(IMU_SIGNAL_PIN);
  if (v > IMU_WRIST_THRESHOLD) activateScreen("wrist raise");
}

void updateScreenTimeout() {
  if (screenOn && (millis() - screenOnTime > SCREEN_TIMEOUT_MS)) {
    screenOn = false;
    Serial.println("[SCREEN] OFF (timeout)");
  }
}

// =====================================================
// Кнопка инъекции ошибок
// =====================================================
void handleErrorButton() {
  int bs = digitalRead(ERROR_BTN_PIN);
  if (bs == LOW && lastErrorBtnState == HIGH) {
    if (millis() - lastErrorBtnPress > 350) {
      lastErrorBtnPress = millis();
      currentError = (ErrorState)((currentError + 1) % ERR_COUNT);
      const char* names[] = {"NONE", "PPG failed", "IMU failed", "Touch failed"};
      Serial.printf("[ERROR] Inject: %s\n", names[currentError]);
      startVibrate(80, 200);
    }
  }
  lastErrorBtnState = bs;
}

// =====================================================
// Время
// =====================================================
int getCurrentHour() {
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

  if (millis() - lastDisplayPage > 3000) {
    lastDisplayPage = millis();
    displayPage = (displayPage + 1) % 2;
    Serial.printf("[OLED] page -> %d\n", displayPage);
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Smart Band 11");

  if (displayPage == 0) {
    display.print("Time : "); display.print(hour); display.println(":00");
    display.print("Mode : "); display.println(effectiveNight ? "NIGHT" : "DAY");
    display.print("Bright: "); display.println(effectiveNight ? NIGHT_BRIGHTNESS : DAY_BRIGHTNESS);
    display.print("PPG  : "); display.println((ppgPresent && !ppgFailed && currentError != ERR_PPG) ? "OK" : "FAIL");
  } else {
    display.print("Bat  : "); display.print(lastVoltage, 2); display.print("V ");
    display.print(estimateBatteryPercent(lastVoltage)); display.println("%");
    display.print("HR   : "); display.print(beatAvg); display.println(" BPM");
    display.print("Alert: "); display.println(bpmAlert ? "HIGH BPM!" : "-");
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
// setup / loop
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("=== BOOT ===");
  Serial.flush();

  Wire.begin(I2C_SDA, I2C_SCL);
  Serial.println("[I2C] OK");
  Wire.begin(I2C_SDA, I2C_SCL);

  ledcAttach(LED_PWM_PIN, LEDC_FREQ_HZ, LEDC_RES_BITS);
  ledcAttach(VIBRO_PIN,   LEDC_FREQ_HZ, LEDC_RES_BITS);
  ledcWrite(LED_PWM_PIN, 0);
  ledcWrite(VIBRO_PIN, 0);

  pinMode(TOUCH_INT_PIN, INPUT_PULLUP);
  pinMode(ERROR_BTN_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C))
    Serial.println("[OLED] init failed");

  if (!rtc.begin()) {
    Serial.println("[RTC] not found -> simulated time (1s=1h)");
    rtcOk = false;
  } else {
    if (!rtc.isrunning()) rtc.adjust(DateTime(2026, 12, 12, 22, 0, 0));
    rtcOk = true;
  }

  ppgPresent = probePPG();
  Serial.println(ppgPresent ? "[PPG] detected at 0x22" : "[PPG] not found");

  Serial.println("[SYS] ready");
}

void loop() {
  unsigned long now = millis();

  if (now - lastPPGRead >= PPG_READ_INTERVAL_MS) {
    lastPPGRead = now;
    updatePPG();
    updateBPMAlert();
  }

  if (now - lastBatteryCheck >= BATTERY_CHECK_INTERVAL_MS) {
    lastBatteryCheck = now;
    checkBattery();
    if (batteryState == BAT_CRITICAL) enterCriticalShutdown();
  }

  int hour = getCurrentHour();
  if (hour != lastHour) {
    Serial.printf("[TIME] hour=%d\n", hour);
    lastHour = hour;
  }
static int lastDbgTouch = -1, lastDbgErr = -1;
int curTouch = digitalRead(TOUCH_INT_PIN);
int curErr   = digitalRead(ERROR_BTN_PIN);
if (curTouch != lastDbgTouch) {
  lastDbgTouch = curTouch;
  Serial.printf("[DIAG] TOUCH pin -> %d\n", curTouch);
}
if (curErr != lastDbgErr) {
  lastDbgErr = curErr;
  Serial.printf("[DIAG] ERROR pin -> %d\n", curErr);
}
  handleErrorButton();
  handleTouchInput();
  handleWristRaise();
  updateScreenTimeout();
  applyBrightness(hour);

  updateVibrate();
  updateDisplay(hour);

  // ---------- Heartbeat раз в 2 с ----------
  static unsigned long lastHeartbeat = 0;
  if (now - lastHeartbeat > 2000) {
    lastHeartbeat = now;
    Serial.printf("[HB] t=%lus screen=%d bat=%.2fV HR=%d err=%d\n",
                  now / 1000, screenOn, lastVoltage, beatAvg, currentError);
  }
  delay(2);
}
