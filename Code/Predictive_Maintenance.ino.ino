/*
  PREDICTIVE MAINTENANCE SYSTEM  -  Arduino Nano (ATmega328P)
  ============================================================
  Motor driver : L293D        (EN1 = D9 PWM, IN1 = D10, IN2 = D11)
  LED strip    : WS2812B/WS28xx addressable, data on D8
  Vibration    : SW-420 digital output on D3 (interrupt INT1)
  Current      : ACS712 on A0
  Temp/Humid   : DHT11 on D2
  OLED         : SSD1306 128x64 I2C (A4 = SDA, A5 = SCL)
  Buttons      : D4 = OFF, D5 = 50%, D6 = 70%  (to GND, INPUT_PULLUP)
  Buzzer       : D7 (active buzzer)

  Libraries (Library Manager):
    - Adafruit SSD1306, Adafruit GFX Library
    - DHT sensor library (Adafruit) + Adafruit Unified Sensor
    - Adafruit NeoPixel

  ------------------- LIMITS (unchanged) -------------------
  Temperature : 29 C or less = normal,  30 C or more = CRITICAL
  Current     : 0.40 A or less = normal, above 0.40 A = WARNING,
                above 0.48 A = CRITICAL

  ------------------- SEQUENCE (unchanged) -------------------
  NORMAL (Blue ready / Green running)
    -> FAULT  (Red blinking + buzzer, motor stopped, "PRESS OFF")
    -> press OFF -> WARNING stage (Orange, cause + fault value)
    -> readings normal -> GOOD TO GO / OUT OF DANGER (Blue)

  ------------------- NEW FEATURES -------------------
  * Boot splash + automatic SELF-TEST screen (OLED, DHT11, current sensor).
  * Normal screen alternates every 5 s between
        LIVE READINGS   and   SYSTEM STATS
    (total runtime, fault count, session peaks, current-drift analysis).
  * PREDICTIVE indicator - CURRENT DRIFT: the first 5 s of healthy running at
    each speed (50% / 70%) are learned as that speed's baseline current. If
    the running current later creeps more than +15% above baseline, the display
    advises service BEFORE any limit is reached (display only, no shutdown).
  * Total runtime and fault count are stored in EEPROM (survive power-off).
    Hold the OFF button while powering up to clear them.
  * Motor soft-start (PWM ramp ~0.3-0.5 s) to reduce start-up current surge.
  * Serial CSV log (9600 baud) ready for Excel / Serial Plotter.
*/

#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <Adafruit_NeoPixel.h>

// ======================= PIN DEFINITIONS =======================
#define PIN_ACS      A0
#define PIN_DHT      2
#define PIN_VIB      3     // INT1
#define PIN_BTN_OFF  4
#define PIN_BTN_50   5
#define PIN_BTN_70   6
#define PIN_BUZZER   7
#define PIN_LED      8     // WS2812B data (through 330 ohm)
#define PIN_ENA      9     // L293D EN1 (PWM)
#define PIN_IN1      10
#define PIN_IN2      11

// ======================= USER SETTINGS =========================
// ---- LED strip ----
#define NUM_LEDS         8
#define LED_BRIGHTNESS   60          // 0-255

// ---- OLED ----
#define OLED_ADDR        0x3C        // try 0x3D if the display stays blank
#define SCREEN_W         128
#define SCREEN_H         64

// ---- Motor PWM ----
#define PWM_50           128
#define PWM_70           179
#define RAMP_STEP        8           // PWM added every 20 ms (soft start)

// ---- ACS712 variant: set ONE sensitivity (V per Amp) ----
//   ACS712-05B : 0.185      ACS712-20A : 0.100      ACS712-30A : 0.066
#define ACS_SENS         0.185f
#define ADC_VREF         5.0f

// ---- Thresholds ----
// NOTE: L293D is limited to ~600 mA per channel.
#define TEMP_CRIT        30.0f       // deg C: 30 or more = CRITICAL (29 = normal)
#define CURR_WARN        0.40f       // Amps:  above this = WARNING
#define CURR_CRIT        0.48f       // Amps:  above this = CRITICAL
#define VIB_ON_THRESHOLD 2           // taps/sec: more than this = MOTOR ON sensed

// ---- Predictive (drift) ----
#define DRIFT_SERVICE_PCT 15.0f      // % above baseline current -> service advised
#define LEARN_SAMPLES     20         // samples (x250 ms = 5 s) to learn baseline

#define SETTLE_MS        1500UL      // ignore current/vibration after speed change
#define CONFIRM_COUNT    3           // consecutive checks (x500 ms) before fault
#define WARN_HOLD_MS     3000UL      // minimum time the WARNING stage is shown
#define GOOD_MS          5000UL      // how long "GOOD TO GO" is shown
#define PAGE_MS          5000UL      // normal screen page-flip time

// ---- EEPROM layout ----
#define EE_MAGIC_ADDR    0
#define EE_FAULT_ADDR    1           // uint16_t
#define EE_RUN_ADDR      3           // uint32_t (minutes)
#define EE_MAGIC         0xA5

// ======================= OBJECTS ===============================
Adafruit_SSD1306 oled(SCREEN_W, SCREEN_H, &Wire, -1);
DHT dht(PIN_DHT, DHT11);
Adafruit_NeoPixel strip(NUM_LEDS, PIN_LED, NEO_GRB + NEO_KHZ800);

// ======================= STATE =================================
#define F_TEMP 0x01
#define F_CURR 0x02
#define F_VIB  0x04                  // warning only (never a fault)

uint8_t  speedPct      = 0;          // 0, 50, 70
uint8_t  faultLatched  = 0;          // bitmask of F_*  (FAULT stage)
uint8_t  warnFlags     = 0;          // live warnings during normal operation
uint8_t  confirmCnt[2] = {0, 0};

// WARNING stage (after OFF pressed during a fault)
bool          warnStage    = false;
uint8_t       stageCauses  = 0;
unsigned long stageStartMs = 0;
float         faultTempVal = 0;      // value recorded when fault latched
float         faultCurrVal = 0;

// GOOD TO GO screen
bool          goodActive   = false;
unsigned long goodUntil    = 0;

// sensors
float    tempC         = 0;
float    humidity      = 0;
bool     dhtOk         = false;
uint8_t  dhtFailCount  = 0;
float    currentA      = 0;
float    adcOffset     = 512.0f;
uint16_t vibRate       = 0;
bool     motorSensedOn = false;      // motor status derived from SW-420
bool     oledOk        = false;

volatile uint16_t vibPulses = 0;

// motor soft-start
int targetPwm = 0;
int curPwm    = 0;

// predictive drift
float   learnSum[2]   = {0, 0};
uint8_t learnCnt[2]   = {0, 0};
float   baseline[2]   = {0, 0};
bool    baseReady[2]  = {false, false};
float   avgCurr       = 0;
bool    avgInit       = false;
float   driftPct      = 0;
bool    driftOk       = false;

// statistics
uint16_t totalFaults   = 0;
uint32_t baseRunMin    = 0;          // minutes stored in EEPROM at boot
uint32_t sessionRunSec = 0;
float    peakTemp      = 0;
float    peakCurr      = 0;

unsigned long speedChangeMs = 0;
unsigned long tSensor = 0, tDHT = 0, tVib = 0, tEval = 0, tDisp = 0;
unsigned long tSerial = 0, tBuzz = 0, tLed = 0, tRun = 0, tRamp = 0;
bool buzzState = false;
bool blinkState = false;

// button debounce
const uint8_t btnPins[3] = {PIN_BTN_OFF, PIN_BTN_50, PIN_BTN_70};
bool btnStable[3]  = {HIGH, HIGH, HIGH};
bool btnLast[3]    = {HIGH, HIGH, HIGH};
unsigned long btnChange[3] = {0, 0, 0};

// ======================= ISR ===================================
void vibISR() {
  vibPulses++;
}

// ======================= EEPROM STATS ==========================
uint32_t runMinutes() {
  return baseRunMin + (sessionRunSec / 60);
}

void saveStats() {
  EEPROM.put(EE_FAULT_ADDR, totalFaults);   // put() only writes changed bytes
  uint32_t m = runMinutes();
  EEPROM.put(EE_RUN_ADDR, m);
}

void clearStats() {
  totalFaults = 0;
  baseRunMin = 0;
  sessionRunSec = 0;
  EEPROM.update(EE_MAGIC_ADDR, EE_MAGIC);
  saveStats();
}

void loadStats() {
  if (EEPROM.read(EE_MAGIC_ADDR) != EE_MAGIC) {
    clearStats();
  } else {
    EEPROM.get(EE_FAULT_ADDR, totalFaults);
    EEPROM.get(EE_RUN_ADDR, baseRunMin);
  }
}

// ======================= MOTOR =================================
void motorApply() {
  if (speedPct == 0 || faultLatched || warnStage) {
    targetPwm = 0;
    curPwm = 0;
    analogWrite(PIN_ENA, 0);
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, LOW);
    return;
  }
  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, LOW);
  targetPwm = (speedPct == 50) ? PWM_50 : PWM_70;   // ramp handled in updateRamp()
}

void updateRamp() {
  unsigned long now = millis();
  if (now - tRamp < 20) return;
  tRamp = now;
  if (targetPwm == 0) return;
  if (curPwm < targetPwm) {
    curPwm += RAMP_STEP;
    if (curPwm > targetPwm) curPwm = targetPwm;
    analogWrite(PIN_ENA, curPwm);
  } else if (curPwm > targetPwm) {
    curPwm -= RAMP_STEP;
    if (curPwm < targetPwm) curPwm = targetPwm;
    analogWrite(PIN_ENA, curPwm);
  }
}

void setSpeed(uint8_t pct) {
  if (pct == speedPct) return;
  bool wasRunning = (speedPct > 0);
  speedPct = pct;
  speedChangeMs = millis();
  noInterrupts();
  vibPulses = 0;
  interrupts();
  vibRate = 0;
  motorSensedOn = false;
  confirmCnt[0] = confirmCnt[1] = 0;
  avgInit = false;
  driftOk = false;
  motorApply();
  if (wasRunning && pct == 0) saveStats();
}

// ======================= SENSORS ===============================
void calibrateCurrentOffset() {
  // Motor must be OFF here
  delay(500);
  long sum = 0;
  for (int i = 0; i < 400; i++) {
    sum += analogRead(PIN_ACS);
    delayMicroseconds(200);
  }
  adcOffset = sum / 400.0f;
}

float readCurrentA() {
  long sum = 0;
  for (uint8_t i = 0; i < 150; i++) sum += analogRead(PIN_ACS);
  float avg = sum / 150.0f;
  float v = (avg - adcOffset) * (ADC_VREF / 1023.0f);
  float a = fabs(v / ACS_SENS);
  if (a < 0.04f) a = 0;               // noise floor
  return a;
}

void readDHT() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (isnan(t) || isnan(h)) {
    if (dhtFailCount < 255) dhtFailCount++;
    if (dhtFailCount >= 5) dhtOk = false;
  } else {
    tempC = t;
    humidity = h;
    dhtOk = true;
    dhtFailCount = 0;
  }
}

// ======================= PREDICTIVE DRIFT ======================
void updateDrift() {
  bool running = (speedPct > 0) && (faultLatched == 0) && !warnStage;
  if (!running || (millis() - speedChangeMs) <= SETTLE_MS) return;

  uint8_t idx = (speedPct == 50) ? 0 : 1;

  // learn baseline from healthy readings
  if (!baseReady[idx] && currentA <= CURR_WARN) {
    learnSum[idx] += currentA;
    learnCnt[idx]++;
    if (learnCnt[idx] >= LEARN_SAMPLES) {
      baseline[idx] = learnSum[idx] / LEARN_SAMPLES;
      baseReady[idx] = true;
    }
  }

  // smoothed running current
  if (!avgInit) { avgCurr = currentA; avgInit = true; }
  else          { avgCurr = 0.9f * avgCurr + 0.1f * currentA; }

  if (baseReady[idx] && baseline[idx] >= 0.05f) {
    driftPct = (avgCurr - baseline[idx]) / baseline[idx] * 100.0f;
    driftOk = true;
  } else {
    driftOk = false;
  }
}

// ======================= FAULT LOGIC ===========================
void evaluate() {
  bool running = (speedPct > 0) && (faultLatched == 0) && !warnStage;
  bool settled = (millis() - speedChangeMs) > SETTLE_MS;
  uint8_t before = faultLatched;

  uint8_t cond = 0;
  warnFlags = 0;

  // Temperature: 30 C or more = critical (no warning band)
  if (dhtOk && tempC >= TEMP_CRIT) cond |= F_TEMP;
  if (dhtOk && tempC > peakTemp)   peakTemp = tempC;

  if (running && settled) {
    if (currentA > CURR_CRIT)      cond |= F_CURR;
    else if (currentA > CURR_WARN) warnFlags |= F_CURR;
    if (currentA > peakCurr)       peakCurr = currentA;
    // Motor commanded ON but vibration sensor does not sense it running.
    // Warning only (the sensor may be misaligned or insensitive) - no shutdown.
    if (!motorSensedOn)            warnFlags |= F_VIB;
  }

  const uint8_t bits[2] = {F_TEMP, F_CURR};
  for (uint8_t i = 0; i < 2; i++) {
    // while the WARNING stage is active, do not re-latch the same cause
    if (warnStage && (stageCauses & bits[i])) { confirmCnt[i] = 0; continue; }
    if (cond & bits[i]) {
      if (confirmCnt[i] < 255) confirmCnt[i]++;
      if (confirmCnt[i] >= CONFIRM_COUNT) faultLatched |= bits[i];
    } else {
      confirmCnt[i] = 0;
    }
  }

  if (!before && faultLatched) {       // a new fault just latched
    faultTempVal = tempC;
    faultCurrVal = currentA;
    if (totalFaults < 65535) totalFaults++;
    saveStats();
  }
  if (faultLatched) motorApply();      // forces motor off

  // ---- WARNING stage -> GOOD TO GO ----
  if (warnStage && faultLatched == 0) {
    bool tempNormal = !(stageCauses & F_TEMP) || (dhtOk && tempC < TEMP_CRIT);
    bool currNormal = !(stageCauses & F_CURR) || (currentA <= CURR_WARN);
    if (tempNormal && currNormal && (millis() - stageStartMs) >= WARN_HOLD_MS) {
      warnStage = false;
      stageCauses = 0;
      goodActive = true;
      goodUntil = millis() + GOOD_MS;
      motorApply();
    }
  }
}

// ======================= BUTTONS ===============================
void handleOff() {
  if (faultLatched) {
    // FAULT -> WARNING stage: stop buzzer + red blinking, LED orange
    stageCauses = faultLatched;
    faultLatched = 0;
    warnStage = true;
    stageStartMs = millis();
    confirmCnt[0] = confirmCnt[1] = 0;
    setSpeed(0);
    motorApply();
  } else if (!warnStage) {
    setSpeed(0);
  }
}

void handleButtons() {
  unsigned long now = millis();
  for (uint8_t i = 0; i < 3; i++) {
    bool r = digitalRead(btnPins[i]);
    if (r != btnLast[i]) {
      btnLast[i] = r;
      btnChange[i] = now;
    }
    if ((now - btnChange[i]) > 30 && r != btnStable[i]) {
      btnStable[i] = r;
      if (r == LOW) {                 // pressed
        if (i == 0) {
          handleOff();
        } else if (faultLatched == 0 && !warnStage) {
          goodActive = false;
          setSpeed(i == 1 ? 50 : 70);
        }
        // 50% / 70% are ignored during FAULT and WARNING stage
      }
    }
  }
}

// ======================= BUZZER ================================
void updateBuzzer() {
  unsigned long now = millis();
  if (faultLatched) {
    if (now - tBuzz >= 200) {
      tBuzz = now;
      buzzState = !buzzState;
      digitalWrite(PIN_BUZZER, buzzState);
    }
  } else if (buzzState) {
    buzzState = false;
    digitalWrite(PIN_BUZZER, LOW);
  }
}

// ======================= LED STRIP =============================
void setStrip(uint8_t r, uint8_t g, uint8_t b) {
  uint32_t c = strip.Color(r, g, b);
  for (uint16_t i = 0; i < NUM_LEDS; i++) strip.setPixelColor(i, c);
  strip.show();
}

void updateLed() {
  unsigned long now = millis();
  if (now - tLed < 250) return;       // limit refresh (show() blocks interrupts)
  tLed = now;

  if (faultLatched) {
    blinkState = !blinkState;         // RED blinking
    if (blinkState) setStrip(255, 0, 0); else setStrip(0, 0, 0);
  } else if (warnStage || warnFlags) {
    setStrip(255, 140, 0);            // ORANGE
  } else if (speedPct > 0) {
    setStrip(0, 255, 0);              // GREEN
  } else {
    setStrip(0, 0, 60);               // BLUE
  }
}

// ======================= OLED HELPERS ==========================
// Banner bar across the top (centred text). inv = white bar, black text.
void bannerRam(const char* txt, bool inv) {
  int len = strlen(txt);
  oled.fillRect(0, 0, SCREEN_W, 11, inv ? SSD1306_WHITE : SSD1306_BLACK);
  oled.setTextSize(1);
  oled.setTextColor(inv ? SSD1306_BLACK : SSD1306_WHITE);
  oled.setCursor((SCREEN_W - len * 6) / 2, 2);
  oled.print(txt);
  oled.setTextColor(SSD1306_WHITE);
}

void banner(const __FlashStringHelper* f, bool inv) {
  char b[22];
  strncpy_P(b, (PGM_P)f, sizeof(b) - 1);
  b[sizeof(b) - 1] = 0;
  bannerRam(b, inv);
}

const __FlashStringHelper* causeTitle(uint8_t m) {
  if ((m & F_TEMP) && (m & F_CURR)) return F("TEMP+CURR");
  if (m & F_TEMP)                   return F("HIGH TEMP");
  return F("HIGH CURR");
}

// ======================= BOOT SCREENS ==========================
void splashFrame(uint8_t pct, const __FlashStringHelper* msg) {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.drawRect(0, 0, SCREEN_W, SCREEN_H, SSD1306_WHITE);
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(2);
  oled.setCursor(4, 6);
  oled.print(F("PREDICTIVE"));
  oled.setTextSize(1);
  oled.setCursor(10, 26);
  oled.print(F("MAINTENANCE SYSTEM"));
  oled.setCursor(4, 36);
  oled.print(F("Motor Health Monitor"));
  oled.setCursor(8, 46);
  oled.print(msg);
  oled.drawRect(8, 56, 112, 5, SSD1306_WHITE);
  oled.fillRect(9, 57, (110 * pct) / 100, 3, SSD1306_WHITE);
  oled.display();
}

void selfTestScreen(bool dhtGood, bool curGood) {
  if (!oledOk) return;
  oled.clearDisplay();
  banner(F("SELF TEST"), true);
  oled.setTextSize(1);
  oled.setCursor(0, 16);  oled.print(F("OLED display   OK"));
  oled.setCursor(0, 27);  oled.print(F("DHT11 sensor   "));
  oled.print(dhtGood ? F("OK") : F("FAIL"));
  oled.setCursor(0, 38);  oled.print(F("Current sensor "));
  oled.print(curGood ? F("OK") : F("CHECK"));
  oled.setCursor(0, 49);  oled.print(F("Vibration in   READY"));
  oled.display();
}

// ======================= OPERATING SCREENS =====================
// ---- FAULT screen ----
void drawFault() {
  bool inv = (millis() / 500) % 2;                 // blinking banner
  banner(F("!! FAULT !!"), inv);

  oled.setTextSize(2);
  oled.setCursor(10, 15);
  oled.print(causeTitle(faultLatched));
  oled.setTextSize(1);

  uint8_t y = 34;
  if (faultLatched & F_TEMP) {
    oled.setCursor(0, y);
    oled.print(F("Temp "));
    oled.print(faultTempVal, 1);
    oled.print(F("C (lim "));
    oled.print((int)TEMP_CRIT);
    oled.print(')');
    y += 11;
  }
  if (faultLatched & F_CURR) {
    oled.setCursor(0, y);
    oled.print(F("Curr "));
    oled.print(faultCurrVal, 2);
    oled.print(F("A (lim "));
    oled.print(CURR_CRIT, 2);
    oled.print(')');
    y += 11;
  }
  if (y < 56) {
    oled.setCursor(0, y);
    oled.print(F("Motor STOPPED"));
  }

  oled.setCursor(0, 56);
  oled.print(F("PRESS OFF to silence"));
}

// ---- WARNING stage screen (after OFF pressed) ----
void drawWarnStage() {
  banner(F("WARNING"), true);

  oled.setTextSize(2);
  oled.setCursor(10, 15);
  oled.print(causeTitle(stageCauses));
  oled.setTextSize(1);

  uint8_t y = 34;
  if (stageCauses & F_TEMP) {
    oled.setCursor(0, y);
    oled.print(F("Temp "));
    oled.print(faultTempVal, 1);
    oled.print(F("C now "));
    oled.print(tempC, 1);
    oled.print('C');
    y += 11;
  }
  if (stageCauses & F_CURR) {
    oled.setCursor(0, y);
    oled.print(F("Curr "));
    oled.print(faultCurrVal, 2);
    oled.print(F("A now "));
    oled.print(currentA, 2);
    oled.print('A');
    y += 11;
  }
  if (y < 56) {
    oled.setCursor(0, y);
    oled.print(F("Motor STOPPED"));
  }

  oled.setCursor(0, 56);
  oled.print(F("Waiting for safe..."));
}

// ---- GOOD TO GO screen ----
void drawGood() {
  banner(F("GOOD TO GO"), true);
  oled.setTextSize(2);
  oled.setCursor(30, 16);
  oled.print(F("OUT OF"));
  oled.setCursor(30, 34);
  oled.print(F("DANGER"));
  oled.setTextSize(1);
  oled.setCursor(0, 56);
  oled.print(F("Press 50/70 to start"));
}

// ---- NORMAL screen, page A: live readings ----
void drawLive() {
  char buf[22];

  if (warnFlags) {
    banner(F("WARNING"), true);
  } else if (speedPct > 0) {
    snprintf_P(buf, sizeof(buf), PSTR("RUNNING %d%%"), (int)speedPct);
    bannerRam(buf, false);
  } else {
    banner(F("READY - MOTOR OFF"), false);
  }
  oled.drawFastHLine(0, 12, SCREEN_W, SSD1306_WHITE);

  oled.setCursor(0, 16);
  oled.print(F("Temp:"));
  if (dhtOk) { oled.print(tempC, 1); oled.print(F("C  Hum:")); oled.print(humidity, 0); oled.print('%'); }
  else oled.print(F("ERR"));

  oled.setCursor(0, 27);
  oled.print(F("Current: "));
  oled.print(currentA, 2);
  oled.print(F(" A"));

  oled.setCursor(0, 38);
  oled.print(F("Sensed: "));
  oled.print(motorSensedOn ? F("ON") : F("OFF"));
  oled.print(F(" ("));
  oled.print(vibRate);
  oled.print(F("/s)"));

  oled.setCursor(0, 53);
  if (warnFlags & F_CURR)                          oled.print(F("Current is getting high"));
  else if (warnFlags & F_VIB)                      oled.print(F("Check vib sensor"));
  else if (driftOk && driftPct > DRIFT_SERVICE_PCT) {
    oled.print(F("Service advised +"));
    oled.print((int)driftPct);
    oled.print('%');
  }
  else if (speedPct > 0)                           oled.print(F("All readings normal"));
  else                                             oled.print(F("Press 50/70 to start"));
}

// ---- NORMAL screen, page B: system statistics ----
void drawStats() {
  banner(F("SYSTEM STATS"), false);
  oled.drawFastHLine(0, 12, SCREEN_W, SSD1306_WHITE);

  uint32_t m = runMinutes();
  oled.setCursor(0, 16);
  oled.print(F("Run  : "));
  oled.print(m / 60);
  oled.print(F("h "));
  if ((m % 60) < 10) oled.print('0');
  oled.print(m % 60);
  oled.print('m');

  oled.setCursor(0, 27);
  oled.print(F("Faults: "));
  oled.print(totalFaults);

  oled.setCursor(0, 38);
  oled.print(F("Peak : "));
  oled.print((int)peakTemp);
  oled.print(F("C "));
  oled.print(peakCurr, 2);
  oled.print('A');

  oled.setCursor(0, 49);
  oled.print(F("Drift: "));
  uint8_t idx = (speedPct == 50) ? 0 : 1;
  bool running = (speedPct > 0);
  if (!running) {
    oled.print(F("run motor"));
  } else if (!baseReady[idx]) {
    oled.print(F("learning..."));
  } else if (!driftOk) {
    oled.print(F("--"));
  } else {
    if (driftPct >= 0) oled.print('+');
    oled.print((int)driftPct);
    oled.print(F("% "));
    oled.print(driftPct > DRIFT_SERVICE_PCT ? F("SERVICE") : F("OK"));
  }
}

void drawDisplay() {
  if (!oledOk) return;
  if (goodActive && (long)(millis() - goodUntil) >= 0) goodActive = false;

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);

  if (faultLatched)      drawFault();
  else if (warnStage)    drawWarnStage();
  else if (goodActive)   drawGood();
  else if (!warnFlags && ((millis() / PAGE_MS) % 2) == 1) drawStats();
  else                   drawLive();

  oled.display();
}

// ======================= SETUP =================================
void setup() {
  Serial.begin(9600);

  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_VIB, INPUT);
  for (uint8_t i = 0; i < 3; i++) pinMode(btnPins[i], INPUT_PULLUP);

  motorApply();                       // motor definitely OFF at start
  digitalWrite(PIN_BUZZER, LOW);

  strip.begin();
  strip.setBrightness(LED_BRIGHTNESS);
  setStrip(0, 0, 60);

  dht.begin();
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (!oledOk) Serial.println(F("OLED not found (check wiring / address)"));

  // Hold OFF during power-up to clear the stored runtime / fault counters
  bool cleared = false;
  if (digitalRead(PIN_BTN_OFF) == LOW) { clearStats(); cleared = true; }
  else                                 { loadStats(); }

  splashFrame(10, cleared ? F("Counters cleared") : F("Starting..."));
  delay(1200);

  splashFrame(30, F("Warming up sensors"));
  delay(1000);
  for (uint8_t i = 0; i < 3 && !dhtOk; i++) {
    readDHT();
    if (!dhtOk && i < 2) delay(1100);
  }
  bool dhtGood = dhtOk;
  dhtFailCount = 0;

  splashFrame(60, F("Calibrating current"));
  calibrateCurrentOffset();                         // motor must be OFF
  attachInterrupt(digitalPinToInterrupt(PIN_VIB), vibISR, RISING);   // one count per tap
  currentA = readCurrentA();
  bool curGood = (adcOffset > 450.0f && adcOffset < 580.0f);

  splashFrame(100, F("System ready"));
  delay(500);
  selfTestScreen(dhtGood, curGood);
  delay(2500);

  // start-up beep
  digitalWrite(PIN_BUZZER, HIGH); delay(120); digitalWrite(PIN_BUZZER, LOW);

  unsigned long now = millis();
  tSensor = tDHT = tVib = tEval = tDisp = tSerial = tRun = tRamp = now;
  Serial.println(F("t_s,temp,hum,current,vib_per_s,sensed_on,cmd_speed,state,drift_pct"));
  // state: 0 = normal, 1 = warning, 2 = fault, 3 = recovery (warning stage)
}

// ======================= LOOP ==================================
void loop() {
  unsigned long now = millis();

  handleButtons();
  updateRamp();

  if (now - tSensor >= 250) {
    tSensor = now;
    currentA = readCurrentA();
    updateDrift();
  }

  if (now - tDHT >= 2000) {
    tDHT = now;
    readDHT();
  }

  if (now - tVib >= 1000) {
    tVib = now;
    noInterrupts();
    uint16_t n = vibPulses;
    vibPulses = 0;
    interrupts();
    vibRate = n;
    motorSensedOn = (vibRate > VIB_ON_THRESHOLD);
  }

  if (now - tEval >= 500) {
    tEval = now;
    evaluate();
  }

  if (now - tRun >= 1000) {            // runtime counter (motor actually running)
    tRun += 1000;
    if (speedPct > 0 && faultLatched == 0 && !warnStage) {
      sessionRunSec++;
      if ((sessionRunSec % 300UL) == 0) saveStats();    // every 5 min of running
    }
  }

  if (now - tDisp >= 300) {
    tDisp = now;
    drawDisplay();
  }

  if (now - tSerial >= 1000) {
    tSerial = now;
    uint8_t state = faultLatched ? 2 : (warnStage ? 3 : (warnFlags ? 1 : 0));
    Serial.print(now / 1000);     Serial.print(',');
    Serial.print(tempC, 1);       Serial.print(',');
    Serial.print(humidity, 0);    Serial.print(',');
    Serial.print(currentA, 2);    Serial.print(',');
    Serial.print(vibRate);        Serial.print(',');
    Serial.print(motorSensedOn);  Serial.print(',');
    Serial.print(speedPct);       Serial.print(',');
    Serial.print(state);          Serial.print(',');
    Serial.println(driftOk ? driftPct : 0.0f, 1);
  }

  updateBuzzer();
  updateLed();
}