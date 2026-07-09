// ================================================================
//  EE/EN Lab: VFD Tank Level Control (v10) - UOP Dept. of EEE
//  ESP32 + ATV312HU22N4 (2.2kW) Modbus RTU + SSD1306 (SPI)
//
//  v10 CHANGES:
//   - HARDWARE VSPI (dedicated SPI peripheral, not bit-banged)
//   - Anti-corruption register refresh every 3s: fixes the
//     "display scrolls/rotates upward" fault (noise-corrupted
//     start-line / scroll registers are re-forced to normal)
//   - Big MAN/AUTO mode text (size 2) for readability
//   - Friendly warning if SET is held while pump running:
//     "Turn OFF the pump before SET!"
//   - Power-on splash: Dept. of EEE (UOP) dot-matrix logo,
//     then "WELCOME! PI Tuning Pump"
//
//  DRIVE CONFIG (keypad, then POWER CYCLE):
//      LAC=L3, CHCF=SIM, Fr1=Mdb, Add=1, tbr=19.2, tFO=8E1
//
//  SPI OLED WIRING (hardware VSPI - existing board unchanged):
//      D0(SCLK)->GPIO18  D1(MOSI)->GPIO23
//      RES->GPIO21  DC->GPIO22  CS->GPIO5
//      VCC->3V3  GND->GND
//
//  ALL OTHER PINS UNCHANGED FROM v8:
//      DE=4, LEVEL=34, FREQ_POT=35, SET=32, START=25
//      STOP=26, READY=27, AUTO_MAN=14, OVERFLOW=33
//
//  AUTO MODE ZN (original step-response method):
//      1. Drain: pump off until level < 3%
//      2. Step 35Hz, L = time to reach 15%
//      3. R = slope from 15% to 50%
//      4. Kp=(0.9*35)/(R*L)  Ki=Kp/(3.3*L)
//      5. Corrected values blink on display - user records them
//
//  MANUAL Kp/Ki RANGES (pot knob, zero-arm pickup):
//      Kp: 0.0 to 10.0 (0.1 steps)
//      Ki: 0.00 to 2.00 (0.01 steps)
//      Pump MUST be stopped to enter the tuning menu
// ================================================================

#include <SPI.h>
#include <ModbusMaster.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "eee_logo.h"

// ── Pins (unchanged from v8 except OLED on SPI) ───────────────
#define PIN_TX           17
#define PIN_RX           16
#define PIN_DE            4   // RS485 direction — UNCHANGED
#define PIN_LEVEL        34
#define PIN_MANUAL_FREQ  35
#define PIN_BTN_SET      32
#define PIN_BTN_START    25
#define PIN_BTN_STOP     26   // NC to GND: rest=LOW, press=HIGH pulse
#define PIN_SW_READY     27
#define PIN_SW_AUTO_MAN  14   // LOW=Auto, HIGH=Manual
#define PIN_OVERFLOW     33   // Float switch: RISING=overflow

// ── SPI OLED pins (hardware VSPI defaults) ────────────────────
#define OLED_DC    22   // was I2C SCL — now free
#define OLED_CS     5
#define OLED_RESET 21   // was I2C SDA — now free
// Hardware VSPI fixed pins: SCLK=18, MOSI=23, MISO=19 (unused)

SPIClass vspi(VSPI);
Adafruit_SSD1306 display(128, 64, &vspi, OLED_DC, OLED_RESET, OLED_CS);
bool displayOk = false;
unsigned long lastDispRetry   = 0;
unsigned long lastDisplayTime = 0;
unsigned long lastRegRefresh  = 0;

struct DispCache {
  char topKey[40]   = "";
  char levelLine[22]= "";
  char freqLine[22] = "";
  char botLine1[22] = "";
  char botLine2[22] = "";
  bool lineDrawn    = false;
} dcache;

// ── Transient user message (e.g. "turn off before SET") ───────
char msgLine1[22] = "";
char msgLine2[22] = "";
unsigned long msgUntil = 0;

void showMessage(const char* l1, const char* l2, unsigned long ms) {
  strncpy(msgLine1, l1, 21); msgLine1[21] = '\0';
  strncpy(msgLine2, l2, 21); msgLine2[21] = '\0';
  msgUntil = millis() + ms;
}

// ── ATV312 Modbus registers ───────────────────────────────────
#define MB_BAUD        19200
#define MB_SLAVE_ID        1
#define REG_CMD         8501
#define REG_FREQ_REF    8502
#define REG_ETA         8603

#define CMD_NST         0x0000
#define CMD_SHUTDOWN    0x0006
#define CMD_DISABLE_OP  0x0007
#define CMD_ENABLE_OP   0x000F
#define CMD_FAULT_RST   0x0080

#define ETA_MASK        0x006F
#define ETA_NST         0x0040
#define ETA_RDY         0x0021
#define ETA_SW_ON       0x0023
#define ETA_RUN         0x0027
#define ETA_FAULT_BIT   0x0008

// ── Calibration & limits ──────────────────────────────────────
#define ADC_EMPTY       3275
#define ADC_FULL        2643
#define FREQ_MIN        200      // 20.0 Hz
#define FREQ_MAX        500      // 50.0 Hz
#define TARGET_LEVEL    80.0f
#define RAMP_HZ_PER_S   4.0f
#define KP_MAX          10.0f
#define KI_MAX           2.0f
#define POT_ARM_THRESH   100
#define LONGPRESS_MS    2000
#define MULTICLICK_MS    350
#define MB_GAP_MS        30
#define OVERFLOW_HARD   120.0f

// ── ZN original step-response parameters ──────────────────────
#define ZN_STEP_FREQ     350      // 35 Hz step input
#define ZN_DRAIN_LEVEL   3.0f     // drain below this before test
#define ZN_L_LEVEL       15.0f    // L measured when level reaches here
#define ZN_R_LEVEL       50.0f    // R measured over 15%->50%
// Correction window
#define ZN_KP_LO    2.0f
#define ZN_KP_HI    7.0f
#define ZN_KI_LO    0.15f
#define ZN_KI_HI    1.2f
#define ZN_BLEND    0.4f

// ── Overflow ISR ──────────────────────────────────────────────
volatile bool overflowISR = false;
void IRAM_ATTR onOverflow() { overflowISR = true; }

// ── Enums ─────────────────────────────────────────────────────
enum OpMode    { MODE_MANUAL, MODE_AUTO };
enum MenuState { MENU_HIDDEN, MENU_KP, MENU_KI };
enum BtnEvent  { BTN_NONE, BTN_SINGLE, BTN_DOUBLE, BTN_LONG };
enum ZNState   { ZN_IDLE, ZN_DRAIN, ZN_WAIT_L, ZN_WAIT_R, ZN_DONE };

// ── Standard debouncer ────────────────────────────────────────
struct DebouncedPin {
  uint8_t pin;
  bool stableState, lastRaw, rose, fell;
  unsigned long lastChange;

  void init(uint8_t p) {
    pin = p;
    stableState = lastRaw = digitalRead(p);
    lastChange = millis();
    rose = fell = false;
  }
  void update(uint16_t db = 60) {
    rose = fell = false;
    bool raw = digitalRead(pin);
    if (raw != lastRaw) { lastRaw = raw; lastChange = millis(); }
    if (raw != stableState && millis() - lastChange >= db) {
      stableState = raw;
      rose =  stableState;
      fell = !stableState;
    }
  }
};

// ── NC Stop button pulse debouncer ────────────────────────────
struct NCButtonDebouncer {
  uint8_t pin;
  bool lastRaw, pulseArmed, stopFired;
  unsigned long riseTime;

  void init(uint8_t p) {
    pin = p;
    lastRaw    = digitalRead(p);
    pulseArmed = false;
    stopFired  = false;
    riseTime   = 0;
  }
  void update() {
    stopFired = false;
    bool raw = digitalRead(pin);
    if (raw && !lastRaw)  { pulseArmed = true; riseTime = millis(); }
    if (!raw && lastRaw && pulseArmed) {
      if (millis() - riseTime >= 15) stopFired = true;
      pulseArmed = false;
    }
    if (pulseArmed && millis() - riseTime > 2000) pulseArmed = false;
    lastRaw = raw;
  }
};

DebouncedPin      dbSet, dbStart, dbReady, dbMode;
NCButtonDebouncer dbStop;

// ── Global state ──────────────────────────────────────────────
OpMode    currentMode = MODE_MANUAL;
MenuState menuState   = MENU_HIDDEN;
ZNState   znState     = ZN_IDLE;

bool potArmed          = false;
bool modeSwitchBlocked = false;
bool manualGainsSet    = false;
float KpEdit = 0, KiEdit = 0;

float Kp = 0.0f, Ki = 0.0f;
float integral = 0, currentLevelPct = 0;
int   targetFreq = 0, presetFreq = FREQ_MIN;
float rampedFreq = 0;

bool interlockActive = false;
bool isReadySwitchOn = false;
bool pumpRunning     = false;
bool stoppingRamp    = false;

// Sensor filter
float   emaADC  = ADC_EMPTY;
int     medBuf[5] = {ADC_EMPTY, ADC_EMPTY, ADC_EMPTY, ADC_EMPTY, ADC_EMPTY};
uint8_t medIdx  = 0;

// ZN variables
unsigned long zn_t0   = 0;
unsigned long zn_t1   = 0;
unsigned long zn_t2   = 0;
float         zn_L    = 0;
float         zn_R    = 0;
float         znRawKp = 0, znRawKi  = 0;
float         znFinalKp = 0, znFinalKi = 0;
bool          znResultReady = false;

// Modbus state
uint16_t      etaWord      = 0;
bool          etaValid     = false, vfdFault = false;
uint16_t      lastCmdSent  = 0xFFFF;
int           lastFreqSent = -1;
unsigned long lastMbTx = 0, lastEtaRead = 0, lastCmdHb = 0;
uint8_t       mbSlot   = 0;
unsigned long lastControlTime = 0;

ModbusMaster node;
Preferences  preferences;

// ── RS485 direction ───────────────────────────────────────────
void preTransmit()  { digitalWrite(PIN_DE, HIGH); }
void postTransmit() { digitalWrite(PIN_DE, LOW);  }

// ── Serial helpers ────────────────────────────────────────────
const char* etaName(uint16_t e) {
  if (e & ETA_FAULT_BIT) return "FLt";
  switch (e & ETA_MASK) {
    case ETA_NST:   return "nSt";
    case ETA_RDY:   return "rdY";
    case ETA_SW_ON: return "SOn";
    case ETA_RUN:   return "RUN";
    default:        return "???";
  }
}
const char* cmdName(uint16_t c) {
  switch (c) {
    case CMD_NST:        return "NST";
    case CMD_SHUTDOWN:   return "SHUTDOWN";
    case CMD_DISABLE_OP: return "RAMP-STOP";
    case CMD_ENABLE_OP:  return "ENABLE->RUN";
    case CMD_FAULT_RST:  return "FAULT-RST";
    default:             return "?";
  }
}

// ── Display: hardware SPI init ────────────────────────────────
bool initDisplay() {
  vspi.begin(18, 19, 23, OLED_CS);   // SCLK, MISO(unused), MOSI, CS
  if (!display.begin(SSD1306_SWITCHCAPVCC)) return false;
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  dcache.topKey[0]   = dcache.levelLine[0] = '\0';
  dcache.freqLine[0] = dcache.botLine1[0]  = '\0';
  dcache.botLine2[0] = '\0';
  dcache.lineDrawn   = false;
  return true;
}

// ── Anti-corruption register refresh ─────────────────────────
// EMI can flip SSD1306 command bytes: a corrupted start-line or
// an accidentally-activated scroll makes the content "rotate
// upward". Re-forcing these registers every few seconds heals
// the fault invisibly (all commands are idempotent).
void refreshDisplayRegs() {
  display.ssd1306_command(0x2E); // deactivate scroll
  display.ssd1306_command(0x40); // display start line = 0
  display.ssd1306_command(0xA1); // segment remap (normal orientation)
  display.ssd1306_command(0xC8); // COM scan direction (normal)
  display.ssd1306_command(0xA6); // normal (non-inverted) display
}

// ── Power-on splash: EEE logo, then welcome ──────────────────
void showSplash() {
  // Screen 1: Department of EEE dot-matrix logo
  display.clearDisplay();
  display.drawBitmap((128 - EEE_LOGO_W) / 2, 0,
                     eee_logo, EEE_LOGO_W, EEE_LOGO_H, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(10, 54);
  display.print("Dept. of EEE - UOP");
  display.display();
  delay(1800);

  // Screen 2: friendly welcome
  display.clearDisplay();
  display.setTextSize(2);
  display.setCursor(16, 6);
  display.print("WELCOME!");
  display.setTextSize(1);
  display.setCursor(22, 32);
  display.print("PI Tuning Pump");
  display.setCursor(31, 44);
  display.print("UOP EEE Lab");
  display.display();
  delay(1800);

  display.clearDisplay();
  display.display();
}

// ── Sensor filter: burst avg + median-5 + slow EMA ───────────
float readLevelFiltered() {
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(PIN_LEVEL);
  medBuf[medIdx] = sum / 8;
  medIdx = (medIdx + 1) % 5;
  int s[5]; memcpy(s, medBuf, sizeof(s));
  for (int i = 1; i < 5; i++) {
    int k = s[i], j = i - 1;
    while (j >= 0 && s[j] > k) { s[j+1] = s[j]; j--; }
    s[j+1] = k;
  }
  emaADC = 0.15f * s[2] + 0.85f * emaADC;
  return constrain(100.0f * (ADC_EMPTY - emaADC) / (ADC_EMPTY - ADC_FULL),
                   0.0f, 150.0f);
}

// ── ZN correction: blend toward plausible window ─────────────
float znCorrect(float raw, float lo, float hi) {
  if (raw < lo) return raw + ZN_BLEND * (lo - raw);
  if (raw > hi) return raw - ZN_BLEND * (raw - hi);
  return raw;
}

// ── Compute ZN PI gains (original formulas) ───────────────────
void computeZNGains() {
  if (zn_L < 0.1f) zn_L = 0.1f;
  if (zn_R < 0.1f) zn_R = 0.1f;

  znRawKp = (0.9f * 35.0f) / (zn_R * zn_L);
  znRawKi = znRawKp / (3.3f * zn_L);

  znFinalKp = znCorrect(znRawKp, ZN_KP_LO, ZN_KP_HI);
  znFinalKi = znCorrect(znRawKi, ZN_KI_LO, ZN_KI_HI);

  Serial.println("=== ZN STEP RESPONSE RESULT ===");
  Serial.printf("  L = %.3f s\n",            zn_L);
  Serial.printf("  R = %.4f %%/s\n",         zn_R);
  Serial.printf("  Raw  : Kp=%.4f Ki=%.4f\n", znRawKp,   znRawKi);
  Serial.printf("  Final: Kp=%.4f Ki=%.4f\n", znFinalKp, znFinalKi);
  Serial.println("===============================");
}

// ── PI controller ────────────────────────────────────────────
int runPI_inner(float dt, float level) {
  float error = TARGET_LEVEL - level;
  if (error < 0 || (Kp * error) + (Ki * integral) < (FREQ_MAX - FREQ_MIN))
    integral += error * dt;
  integral = constrain(integral, 0.0f, 200.0f);
  float u = (Kp * error) + (Ki * integral);
  if (level >= TARGET_LEVEL && u <= 0) return 0;
  return (int)constrain(FREQ_MIN + u, (float)FREQ_MIN, (float)FREQ_MAX);
}

// ── ZN state machine — original method ───────────────────────
int runZNStep(float dt, float level, unsigned long now) {
  switch (znState) {

    case ZN_IDLE:
      return 0;

    case ZN_DRAIN:
      if (level < ZN_DRAIN_LEVEL) {
        zn_t0   = now;
        znState = ZN_WAIT_L;
        Serial.printf("[%lu] ZN: Drained (%.1f%%). Applying %.0f Hz step.\n",
                      now, level, ZN_STEP_FREQ / 10.0f);
      }
      return 0;   // pump off while draining

    case ZN_WAIT_L:
      if (level >= ZN_L_LEVEL) {
        zn_t1   = now;
        zn_L    = (zn_t1 - zn_t0) / 1000.0f;
        znState = ZN_WAIT_R;
        Serial.printf("[%lu] ZN: Reached %.0f%%. L = %.3f s\n",
                      now, ZN_L_LEVEL, zn_L);
      }
      return ZN_STEP_FREQ;

    case ZN_WAIT_R:
      if (level >= ZN_R_LEVEL) {
        zn_t2 = now;
        float interval = (zn_t2 - zn_t1) / 1000.0f;
        if (interval < 0.1f) interval = 0.1f;
        zn_R = (ZN_R_LEVEL - ZN_L_LEVEL) / interval;

        computeZNGains();
        Kp = znFinalKp;
        Ki = znFinalKi;
        integral      = 0;
        znResultReady = true;
        znState       = ZN_DONE;
        Serial.printf("[%lu] ZN: Reached %.0f%%. R = %.4f %%/s. PI active.\n",
                      now, ZN_R_LEVEL, zn_R);
      }
      return ZN_STEP_FREQ;

    case ZN_DONE:
      return runPI_inner(dt, level);
  }
  return 0;
}

// ── DRIVECOM command decision ─────────────────────────────────
uint16_t computeVfdCommand() {
  if (overflowISR || interlockActive || !isReadySwitchOn) {
    stoppingRamp = false;
    return CMD_NST;
  }
  if (vfdFault) return CMD_FAULT_RST;

  bool wantRun = pumpRunning && !overflowISR && !interlockActive;
  if (!wantRun) {
    if (etaValid && (etaWord & ETA_MASK) == ETA_RUN) {
      stoppingRamp = true;
      return CMD_DISABLE_OP;
    }
    if (stoppingRamp && etaValid && (etaWord & ETA_MASK) == ETA_SW_ON)
      return CMD_DISABLE_OP;
    stoppingRamp = false;
    return CMD_SHUTDOWN;
  }
  stoppingRamp = false;
  if (!etaValid) return CMD_SHUTDOWN;
  switch (etaWord & ETA_MASK) {
    case ETA_NST:    return CMD_SHUTDOWN;
    case ETA_RDY:
    case ETA_SW_ON:
    case ETA_RUN:    return CMD_ENABLE_OP;
    default:         return CMD_SHUTDOWN;
  }
}

// ── Non-blocking Modbus scheduler ────────────────────────────
void modbusTask(unsigned long now) {
  if (now - lastMbTx < MB_GAP_MS) return;

  uint16_t desiredCmd = computeVfdCommand();
  int  freqToSend = (int)rampedFreq;
  bool freqDue = (freqToSend != lastFreqSent);
  bool cmdDue  = (desiredCmd != lastCmdSent) || (now - lastCmdHb > 500);
  bool etaDue  = (now - lastEtaRead > 250);

  // Write reference before first RUN command
  if (freqDue && desiredCmd == CMD_ENABLE_OP &&
      lastCmdSent != CMD_ENABLE_OP) {
    if (node.writeSingleRegister(REG_FREQ_REF, freqToSend)
        == node.ku8MBSuccess) {
      lastFreqSent = freqToSend;
      Serial.printf("[%lu] LFR -> %.1f Hz\n", now, freqToSend / 10.0f);
    }
    lastMbTx = millis(); return;
  }

  for (uint8_t i = 0; i < 3; i++) {
    uint8_t s = (mbSlot + i) % 3;

    if (s == 0 && cmdDue) {
      if (node.writeSingleRegister(REG_CMD, desiredCmd)
          == node.ku8MBSuccess) {
        if (desiredCmd != lastCmdSent)
          Serial.printf("[%lu] CMD -> 0x%04X (%s)\n",
                        now, desiredCmd, cmdName(desiredCmd));
        lastCmdSent = desiredCmd;
        lastCmdHb   = now;
        if (desiredCmd == CMD_FAULT_RST) {
          lastCmdSent = 0xFFFF; vfdFault = false;
        }
      } else Serial.printf("[%lu] CMD FAILED\n", now);
      mbSlot = 1; lastMbTx = millis(); return;
    }

    if (s == 1 && freqDue) {
      if (node.writeSingleRegister(REG_FREQ_REF, freqToSend)
          == node.ku8MBSuccess)
        lastFreqSent = freqToSend;
      mbSlot = 2; lastMbTx = millis(); return;
    }

    if (s == 2 && etaDue) {
      static uint16_t lastEtaLogged = 0xFFFF;
      if (node.readHoldingRegisters(REG_ETA, 1) == node.ku8MBSuccess) {
        etaWord  = node.getResponseBuffer(0);
        etaValid = true;
        vfdFault = etaWord & ETA_FAULT_BIT;
        if (etaWord != lastEtaLogged) {
          Serial.printf("[%lu] ETA <- 0x%04X (%s)\n",
                        now, etaWord, etaName(etaWord));
          lastEtaLogged = etaWord;
        }
      } else etaValid = false;
      lastEtaRead = now; mbSlot = 0; lastMbTx = millis(); return;
    }
  }
}

// ── Setup ─────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== UOP Tank Level Controller v10 ===");
  Serial.println("HW-SPI OLED: D0->18 D1->23 RES->21 DC->22 CS->5");

  pinMode(PIN_DE,          OUTPUT); digitalWrite(PIN_DE, LOW);
  pinMode(PIN_BTN_SET,     INPUT_PULLUP);
  pinMode(PIN_BTN_START,   INPUT_PULLUP);
  pinMode(PIN_BTN_STOP,    INPUT_PULLUP);
  pinMode(PIN_SW_READY,    INPUT_PULLUP);
  pinMode(PIN_SW_AUTO_MAN, INPUT_PULLUP);
  pinMode(PIN_OVERFLOW,    INPUT_PULLUP);
  analogReadResolution(12);

  attachInterrupt(digitalPinToInterrupt(PIN_OVERFLOW), onOverflow, RISING);

  dbSet.init(PIN_BTN_SET);
  dbStart.init(PIN_BTN_START);
  dbStop.init(PIN_BTN_STOP);
  dbReady.init(PIN_SW_READY);
  dbMode.init(PIN_SW_AUTO_MAN);

  displayOk = initDisplay();
  if (displayOk) showSplash();

  preferences.begin("pid_data", false);
  float savedKp = preferences.getFloat("Kp", 0.0f);
  float savedKi = preferences.getFloat("Ki", 0.0f);
  manualGainsSet = (savedKp > 0.0f);
  if (manualGainsSet) { Kp = savedKp; Ki = savedKi; }

  currentMode = (digitalRead(PIN_SW_AUTO_MAN) == LOW)
                ? MODE_AUTO : MODE_MANUAL;

  Serial2.begin(MB_BAUD, SERIAL_8E1, PIN_RX, PIN_TX);
  node.begin(MB_SLAVE_ID, Serial2);
  node.preTransmission(preTransmit);
  node.postTransmission(postTransmit);
  node.writeSingleRegister(REG_CMD, CMD_FAULT_RST); delay(50);
  node.writeSingleRegister(REG_CMD, CMD_SHUTDOWN);  delay(50);
}

// ── SET button: returns int — avoids Arduino prototype clash ───
// BTN_NONE=0  BTN_SINGLE=1  BTN_DOUBLE=2  BTN_LONG=3
int readSetButton() {
  static unsigned long pressT = 0, relT = 0;
  static bool pressed = false, longFired = false;
  static int  clicks  = 0;

  bool cur = (dbSet.stableState == LOW);
  if (cur && !pressed) {
    pressT = millis(); pressed = true; longFired = false;
  } else if (!cur && pressed) {
    pressed = false;
    if (!longFired) { clicks++; relT = millis(); }
  }
  if (pressed && !longFired && millis() - pressT > LONGPRESS_MS) {
    longFired = true; clicks = 0; return BTN_LONG;
  }
  if (!pressed && clicks > 0 && millis() - relT > MULTICLICK_MS) {
    int e = (clicks == 1) ? BTN_SINGLE : BTN_DOUBLE;
    clicks = 0; return e;
  }
  return BTN_NONE;
}

// ── Main loop ─────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();

  // 1. Overflow ISR
  if (overflowISR) {
    pumpRunning = false; interlockActive = true;
    node.writeSingleRegister(REG_CMD, CMD_NST);
    Serial.printf("[%lu] !! OVERFLOW !! Pump killed.\n", now);
  }

  // 2. Debounce all inputs
  dbSet.update();
  dbStart.update(60);
  dbStop.update();
  dbReady.update(60);
  dbMode.update(60);

  int btnSet = readSetButton();

  // 3. Mode switch guard (blocked while running)
  OpMode hwMode = (dbMode.stableState == LOW) ? MODE_AUTO : MODE_MANUAL;
  if (hwMode != currentMode) {
    if (pumpRunning) {
      modeSwitchBlocked = true;
    } else {
      currentMode       = hwMode;
      modeSwitchBlocked = false;
      targetFreq        = 0;
      rampedFreq        = 0;
      menuState         = MENU_HIDDEN;
      potArmed          = false;
      integral          = 0;
      znState           = ZN_IDLE;
      znResultReady     = false;
      Serial.printf("[%lu] Mode -> %s\n", now,
                    currentMode == MODE_AUTO ? "AUTO" : "MANUAL");
    }
  } else modeSwitchBlocked = false;

  // 4. Ready switch
  isReadySwitchOn = (dbReady.stableState == LOW);

  // 5. Interlock management
  if (currentLevelPct >= OVERFLOW_HARD) interlockActive = true;
  if (currentLevelPct < 110.0f && !overflowISR) {
    interlockActive = false;
    overflowISR     = false;
  }

  bool hardStop = (!isReadySwitchOn || interlockActive || overflowISR);
  if (hardStop) {
    if (pumpRunning)
      Serial.printf("[%lu] HARD STOP rdy=%d ilk=%d ovf=%d\n",
                    now, isReadySwitchOn, interlockActive, (int)overflowISR);
    pumpRunning = false;
    if (currentMode == MODE_AUTO) {
      znState = ZN_IDLE; znResultReady = false; targetFreq = 0;
    }
  }

  // 6. Stop button (NC pulse: fires on release)
  if (dbStop.stopFired && pumpRunning) {
    pumpRunning = false;
    if (currentMode == MODE_AUTO) {
      znState = ZN_IDLE; znResultReady = false; targetFreq = 0;
    }
    Serial.printf("[%lu] STOP button\n", now);
  }

  // 7. Start button (NO falling edge latch)
  if (dbStart.fell && !hardStop &&
      menuState == MENU_HIDDEN && !pumpRunning) {
    pumpRunning = true;
    if (currentMode == MODE_AUTO) {
      Kp = 0; Ki = 0; integral = 0;
      znResultReady = false;
      znRawKp = znRawKi = znFinalKp = znFinalKi = 0;
      zn_L = 0; zn_R = 0;
      znState = ZN_DRAIN;
      Serial.printf("[%lu] AUTO START: ZN drain phase\n", now);
    }
    Serial.printf("[%lu] START latched\n", now);
  }

  // 8. SET button menu (manual only)
  if (currentMode == MODE_MANUAL && isReadySwitchOn) {
    if (btnSet == BTN_LONG) {
      if (pumpRunning && menuState == MENU_HIDDEN) {
        // Friendly interactive warning instead of silent ignore
        showMessage("Turn OFF the pump", "before SET !", 2500);
        Serial.printf("[%lu] SET blocked: pump running\n", now);
      }
      else if (!pumpRunning) {
        if (menuState == MENU_HIDDEN) {
          menuState = MENU_KP;
          KpEdit = 0; KiEdit = 0; potArmed = false;
        } else {
          menuState = MENU_HIDDEN;   // long press again = cancel
        }
      }
    }
    if (menuState != MENU_HIDDEN && btnSet == BTN_SINGLE) {
      if (menuState == MENU_KP) {
        Kp = KpEdit; menuState = MENU_KI; potArmed = false;
      } else {
        Ki = KiEdit;
        preferences.putFloat("Kp", Kp);
        preferences.putFloat("Ki", Ki);
        integral       = 0;
        manualGainsSet = true;
        menuState      = MENU_HIDDEN;
        showMessage("Gains saved!", "Kp & Ki updated", 2000);
        Serial.printf("Gains saved: Kp=%.2f Ki=%.3f\n", Kp, Ki);
      }
    }
  }

  // 9. Control loop (50 ms)
  if (now - lastControlTime >= 50) {
    float dt = (now - lastControlTime) / 1000.0f;
    lastControlTime = now;

    currentLevelPct = readLevelFiltered();
    int potVal = analogRead(PIN_MANUAL_FREQ);

    if (menuState != MENU_HIDDEN) {
      // Pot is Kp/Ki knob with zero-arm pickup
      if (!potArmed) {
        if (potVal < POT_ARM_THRESH) potArmed = true;
      } else {
        if (menuState == MENU_KP)
          KpEdit = roundf((potVal / 4095.0f) * KP_MAX * 10.0f)  / 10.0f;
        else
          KiEdit = roundf((potVal / 4095.0f) * KI_MAX * 100.0f) / 100.0f;
      }
      targetFreq = 0;
    }
    else if (currentMode == MODE_MANUAL) {
      presetFreq = map(potVal, 0, 4095, FREQ_MIN, FREQ_MAX);
      targetFreq = pumpRunning ? presetFreq : 0;
    }
    else if (!pumpRunning) {
      targetFreq = 0;
    }
    else {
      targetFreq = runZNStep(dt, currentLevelPct, now);
    }

    // Protective slew-rate ramp
    if (targetFreq <= 0 || !pumpRunning) {
      rampedFreq = 0;
    } else {
      if (rampedFreq < FREQ_MIN) rampedFreq = FREQ_MIN;
      float step = RAMP_HZ_PER_S * 10.0f * dt;
      if (rampedFreq < targetFreq)
        rampedFreq = min((float)targetFreq, rampedFreq + step);
      else if (rampedFreq > targetFreq)
        rampedFreq = max((float)targetFreq, rampedFreq - step);
    }
  }

  // 10. Modbus
  modbusTask(now);

  // 11. Anti-corruption register refresh (every 3 s)
  if (displayOk && now - lastRegRefresh >= 3000) {
    lastRegRefresh = now;
    refreshDisplayRegs();
  }

  // 12. Display (150ms stopped, 300ms running)
  unsigned long dispInterval = pumpRunning ? 300 : 150;
  if (now - lastDisplayTime >= dispInterval) {
    lastDisplayTime = now;
    if (!displayOk) {
      if (now - lastDispRetry > 2000) {
        lastDispRetry = now;
        displayOk = initDisplay();
      }
    }
    if (displayOk) updateDisplay();
  }
}

// ── Partial-update helpers ────────────────────────────────────
void drawLine(char* cache, const char* fresh,
              int x, int y, bool force) {
  if (force || strcmp(cache, fresh) != 0) {
    display.fillRect(x, y, 128, 9, SSD1306_BLACK);
    display.setCursor(x, y);
    display.print(fresh);
    strncpy(cache, fresh, 21);
    cache[21] = '\0';
  }
}

// Top region (0..16): BIG mode text or alert message
void drawTopRegion(bool force, bool blink) {
  char key[40];
  const char* eta = etaValid ? etaName(etaWord) : "----";

  if (overflowISR || interlockActive)  snprintf(key, 40, "OVF");
  else if (vfdFault)                   snprintf(key, 40, "FLT");
  else if (!isReadySwitchOn)           snprintf(key, 40, "NST");
  else if (modeSwitchBlocked)          snprintf(key, 40, "SWB%d", (int)blink);
  else snprintf(key, 40, "N%d%d%s", (int)currentMode, (int)pumpRunning, eta);

  if (!force && strcmp(key, dcache.topKey) == 0) return;
  strncpy(dcache.topKey, key, 39); dcache.topKey[39] = '\0';

  display.fillRect(0, 0, 128, 17, SSD1306_BLACK);
  display.setTextSize(1);

  if (overflowISR || interlockActive) {
    display.setCursor(0, 0); display.print("!! OVERFLOW LOCK !!");
    display.setCursor(0, 9); display.print("Drain below 110%");
  }
  else if (vfdFault) {
    display.setCursor(0, 0); display.print("!! VFD FAULT !!");
    display.setCursor(0, 9); display.print("Auto-resetting...");
  }
  else if (!isReadySwitchOn) {
    display.setCursor(0, 0); display.print("VFD DISABLED (nSt)");
    display.setCursor(0, 9); display.print("Turn READY switch ON");
  }
  else if (modeSwitchBlocked) {
    if (blink) {
      display.setCursor(0, 0); display.print("STOP PUMP FIRST TO");
      display.setCursor(0, 9); display.print("SWITCH THE MODE !");
    }
  }
  else {
    // BIG mode text for readability
    display.setTextSize(2);
    display.setCursor(0, 0);
    display.print(currentMode == MODE_MANUAL ? "MAN" : "AUTO");
    display.setTextSize(1);
    display.setCursor(66, 0);
    display.print(pumpRunning ? "[RUN]" : "[STOP]");
    display.setCursor(66, 9);
    display.print("VFD:");
    display.print(eta);
  }
  display.setTextSize(1);
}

void updateDisplay() {
  static bool first = true;
  bool blink = (millis() % 600 < 300);
  bool force = first;
  first = false;
  char buf[22], b1[22], b2[22];

  // ── Top region: big mode text / alerts ──
  drawTopRegion(force, blink);

  // ── Level line ──
  snprintf(buf, 22, "Lvl:%4.1f%% Tgt:%2.0f%%",
           currentLevelPct, TARGET_LEVEL);
  drawLine(dcache.levelLine, buf, 0, 19, force);

  // ── Frequency line ──
  if (currentMode == MODE_MANUAL &&
      !pumpRunning && menuState == MENU_HIDDEN)
    snprintf(buf, 22, "PRESET: %4.1f Hz     ", presetFreq / 10.0f);
  else if (currentMode == MODE_AUTO &&
           (znState == ZN_WAIT_L || znState == ZN_WAIT_R))
    snprintf(buf, 22, "ZN STEP:%4.1fHz      ", ZN_STEP_FREQ / 10.0f);
  else
    snprintf(buf, 22, "F:%4.1f->%4.1fHz     ",
             rampedFreq / 10.0f, targetFreq / 10.0f);
  drawLine(dcache.freqLine, buf, 0, 28, force);

  // ── Divider ──
  if (!dcache.lineDrawn || force) {
    display.drawLine(0, 38, 128, 38, SSD1306_WHITE);
    dcache.lineDrawn = true;
  }

  // ── Bottom block ──
  bool msgActive = (millis() < msgUntil);

  if (msgActive) {
    snprintf(b1, 22, "%s%s", blink ? "!" : " ", msgLine1);
    snprintf(b2, 22, " %s", msgLine2);
  }
  else if (menuState == MENU_KP) {
    snprintf(b1, 22, "%s", !potArmed
             ? (blink ? "TURN KNOB TO ZERO!" : "                  ")
             : "Kp: 0.0 to 10.0   ");
    snprintf(b2, 22, ">Kp: %.1f  (Set=next)", KpEdit);
  }
  else if (menuState == MENU_KI) {
    snprintf(b1, 22, "%s", !potArmed
             ? (blink ? "TURN KNOB TO ZERO!" : "                  ")
             : "Ki: 0.00 to 2.00  ");
    snprintf(b2, 22, ">Ki: %.2f (Set=save) ", KiEdit);
  }
  else if (currentMode == MODE_MANUAL) {
    if (!manualGainsSet) {
      snprintf(b1, 22, "%s", pumpRunning
               ? "Open loop running "
               : "Set freq,press STA");
      snprintf(b2, 22, "Hold SET 2s to tune ");
    } else {
      snprintf(b1, 22, "%s", pumpRunning
               ? "Knob = Freq LIVE  "
               : "Set freq,press STA");
      snprintf(b2, 22, "Kp:%.2f Ki:%.3f    ", Kp, Ki);
    }
  }
  else {
    // AUTO mode bottom
    switch (znState) {
      case ZN_IDLE:
        snprintf(b1, 22, "AUTO: Press START   ");
        snprintf(b2, 22, "ZN tunes on start   ");
        break;
      case ZN_DRAIN:
        snprintf(b1, 22, "ZN: Draining < %.0f%%  ", ZN_DRAIN_LEVEL);
        snprintf(b2, 22, "Lvl:%.1f%% pump off  ", currentLevelPct);
        break;
      case ZN_WAIT_L:
        snprintf(b1, 22, "ZN: Step 1 (->%.0f%%)", ZN_L_LEVEL);
        snprintf(b2, 22, "Lvl: %.1f%%          ", currentLevelPct);
        break;
      case ZN_WAIT_R:
        snprintf(b1, 22, "ZN: Step 2 (->%.0f%%)", ZN_R_LEVEL);
        snprintf(b2, 22, "L=%.2fs Lvl:%.1f%%  ", zn_L, currentLevelPct);
        break;
      case ZN_DONE:
        if (blink) {
          snprintf(b1, 22, "RECORD Kp=%.4f    ", znFinalKp);
          snprintf(b2, 22, "       Ki=%.4f    ", znFinalKi);
        } else {
          snprintf(b1, 22, "PI running (ZN done)");
          snprintf(b2, 22, "F:%4.1fHz tgt:%2.0f%% ",
                   rampedFreq / 10.0f, TARGET_LEVEL);
        }
        break;
    }
  }

  drawLine(dcache.botLine1, b1, 0, 42, force);
  drawLine(dcache.botLine2, b2, 0, 54, force);
  display.display();
}
