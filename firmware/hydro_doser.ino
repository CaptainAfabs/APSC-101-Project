/*
  Hydroponic Nutrient Balance System, Team 141 (APSC 101), Goodfarm Inc. strawberries
  Board: Arduino Mega 2560 + Adafruit Motor Shield V2 (I2C, address 0x60)

  Libraries (Library Manager):
    Adafruit Motor Shield V2 Library, Adafruit SSD1306, Adafruit GFX, Servo (built in), EEPROM (built in)

  Mixing assembly: stir bar, servo (Spindexer) dispenser, TDS probe, pH probe, level sensors
  Outputs:  M1 stir motor, M2 peristaltic pump (baking soda, raises pH),
            M3 diaphragm pump (sends liquid through the DI resin),
            M4 submersible pump (takes liquid out of the mixing assembly)

  RUN ORDER
    1 SENSORS   stir bar OFF, 6 s settle, read TDS and pH of the water in the mixing assembly
    2 If either is out of band: stir bar ON, servo dose (TDS low) or baking soda pulse (pH low),
      keep stirring, stir bar OFF, back to step 1 (up to MAX_CYCLES).
      If TDS is above band the liquid goes straight to the pumping steps to be pulled through the resin.
    3 When TDS and pH are both in band, all the pumping: submersible pump empties the mixing
      assembly (fixed time with one sensor), then the diaphragm pump sends it through the resin.
    4 DONE. Set AUTO_REPEAT to true to start again at step 1.

  REQUIREMENT HOOKS (team portfolio RTM)
    R1  TDS two point calibration saved in EEPROM, band check
    R2  pH two point calibration (pH 4 and 7), band 5.8 to 6.2, dosing hard stop at 6.5
    R3  TDS logged before and after resin contact, drop shown on the OLED (Test T10)
    R4  level sensor: pumps stop at the sensor height, no overflow (Test T7)
    R5  submersible pump empties the mixing assembly for a fixed time with one sensor (Test T8)
    R8  rise per dose and total rise after two doses logged against 390 ppm +/- 10% (Tests T1, T2)
    R9  one button ESTOP stops every actuator at any stage, stage logged (Test T9)
    R10 cycle time logged against 215 s (Test T8)

  PIN MAP
    A0 TDS signal   A1 pH signal   D9 servo   D2 button (to GND)
    D4 the one non contact level sensor (liquid at the sensor height, overflow limit), debounced
    D5 level LOW sensor, unused with one sensor (HAVE_LOW_SENSOR is false)
    D6 optional DS18B20 temperature (USE_DS18B20)
    SDA 20 / SCL 21 OLED (0x3C) and motor shield (0x60)

  SERIAL (115200 baud, send with newline, only while READY or DONE)
    ph4          save pH 4 buffer voltage        ph7          save pH 7 buffer voltage
    tds1 <ppm>   first TDS calibration point     tds2 <ppm>   second point, calculates and saves
    show         print calibration               reset        back to the code defaults
  The run log prints as CSV for the verification tables.

  Power the motors and pumps from the shield EXT_PWR terminal with a separate supply, common ground.
  A software ESTOP cannot cut power if the Arduino hangs: the watchdog resets the board, and a latching
  switch in series with the motor supply is still safer if the course allows it.
  Mega 2560 note: some old bootloaders do not recover from a watchdog reset, set USE_WATCHDOG to false
  if the board will not restart.
*/

#include <Wire.h>
#include <Servo.h>
#include <EEPROM.h>
#include <avr/wdt.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <Adafruit_MotorShield.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define USE_WATCHDOG 1
// #define USE_DS18B20 1          // uncomment with OneWire and DallasTemperature libraries installed
#ifdef USE_DS18B20
#include <OneWire.h>
#include <DallasTemperature.h>
OneWire oneWire(6);
DallasTemperature tempProbe(&oneWire);
#endif

// ---------------------------------------------------------------- pins
const uint8_t PIN_TDS        = A0;
const uint8_t PIN_PH         = A1;
const uint8_t PIN_SERVO      = 9;
const uint8_t PIN_BUTTON     = 2;
const uint8_t PIN_LEVEL_HIGH = 4;
const uint8_t PIN_LEVEL_LOW  = 5;
const bool LEVEL_ACTIVE_HIGH = true;    // sensor output reads HIGH when liquid is present
const bool HAVE_LOW_SENSOR   = false;   // one non contact sensor only: pump out runs a fixed time, no empty check
const unsigned long LEVEL_DEBOUNCE_MS = 500UL;   // a reading must hold this long before it counts (sloshing, bubbles)

// ---------------------------------------------------------------- targets
const float TDS_TAP_BASELINE = 170.0;   // ppm, expected tap water, used for a sanity warning
const float TDS_MIN          = 585.0;
const float TDS_MAX          = 715.0;
const float PPM_PER_DOSE     = 195.0;   // 390 ppm in 2 doses, replace with the spoon test result (T1)
const float R8_TARGET_RISE   = 390.0;   // ppm after two doses
const float R8_TOLERANCE     = 0.10;    // 10 percent
const uint8_t MAX_DOSES      = 4;

const float PH_MIN           = 5.8;
const float PH_MAX           = 6.2;
const float PH_HARD_STOP     = 6.5;
const uint8_t MAX_PH_PULSES  = 8;

// ---------------------------------------------------------------- timing (ms), sized so a two dose cycle is near 215 s
const unsigned long CYCLE_TARGET_MS = 215000UL;
const unsigned long SETTLE_MS       = 6000UL;
const unsigned long NUTRIENT_MIX_MS = 40000UL;
const unsigned long PH_MIX_MS       = 20000UL;
const unsigned long PH_PULSE_MS     = 2000UL;   // peristaltic run per pulse (6 mg/mL baking soda stock)
const unsigned long PUMPOUT_MAX_MS  = 30000UL;  // limit for pump out
const unsigned long PUMPOUT_RUNON_MS = 3000UL;  // keep pumping after the low sensor goes dry
const unsigned long RESIN_MS        = 30000UL;
const unsigned long MAX_RUN_MS      = 30UL * 60UL * 1000UL;
const uint8_t MAX_CYCLES            = 6;
const bool AUTO_REPEAT              = false;

// ---------------------------------------------------------------- servo (Spindexer)
const uint8_t SERVO_LOAD_DEG  = 20;
const uint8_t SERVO_DROP_DEG  = 110;
const unsigned long SERVO_SWING_MS = 300UL;
const uint8_t SERVO_SHAKES    = 4;            // wiggles so clumped Miracle Gro leaves the bore
const uint8_t SERVO_SHAKE_DEG = 8;
const unsigned long SERVO_SHAKE_MS = 150UL;

// ---------------------------------------------------------------- calibration (EEPROM backed)
const float ADC_VREF = 5.0;
const float TEMP_DEFAULT_C = 25.0;
const uint8_t N_CHECK = 30, N_LIVE = 9;

struct Cal { uint16_t magic; float v4, v7, tdsA, tdsB; };
const uint16_t CAL_MAGIC = 0xA141;
const float V4_DEFAULT = 1.815;         // your pH 4 buffer reading
const float V7_DEFAULT = 1.276;         // your pH 7 buffer reading
Cal cal = { CAL_MAGIC, V4_DEFAULT, V7_DEFAULT, 1.0, 0.0 };   // tdsA, tdsB: ppm = A * curve + B
float tdsPt1Known = 0, tdsPt1Raw = 0; bool tdsPt1Set = false;

void loadCal() { Cal c; EEPROM.get(0, c); if (c.magic == CAL_MAGIC && c.v4 != c.v7) cal = c; }
void saveCal() { cal.magic = CAL_MAGIC; EEPROM.put(0, cal); }

// ---------------------------------------------------------------- hardware
Adafruit_MotorShield shield = Adafruit_MotorShield();
Adafruit_DCMotor *mStir   = shield.getMotor(1);
Adafruit_DCMotor *mPhPump = shield.getMotor(2);
Adafruit_DCMotor *mResin  = shield.getMotor(3);
Adafruit_DCMotor *mOut    = shield.getMotor(4);
Servo dispenser;
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
const uint8_t SPD_STIR = 160, SPD_PH = 200, SPD_RESIN = 255, SPD_OUT = 255;

// ---------------------------------------------------------------- state
enum State : uint8_t { S_IDLE, S_CHECK, S_DOSE, S_PHPULSE, S_STIR, S_PUMPOUT, S_RESIN, S_DONE, S_ESTOP };
State state = S_IDLE;
unsigned long stateStart = 0, stateLen = 0, runStart = 0, mixMs = 0, dryAt = 0;
const char *message = "";
char msgBuf[24];

uint8_t cycleNo = 0, doses = 0, phPulses = 0;
float tds = 0, ph = 0, tempC = TEMP_DEFAULT_C;
float tdsBaseline = 0, tdsBeforeDose = 0, tdsPre = 0, tdsPost = 0;
bool pumpCorrecting = false, r8Logged = false, firstCheck = true, resinDone = false;
bool stirOn = false, phPumpOn = false, resinOn = false, outOn = false;
int lastTdsRaw = 0, lastPhRaw = 0;
uint8_t badTds = 0, badPh = 0;

uint8_t servoStep = 0, shakeCount = 0;
unsigned long servoT = 0;

volatile bool pressFlag = false;
volatile unsigned long lastPressMs = 0;
void onButton() { unsigned long n = millis(); if (n - lastPressMs > 250) { pressFlag = true; lastPressMs = n; } }

// ---------------------------------------------------------------- outputs
void setStir(bool on)   { stirOn = on;   if (on) { mStir->setSpeed(SPD_STIR);   mStir->run(FORWARD); }   else mStir->run(RELEASE); }
void setPhPump(bool on) { phPumpOn = on; if (on) { mPhPump->setSpeed(SPD_PH);   mPhPump->run(FORWARD); } else mPhPump->run(RELEASE); }
void setResin(bool on)  { resinOn = on;  if (on) { mResin->setSpeed(SPD_RESIN); mResin->run(FORWARD); }  else mResin->run(RELEASE); }
void setOut(bool on)    { outOn = on;    if (on) { mOut->setSpeed(SPD_OUT);     mOut->run(FORWARD); }    else mOut->run(RELEASE); }
void allOff() { setStir(false); setPhPump(false); setResin(false); setOut(false); dispenser.write(SERVO_LOAD_DEG); }

// ---------------------------------------------------------------- level sensors (R4, R5)
bool lvlHighStable = false, lvlLowStable = true, lvlHighRaw = false, lvlLowRaw = true;
unsigned long lvlHighSince = 0, lvlLowSince = 0;
void updateLevels() {                       // call every pass: a change only counts after LEVEL_DEBOUNCE_MS
  unsigned long now = millis();
  bool h = digitalRead(PIN_LEVEL_HIGH); if (!LEVEL_ACTIVE_HIGH) h = !h;
  if (h != lvlHighRaw) { lvlHighRaw = h; lvlHighSince = now; }
  if (now - lvlHighSince >= LEVEL_DEBOUNCE_MS) lvlHighStable = lvlHighRaw;
  if (HAVE_LOW_SENSOR) {
    bool l = digitalRead(PIN_LEVEL_LOW); if (!LEVEL_ACTIVE_HIGH) l = !l;
    if (l != lvlLowRaw) { lvlLowRaw = l; lvlLowSince = now; }
    if (now - lvlLowSince >= LEVEL_DEBOUNCE_MS) lvlLowStable = lvlLowRaw;
  }
}
bool levelHigh() { return lvlHighStable; }
bool levelLow()  { return HAVE_LOW_SENSOR ? lvlLowStable : true; }

// ---------------------------------------------------------------- sensors
int medianRead(uint8_t pin, uint8_t n) {
  int v[N_CHECK];
  for (uint8_t i = 0; i < n; i++) { v[i] = analogRead(pin); delay(3); }
  for (uint8_t i = 1; i < n; i++) { int k = v[i]; int j = i - 1; while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; } v[j + 1] = k; }
  return v[n / 2];
}

void readTemperature() {
#ifdef USE_DS18B20
  tempProbe.requestTemperatures();
  float t = tempProbe.getTempCByIndex(0);
  if (t > -50 && t < 100) tempC = t;
#endif
}

float readTDS(uint8_t n) {
  lastTdsRaw = medianRead(PIN_TDS, n);
  float volt = lastTdsRaw * ADC_VREF / 1023.0;
  float vc = volt / (1.0 + 0.02 * (tempC - 25.0));
  float raw = (133.42 * vc * vc * vc - 255.86 * vc * vc + 857.39 * vc) * 0.5;   // DFRobot style curve
  float ppm = cal.tdsA * raw + cal.tdsB;
  return ppm < 0 ? 0 : ppm;
}

float readPH(uint8_t n) {
  lastPhRaw = medianRead(PIN_PH, n);
  float volt = lastPhRaw * ADC_VREF / 1023.0;
  float slope = (4.0 - 7.0) / (cal.v4 - cal.v7);        // pH per volt from your two buffers
  return 7.0 + slope * (volt - cal.v7);
}

// ---------------------------------------------------------------- servo (nonblocking)
bool servoSequence() {
  unsigned long now = millis();
  switch (servoStep) {
    case 0: dispenser.write(SERVO_DROP_DEG); servoT = now; shakeCount = 0; servoStep = 1; break;
    case 1: if (now - servoT >= SERVO_SWING_MS) { servoStep = 2; servoT = now; } break;
    case 2:
      if (shakeCount >= SERVO_SHAKES * 2) { dispenser.write(SERVO_DROP_DEG); servoStep = 3; servoT = now; }
      else if (now - servoT >= SERVO_SHAKE_MS) {
        dispenser.write(SERVO_DROP_DEG - ((shakeCount % 2) ? 0 : SERVO_SHAKE_DEG)); shakeCount++; servoT = now;
      }
      break;
    case 3: if (now - servoT >= SERVO_SWING_MS) { dispenser.write(SERVO_LOAD_DEG); servoStep = 4; servoT = now; } break;
    case 4: if (now - servoT >= SERVO_SWING_MS + 200) { servoStep = 0; return true; } break;
  }
  return false;
}

// ---------------------------------------------------------------- names and log
const char *stateName() {
  switch (state) {
    case S_IDLE: return "READY";   case S_CHECK: return "CHECK";     case S_DOSE: return "DOSE NUTRIENT";
    case S_PHPULSE: return "DOSE PH"; case S_STIR: return "STIR";    case S_PUMPOUT: return "PUMP OUT";
    case S_RESIN: return "RESIN";  case S_DONE: return "DONE";       case S_ESTOP: return "ESTOP";
  }
  return "";
}
const char *stageTag() {                    // no spaces, for the CSV
  switch (state) {
    case S_IDLE: return "READY";   case S_CHECK: return "CHECK";     case S_DOSE: return "DOSE";
    case S_PHPULSE: return "PHPULSE"; case S_STIR: return "STIR";    case S_PUMPOUT: return "PUMPOUT";
    case S_RESIN: return "RESIN";  case S_DONE: return "DONE";       case S_ESTOP: return "ESTOP";
  }
  return "";
}

// CSV: seconds,cycle,stage,TDS,pH,levelHigh,levelLow,event
void logEvent(const char *ev) {
  Serial.print((millis() - runStart) / 1000.0, 1); Serial.print(',');
  Serial.print(cycleNo); Serial.print(','); Serial.print(stageTag()); Serial.print(',');
  Serial.print(tds, 0); Serial.print(','); Serial.print(ph, 2); Serial.print(',');
  Serial.print(levelHigh()); Serial.print(','); Serial.print(levelLow()); Serial.print(',');
  Serial.println(ev);
}
void logNum(const char *ev, float v) {
  Serial.print((millis() - runStart) / 1000.0, 1); Serial.print(',');
  Serial.print(cycleNo); Serial.print(','); Serial.print(stageTag()); Serial.print(',');
  Serial.print(tds, 0); Serial.print(','); Serial.print(ph, 2); Serial.print(',');
  Serial.print(levelHigh()); Serial.print(','); Serial.print(levelLow()); Serial.print(',');
  Serial.print(ev); Serial.print(' '); Serial.println(v, 1);
}

void enter(State s, unsigned long len = 0) { state = s; stateStart = millis(); stateLen = len; }

void halt(const char *why) {                // R9: every actuator off at once, stage recorded
  allOff();
  Serial.print(F("HALT,")); Serial.print(why); Serial.print(F(",stage=")); Serial.print(stageTag());
  Serial.print(F(",t=")); Serial.print((millis() - runStart) / 1000.0, 1);
  Serial.print(F(",outputs_off=")); Serial.println(!(stirOn || phPumpOn || resinOn || outOn));
  message = why; enter(S_ESTOP);
}

void finish(const char *txt) {
  allOff();
  unsigned long secs = (millis() - runStart) / 1000UL;
  if (resinDone) snprintf(msgBuf, sizeof(msgBuf), "%s %lus DROP %d", txt, secs, (int)(tdsPre - tdsPost));
  else           snprintf(msgBuf, sizeof(msgBuf), "%s %lus", txt, secs);
  message = msgBuf;
  logNum("CYCLE_SECONDS", secs);              // R10
  Serial.print(F("R10 target 215 s, ")); Serial.println(secs <= (CYCLE_TARGET_MS / 1000UL) * 11 / 10 ? F("PASS") : F("FAIL"));
  logEvent(txt);
  enter(S_DONE);
}

// ---------------------------------------------------------------- display (live)
void drawDisplay() {
  unsigned long now = millis();
  oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
  oled.setCursor(0, 0); oled.print(stateName());
  if (stateLen > 0 && (state == S_CHECK || state == S_DOSE || state == S_PHPULSE || state == S_STIR || state == S_PUMPOUT || state == S_RESIN)) {
    long left = (long)(stateLen - (now - stateStart)) / 1000L; if (left < 0) left = 0;
    oled.print(' '); oled.print(left); oled.print('s');
  }
  unsigned long t = (state == S_IDLE) ? 0 : (now - runStart) / 1000UL;
  oled.setCursor(92, 0); oled.print(t / 60); oled.print(':'); if (t % 60 < 10) oled.print('0'); oled.print(t % 60);
  oled.drawLine(0, 9, 127, 9, SSD1306_WHITE);
  oled.setCursor(0, 12); oled.print("TDS "); oled.print(tds, 0); oled.print(" ppm "); oled.print((int)TDS_MIN); oled.print('/'); oled.print((int)TDS_MAX);
  oled.setCursor(0, 22); oled.print("pH  "); oled.print(ph, 2); oled.print("     "); oled.print(PH_MIN, 1); oled.print('/'); oled.print(PH_MAX, 1);
  oled.setCursor(0, 32); oled.print('C'); oled.print(cycleNo); oled.print('/'); oled.print(MAX_CYCLES);
  oled.print(" D"); oled.print(doses); oled.print(" P"); oled.print(phPulses);
  oled.print(" LV:"); oled.print(levelHigh() ? "HI" : (levelLow() ? "OK" : "LO"));
  oled.setCursor(0, 42);
  oled.print(stirOn ? "STIR " : "     "); oled.print(phPumpOn ? "BASE " : "     "); oled.print(outOn ? "OUT " : "    "); oled.print(resinOn ? "RESIN" : "");
  oled.setCursor(0, 54);
  if (state == S_ESTOP)     { oled.print(message); oled.print(" HOLD 2s"); }
  else if (state == S_IDLE) oled.print("Press to START");
  else if (state == S_DONE) oled.print(message);
  else                      oled.print("Press = ESTOP");
  oled.display();
}

// ---------------------------------------------------------------- cycle logic
void startRun() {
  cycleNo = 1; doses = 0; phPulses = 0; servoStep = 0; message = "";
  r8Logged = false; firstCheck = true; resinDone = false; pumpCorrecting = false;
  badTds = badPh = 0; runStart = millis();
  Serial.println(F("seconds,cycle,stage,tds_ppm,ph,level_high,level_low,event"));
  logEvent("START");
  setStir(false);
  enter(S_CHECK, SETTLE_MS);
}

void startPumping(bool correcting) {        // submersible pump first, resin second
  pumpCorrecting = correcting; tdsPre = tds; resinDone = false;
  setStir(false); setOut(true); dryAt = 0;
  logNum(correcting ? "PUMP_OUT_FOR_RESIN_TDS_HIGH tds_pre" : "PUMP_OUT tds_pre", tdsPre);
  enter(S_PUMPOUT, PUMPOUT_MAX_MS);
}

void decide() {                              // result of step 1
  tds = readTDS(N_CHECK); ph = readPH(N_CHECK);
  if (HAVE_LOW_SENSOR && !levelLow()) { halt("NO WATER"); return; }
  if (ph >= PH_HARD_STOP) { halt("PH OVER 6.5"); return; }
  logEvent("CHECK");

  if (firstCheck) {
    firstCheck = false; tdsBaseline = tds;
    if (tds > TDS_TAP_BASELINE * 2.5) logNum("WARN_TDS_HIGH_AT_START_vs_170", tds);
  } else if (doses > 0 && tdsBeforeDose >= 0) {                     // R8: what the last dose did
    logNum("DOSE_RISE_PPM", tds - tdsBeforeDose);
    tdsBeforeDose = -1;
  }
  if (doses == 2 && !r8Logged) {                                    // R8: two doses give 390 ppm +/- 10%
    r8Logged = true;
    float rise = tds - tdsBaseline;
    logNum("R8_TOTAL_RISE_AFTER_2_DOSES", rise);
    Serial.println((rise >= R8_TARGET_RISE * (1 - R8_TOLERANCE) && rise <= R8_TARGET_RISE * (1 + R8_TOLERANCE)) ? F("R8 PASS") : F("R8 FAIL"));
  }

  bool tdsOk = (tds >= TDS_MIN && tds <= TDS_MAX);
  bool phOk  = (ph >= PH_MIN && ph <= PH_MAX);
  if (tdsOk && phOk) { startPumping(false); return; }               // water meets the set values: do all the pumping
  if (cycleNo > MAX_CYCLES) { finish("NOT IN BAND"); return; }      // never pump out wrong water as if it were good

  if (tds > TDS_MAX) { startPumping(true); return; }                // too strong: through the resin, then check again

  bool canDose  = (tds < TDS_MIN && doses < MAX_DOSES && tds + PPM_PER_DOSE <= TDS_MAX);
  bool canPulse = (ph < PH_MIN && phPulses < MAX_PH_PULSES);
  if (!canDose && !canPulse) { finish("CANNOT FIX"); return; }

  setStir(true);                                                    // something is wrong: stir bar on
  if (canDose) { tdsBeforeDose = tds; servoStep = 0; mixMs = NUTRIENT_MIX_MS; logEvent("DOSE_START"); enter(S_DOSE); }
  else { phPulses++; mixMs = PH_MIX_MS; setPhPump(true); logEvent("PH_PULSE_START"); enter(S_PHPULSE, PH_PULSE_MS); }
}

// ---------------------------------------------------------------- serial calibration (READY or DONE only)
void handleCommand(char *c) {
  if (!strcmp(c, "ph4"))      { cal.v4 = medianRead(PIN_PH, N_CHECK) * ADC_VREF / 1023.0; saveCal(); Serial.print(F("v4 saved ")); Serial.println(cal.v4, 3); }
  else if (!strcmp(c, "ph7")) { cal.v7 = medianRead(PIN_PH, N_CHECK) * ADC_VREF / 1023.0; saveCal(); Serial.print(F("v7 saved ")); Serial.println(cal.v7, 3); }
  else if (!strncmp(c, "tds1 ", 5) || !strncmp(c, "tds2 ", 5)) {
    float known = atof(c + 5);
    float a = cal.tdsA, b = cal.tdsB; cal.tdsA = 1.0; cal.tdsB = 0.0;   // capture the uncalibrated curve value
    float raw = readTDS(N_CHECK); cal.tdsA = a; cal.tdsB = b;
    if (c[3] == '1') { tdsPt1Known = known; tdsPt1Raw = raw; tdsPt1Set = true; Serial.println(F("tds point 1 stored, now tds2")); }
    else if (tdsPt1Set && raw != tdsPt1Raw) {
      cal.tdsA = (known - tdsPt1Known) / (raw - tdsPt1Raw); cal.tdsB = tdsPt1Known - cal.tdsA * tdsPt1Raw; saveCal();
      Serial.print(F("tds cal saved A=")); Serial.print(cal.tdsA, 4); Serial.print(F(" B=")); Serial.println(cal.tdsB, 2);
    } else Serial.println(F("run tds1 first with a different solution"));
  }
  else if (!strcmp(c, "show"))  { Serial.print(F("v4 ")); Serial.print(cal.v4, 3); Serial.print(F(" v7 ")); Serial.print(cal.v7, 3);
                                  Serial.print(F(" tdsA ")); Serial.print(cal.tdsA, 4); Serial.print(F(" tdsB ")); Serial.println(cal.tdsB, 2); }
  else if (!strcmp(c, "reset")) { cal.v4 = V4_DEFAULT; cal.v7 = V7_DEFAULT; cal.tdsA = 1.0; cal.tdsB = 0.0; saveCal(); Serial.println(F("defaults restored")); }
  else Serial.println(F("commands: ph4 ph7 tds1 <ppm> tds2 <ppm> show reset"));
}

void pollSerial() {
  static char buf[20]; static uint8_t n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (n > 0) { buf[n] = 0; if (state == S_IDLE || state == S_DONE) handleCommand(buf); n = 0; } }
    else if (n < sizeof(buf) - 1) buf[n++] = ch;
  }
}

// ---------------------------------------------------------------- Arduino
void setup() {
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_LEVEL_HIGH, INPUT);
  pinMode(PIN_LEVEL_LOW, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_BUTTON), onButton, FALLING);
  Serial.begin(115200);
  Wire.begin();
  shield.begin();
  dispenser.attach(PIN_SERVO);
  allOff();
  loadCal();
#ifdef USE_DS18B20
  tempProbe.begin();
#endif
  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) Serial.println(F("OLED not found"));
  readTemperature();
  lvlHighRaw = lvlHighStable = (LEVEL_ACTIVE_HIGH ? digitalRead(PIN_LEVEL_HIGH) : !digitalRead(PIN_LEVEL_HIGH));
  tds = readTDS(N_LIVE); ph = readPH(N_LIVE);
  pressFlag = false;                    // a run starts only from a new push
  enter(S_IDLE);
  drawDisplay();
#if USE_WATCHDOG
  wdt_enable(WDTO_4S);
#endif
}

void loop() {
#if USE_WATCHDOG
  wdt_reset();
#endif
  updateLevels();
  unsigned long now = millis();
  bool running = (state != S_IDLE && state != S_DONE && state != S_ESTOP);

  // ---- button, every pass
  if (pressFlag) {
    pressFlag = false;
    if (state == S_IDLE || state == S_DONE) startRun();
    else if (state != S_ESTOP) halt("ESTOP");
  }
  if (state == S_ESTOP && digitalRead(PIN_BUTTON) == LOW) {
    unsigned long t0 = millis();
    while (digitalRead(PIN_BUTTON) == LOW && millis() - t0 < 2000UL) {
#if USE_WATCHDOG
      wdt_reset();
#endif
      delay(10);
    }
    if (digitalRead(PIN_BUTTON) == LOW) {
      while (digitalRead(PIN_BUTTON) == LOW) {
#if USE_WATCHDOG
        wdt_reset();
#endif
        delay(10);
      }
      pressFlag = false; message = ""; enter(S_IDLE);
    }
  }

  pollSerial();
  running = (state != S_IDLE && state != S_DONE && state != S_ESTOP);
  if (running && now - runStart > MAX_RUN_MS) halt("TIMEOUT");

  // ---- R4: never overflow, stop whatever is adding liquid when the high sensor trips
  if (running && levelHigh() && (phPumpOn || resinOn)) halt("OVERFLOW");

  // ---- live sensors twice a second, with fault checks
  static unsigned long lastLive = 0;
  if (state != S_ESTOP && now - lastLive >= 500UL) {
    lastLive = now;
    readTemperature();
    tds = readTDS(N_LIVE); ph = readPH(N_LIVE);
    if (running) {
      badTds = (lastTdsRaw > 1018 || tds > 2000.0) ? badTds + 1 : 0;
      badPh  = (lastPhRaw < 5 || lastPhRaw > 1018 || ph < 0.0 || ph > 14.0) ? badPh + 1 : 0;
      if (badTds >= 6) halt("TDS PROBE");
      else if (badPh >= 6) halt("PH PROBE");
      else if (ph >= PH_HARD_STOP && (phPumpOn || state == S_STIR)) halt("PH OVER 6.5");
    }
  }

  // ---- state machine
  switch (state) {
    case S_IDLE: case S_DONE: case S_ESTOP: break;

    case S_CHECK:                                   // 1 SENSORS
      if (now - stateStart >= SETTLE_MS) decide();
      break;

    case S_DOSE:                                    // 2 stir on, nutrient dose
      if (servoSequence()) { doses++; enter(S_STIR, mixMs); }
      break;

    case S_PHPULSE:                                 // 2 stir on, pH pulse
      if (now - stateStart >= PH_PULSE_MS) { setPhPump(false); logEvent("PH_PULSE_END"); enter(S_STIR, mixMs); }
      break;

    case S_STIR:                                    // 2 keep stirring, then back to sensors
      if (now - stateStart >= stateLen) { setStir(false); cycleNo++; enter(S_CHECK, SETTLE_MS); }
      break;

    case S_PUMPOUT:                                 // 3 submersible pump empties the mixing assembly (R5)
      if (HAVE_LOW_SENSOR) {
        if (!levelLow() && dryAt == 0) dryAt = now;
        if ((dryAt != 0 && now - dryAt >= PUMPOUT_RUNON_MS) || now - stateStart >= PUMPOUT_MAX_MS) {
          if (dryAt == 0) logEvent("WARN_PUMPOUT_TIMEOUT_NOT_EMPTY");
          setOut(false); logEvent("PUMP_OUT_END"); setResin(true); enter(S_RESIN, RESIN_MS);
        }
      } else if (now - stateStart >= PUMPOUT_MAX_MS) { setOut(false); setResin(true); enter(S_RESIN, RESIN_MS); }
      break;

    case S_RESIN:                                   // 3 diaphragm pump through the resin (R3)
      if (now - stateStart >= RESIN_MS) {
        setResin(false);
        tdsPost = readTDS(N_CHECK); resinDone = true;
        logNum("RESIN_TDS_BEFORE", tdsPre); logNum("RESIN_TDS_AFTER", tdsPost); logNum("RESIN_TDS_DROP", tdsPre - tdsPost);
        tds = tdsPost;
        if (pumpCorrecting) { cycleNo++; pumpCorrecting = false; enter(S_CHECK, SETTLE_MS); }
        else if (AUTO_REPEAT) { cycleNo = 1; doses = 0; phPulses = 0; firstCheck = true; r8Logged = false; enter(S_CHECK, SETTLE_MS); }
        else finish("PUMPING DONE");
      }
      break;
  }

  static unsigned long lastDraw = 0;
  if (now - lastDraw >= 250UL) { lastDraw = now; drawDisplay(); }
}
