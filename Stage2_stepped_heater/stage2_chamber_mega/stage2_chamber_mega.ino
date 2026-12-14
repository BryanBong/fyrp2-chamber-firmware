/*
 * stage2_chamber_mega.ino  -  climate chamber controller, Stage 2 (stepped MOS heater)
 * Board: Arduino Mega 2560. Library: "Sensirion I2C SHT3x" (installs Sensirion Core).
 * Serial: 115200 baud. Built from chamber_vsweep_r5 (3 Oct 2026), used for M1; behaviour unchanged
 * apart from the settings being gathered into one block.
 *
 * Steps the chamber through the T/RH conditions in USER SETTINGS. Each condition
 * settles (stability test, at most SETTLE_TIMEOUT) and is then recorded while
 * the PC logger (run_logger.py, STEPPED_HEATER = True) steps the Uno's sensor
 * heater 4.0 -> 5.0 V. When the sweep is done the logger sends 'a' and the
 * next condition starts. RECORD_DURATION is only a cap.
 *
 * Hardware: SHT85 on I2C (SDA 20, SCL 21), chamber heater on heaterPin, humidifier
 * power relay on powerPin (COM-NO) and mode-button relay on relayPin.
 *
 * Control: heater by PI with a 20 s time-proportioning window; humidity by a
 * self-calibrating PI on the burst duty of 30 s mist cycles (one 5 s calibration
 * burst at each new temperature). Mist is stopped by cutting the humidifier power.
 *
 * Safety: heater off on any sensor error or above T_ABS_MAX; 8 s watchdog, after a
 * watchdog reset the board holds safe (heater off, mist off); humidity stop at
 * RH_ABORT_CEILING (lifts by itself once RH falls, at most 3 times a run); humidity
 * failsafe heats (to at most FS_HEAT_MAX_C) and then pauses until 'r'; at the end
 * the last temperature is held with no mist for DRYDOWN_MS, then the heater is off.
 *
 * Serial commands (type in the PC logger, then Enter):
 *   a  end this recording (sent by the PC logger after each heater sweep)
 *   n  skip to the next condition (while settling or recording)
 *   r  resume after a humidity-failsafe pause
 *
 * Output: one data line a second, columns announced by a "# COLUMNS" line, plus
 * event lines starting with "# " (CONFIG, SETTLE, REC, REC_DONE, SKIP, ALERT, ...).
 */

#include <Arduino.h>
#include <Wire.h>
#include <SensirionI2cSht3x.h>
#include <math.h>
#include <avr/wdt.h>

// ============================ USER SETTINGS ================================
// Everything normally changed between sessions is in this block. Upload the
// sketch again after any change. The rest of the file should not need editing.

// --- Wiring (Arduino Mega pins) ---
const int  relayPin  = 7;    // humidifier mode-button relay (momentary press)
const int  heaterPin = 5;    // chamber heater relay / SSR / MOSFET
const int  powerPin  = 9;    // humidifier power relay, wired COM-NO
const bool POWER_RELAY_ACTIVE_HIGH = false;   // false: the power relay module switches on when IN is LOW

// --- Conditions: T (C) and RH (%) pairs, run in this order. Keep T rising:
//     the chamber has a heater but no cooling. Any number of pairs. ---
const float COND_T[]  = {25.0, 25.0, 25.0, 25.0, 30.0, 30.0, 30.0, 30.0,
                         35.0, 35.0, 35.0, 35.0, 40.0, 40.0, 40.0, 40.0,
                         45.0, 45.0, 45.0, 45.0};
const float COND_RH[] = {50.0, 60.0, 70.0, 80.0, 50.0, 60.0, 70.0, 80.0,
                         50.0, 60.0, 70.0, 80.0, 50.0, 60.0, 70.0, 80.0,
                         50.0, 60.0, 70.0, 80.0};
const int   START_COND = 1;          // first condition to run (1-based); raise it to restart part-way
const bool  CONTINUE_ON_HUM_STOP = true; // true: a humidity stop cuts the mist but the
                                        // conditions and recordings carry on

// --- Optional reference block before the list (logged as cond 0) ---
const float REF_TEMP = 25.0, REF_RH = 60.0;
const bool  REF_BLOCK_FIRST = false; // true: settle and record REF_TEMP / REF_RH first

// --- Timing ---
const unsigned long RECORD_DURATION = 18000000UL;  // cap per condition, ms (5 h): recording
                                                   // normally ends when the PC logger sends 'a'
                                                   // after the heater sweep (~3.2 h)
const unsigned long SETTLE_TIMEOUT  = 600000UL;    // record anyway after this much settling, ms (10 min)
const bool          RECORD_UNREACHED = true;       // true: record a condition never reached, tagged OFF_TARGET
const unsigned long DRYDOWN_MS      = 1800000UL;   // end of run: hold the last T with no mist this long, ms

// --- Stability test before recording ---
const float RH_MEAN_TOL = 3.0;       // mean RH within this of the setpoint, %RH
const float T_MEAN_TOL  = 0.3;       // mean T within this of the setpoint, C

// --- Chamber heater control ---
const bool  USE_PI_HEATER     = true;    // false: simple on/off control
const float HEATER_KP         = 0.25;    // duty per C of error (temperature oscillates: halve it)
const float HEATER_KI_PER_MIN = 0.10;    // duty per C per minute (slow to reach setpoint: raise it)
const float HEATER_BIAS       = 0.20;    // feed-forward duty, about what holds 25 C

// --- Safety limits ---
const float T_ABS_MAX        = 60.0;     // heater forced off above this, C
const float RH_CEILING       = 88.0;     // never mist above this, %RH
const float RH_ABORT_CEILING = 93.0;     // humidity stop at this, %RH
const float FS_HEAT_MAX_C    = 55.0;     // the humidity failsafe never heats above this, C
const int   FS_TRIGGER_S     = 600;    // humidity failsafe: RH above the band and not
const float FS_RISE_PER_MIN  = 0.0;    // falling (slope >= this, %RH/min) with no mist this long, s

// --- Relay bench test (normal runs: false; see the instructions) ---
const bool BENCH_TEST = false;
// ========================== END OF USER SETTINGS ===========================

// =============================== PINS =====================================
const uint8_t POWER_ON_LEVEL  = POWER_RELAY_ACTIVE_HIGH ? HIGH : LOW;
const uint8_t POWER_OFF_LEVEL = POWER_RELAY_ACTIVE_HIGH ? LOW : HIGH;

// ============================ HUMIDIFIER ==================================
// One push button cycles: STOP -> CONTINUOUS -> 3 s INTERVAL -> STOP -> ...
const uint8_t HUM_OFF        = 0;
const uint8_t HUM_CONTINUOUS = 1;
const uint8_t HUM_INTERVAL   = 2;
const uint8_t HUM_MODE_COUNT = 3;
// A "press" is one quick relay on-off across the humidifier's mode button.
// Each press must register exactly once: a missed press or a doubled one
// (relay contact bounce) puts the tracked mode out of step. 150 ms is about
// the length of a normal finger tap, well short of any long-press. The
// original values were 50 ms / 100 ms; BENCH_TEST below decides which work.
const unsigned long PRESS_MS     = 150;
const unsigned long PRESS_GAP_MS = 300;
// After power is restored the humidifier's own controller has to boot before
// it registers a press. 1000 ms is the value that worked on the bench with
// power_relay_test (30 Sep).
const unsigned long POWER_SETTLE_MS = 1000;
// Shortest power cut before powering up again, as in power_relay_test (its m
// cuts for settle_ms before powering up). See note 11.
const unsigned long POWER_OFF_MIN_MS = 1000;
uint8_t humMode = HUM_OFF;               // OFF once the power has been cut
bool humPowered = false;
bool humBooting = false;                 // powered up for a burst, press not yet sent
unsigned long powerOffSinceMs = 0;       // when the power was last cut
unsigned long powerOnSinceMs = 0;        // when it was last powered up
unsigned long humPressCount = 0;
unsigned long mistStartMs = 0;           // when the current mist actually began
unsigned long lastMistMs = 0;            // length of the last completed mist
unsigned long mistEndMs = 0;             // when the last mist stopped
bool burstDone = false;                  // this cycle's burst has been delivered

// ============================ BENCH TEST ==================================
// true = test the humidifier relays on their own: heater off, no control loop.
// Open the Serial Monitor at 115200 and send:
//   m   mist on, exactly as the controller does it: power up, wait
//       POWER_SETTLE_MS, one press   -> mist must start, every time
//   q   mist off: cut the power      -> mist must stop at once
//   w   power up only                -> humidifier on but STOPPED, no mist
//   p   one press       -> the humidifier should advance ONE mode
//   c   three presses   -> one full cycle, must end in the SAME mode
//   t   thirty presses  -> ten cycles, must end in the SAME mode
// p, c and t need power: send w first. If an m ever fails to mist, raise
// POWER_SETTLE_MS. If c or t ever ends in a different mode, presses are being
// missed or doubled at the current PRESS_MS / PRESS_GAP_MS. Adjust and repeat
// until both pass several times in a row, then set BENCH_TEST back to false.

// ============================== GRID ======================================
const int   N_COND = sizeof(COND_T) / sizeof(COND_T[0]);

// ======================= TEMPERATURE CONTROL ==============================
const float CONTROL_TOL          = 0.2;      // on/off hysteresis (fallback only)
const unsigned long HEATER_WINDOW_MS     = 20000UL;  // time-proportioning window
const unsigned long HEATER_MIN_SWITCH_MS = 2000UL;   // shortest on/off slice
float heaterDuty = 0.0, heaterIntegral = 0.0;
unsigned long heaterWindowStart = 0;
bool heaterOn = false;
bool heaterLatchedOff = false;          // over-temperature / end of run / abort

// ================= THERMAL DEHUMIDIFY (DISABLED, see note 6) ==============
const bool  TBOOST_ENABLE    = false;
const float TBOOST_MARGIN    = 6.0;
const float TBOOST_STEP      = 5.0;
const float TBOOST_MAX_ABOVE = 10.0;
const float TBOOST_CEILING   = 55.0;
const int   TBOOST_PERSIST   = 30;
const float TBOOST_RELEASE   = 2.0;
const unsigned long TBOOST_HOLD_MIN = 120000UL;
float tSetBase   = COND_T[0];
float tSetActive = COND_T[0];
int   boostLevel = 0;
int   tboostSeconds = 0;
unsigned long boostAppliedTime = 0;

// ==================== DYNAMIC HUMIDITY CONTROL (note 10) ==================
// Every HUM_PERIOD_MS the controller chooses a duty D between 0 and
// HUM_DUTY_MAX, then runs the humidifier for D x period and waits for the
// rest. So "burst length" and "wait length" move together, continuously:
//   error = RH setpoint - (RH now + RH trend x DEAD_TIME_S)
//   D     = integral + error / (gain x HUM_TC_S)
//   integral += error / (gain x HUM_TC_S) x period / HUM_TI_S
// where gain is the measured %RH per second of continuous mist. Dividing by
// the gain means a strong humidifier gets short bursts and a weak one long
// bursts for the same error, which is what keeps the loop stable over the
// whole range of humidifier strength.
const unsigned long HUM_PERIOD_MS    = 30000UL;  // one burst + wait cycle
const float  HUM_DUTY_MAX            = 0.90;     // longest burst 27 s, shortest wait 3 s
const unsigned long HUM_SLICE_MIN_MS = 1000UL;   // no burst or wait shorter than this
// A wait has to hold the power off for POWER_OFF_MIN_MS, and the next burst's
// boot and press come out of it too. A shorter wait is not worth a power
// cut: the mist stays on through it instead.
const unsigned long HUM_WAIT_MIN_MS  = POWER_OFF_MIN_MS + POWER_SETTLE_MS + PRESS_MS;
const float  HUM_TC_S                = 120.0;    // closed-loop time constant (s)
const float  HUM_TI_S                = 360.0;    // integral time (s)
const float  DEAD_TIME_S             = 30.0;     // mist -> SHT85 delay (prediction)
const int    SHORT_WIN               = 20;       // samples for predictor/guard slope
const unsigned long UNREACH_WARN_MS  = 300000UL; // at max duty this long -> warn

// Calibration burst, once per temperature, after T has settled (no mist is
// given while a calibration is pending, so the chamber starts it quiet):
//   quiet (collect samples for the drift) -> note RH and its drift
//   -> burst -> observe -> gain = (RH rise - drift) / burst seconds
const int    CAL_MIN_SAMPLES         = 25;       // samples into a condition before calibrating
const unsigned long CAL_QUIET_MS     = 25000UL;
const unsigned long CAL_PULSE_MS     = 5000UL;
const unsigned long CAL_OBSERVE_MS   = 60000UL;
const unsigned long CAL_T_TIMEOUT_MS = 300000UL; // calibrate anyway after this
const float  CAL_T_TOL               = 1.0;      // C from setpoint counted as settled
const float  CAL_T_SLOPE_MAX         = 0.3;      // C/min counted as settled
const float  CAL_HEADROOM            = 10.0;     // never calibrate within this of RH_CEILING
const float  GAIN_DEFAULT = 0.60, GAIN_MIN = 0.05, GAIN_MAX = 3.0;
const float  MIN_EXPECTED_RISE       = 0.3;      // %RH a calibration burst must add

enum HumPhase { HP_RUN, HP_CAL_QUIET, HP_CAL_PULSE, HP_CAL_OBSERVE };
HumPhase humPhase = HP_RUN;
float humGain = GAIN_DEFAULT;          // %RH per second of continuous mist
float humIntegral = 0.0;               // learned duty needed to hold
float humDuty = 0.0;                   // duty for the current cycle
unsigned long humCycleStart = 0, humOnMs = 0;
bool  humAllow = false;                // safety permission, refreshed every sample
bool  calPending = true, calTempSettled = false;
unsigned long calPendingSince = 0, calPhaseStart = 0, calT0 = 0;
float calRh0 = 0, calSlope0 = 0;
unsigned long dutyMaxSince = 0;
bool  unreachWarned = false;

// ===================== RUNAWAY / CONDENSATION GUARD =======================
const float DEW_MARGIN_C     = 2.0;      // dew point this far below coldest surface
const float RISE_EPS_PER_MIN = 0.2;      // RH slope counted as "still rising"
const int   RUNAWAY_PERSIST  = 10;
const unsigned long VERIFY_WINDOW = 60000UL;   // was 20 s (< 30 s dead time)
const float RECOVERY_DROP    = 0.5;
// Auto resume after a humidity stop (note 13).
const float RESUME_MARGIN    = 3.0;      // resume below RH_CEILING minus this
const unsigned long RESUME_HOLD_MS = 120000UL;   // ... held this long, not rising
const int   MAX_AUTO_RESUMES = 3;        // per run; then wait for a RESET
const bool  ABORT_HOLD_TEMPERATURE = true;  // hold T on abort: cooling a humid
                                            // chamber condenses. false = old behaviour
float wallTempC = NAN;   // set from a wall sensor each sample if one is fitted

// ===================== HUMIDITY FAILSAFE (note 15) ========================
const bool  FS_ENABLE          = true;
const unsigned long FS_AFTER_MIST_MS = 30000UL;  // ignore a burst's own delayed rise
const float FS_HEAT_STEP_C     = 5.0;      // setpoint raised by this...
const unsigned long FS_STEP_WAIT_MS = 120000UL;  // ...again while RH is not falling
const int   FS_FALLING_S       = 30;       // RH falling this long: pause
const float FS_FALL_PER_MIN    = 0.3;      // "falling"
const unsigned long FS_HEAT_MAX_MS = 1200000UL;  // heat at most 20 min, then pause anyway
const unsigned long FS_AUTO_RESUME_MS = 0;       // 0 = stay paused until r
enum FsState { FS_NORMAL, FS_HEATING, FS_PAUSED };
FsState fsState = FS_NORMAL;
int  fsRisingS = 0, fsFallingS = 0;
unsigned long fsHeatStart = 0, fsStepAt = 0, fsPausedAt = 0;

const char* fsName() {
  if (fsState == FS_HEATING) return "HEATING";
  if (fsState == FS_PAUSED)  return "PAUSED";
  return "idle";
}

// ========================= STABILITY DETECTOR =============================
const int   WIN = 120;
const float RH_SD_MAX    = 1.5;
const float RH_SLOPE_MAX = 0.5;    // %/min
const float T_SLOPE_MAX  = 0.1;    // C/min
const unsigned long DWELL_MS = 60000UL;

// ============================== TIMING ====================================
const unsigned long SKIP_GRACE_MS   = 300000UL;    // 5 min
const unsigned long SENSOR_INTERVAL = 1000;
const unsigned long STATUS_INTERVAL = 60000UL;
const int           SENSOR_FAULT_LIMIT = 10;

// ============================== STATE =====================================
enum GuardState { G_NORMAL, G_VERIFY, G_ABORTED };

SensirionI2cSht3x sensor;
static char errorMessage[64];
static int16_t error;

unsigned long runStartMs = 0, sampleCount = 0, lastStatusPrint = 0;
unsigned long lastSensorRead = 0;
int  sensorErrors = 0;
bool safeHold = false;

GuardState guardState = G_NORMAL;
int  runawaySeconds = 0;
unsigned long guardActionTime = 0;
float rhAtGuardAction = 0;
bool  runAborted = false;
const char* abortReason = "";
bool  abortResumable = false;            // a humidity stop, not over-temperature
int   autoResumes = 0;
unsigned long resumeOkSince = 0;

float rhBuf[WIN], tBuf[WIN];
int   bufCount = 0, bufHead = 0;

int condIndex = 0;
bool refBlock = false;                   // running the reference block (note 12)
float rhSet = COND_RH[0];

bool recording = false, sequenceDone = false, drying = false;
unsigned long recordStart = 0, conditionStart = 0, stableSince = 0;
unsigned long tooHumidSince = 0, dryStart = 0;
float lastTemp = 0, lastRh = 0, lastRhSd = 0, lastDew = 0;

unsigned long settleSamples = 0, passRhMean = 0, passRhSd = 0, passRhSlope = 0,
              passTMean = 0, passTSlope = 0;

// ============================ UTILITIES ===================================
float elapsedSecF(unsigned long now) { return (now - runStartMs) / 1000.0; }

// change J: true when a stop halts the sequence (over-temperature; any stop without J).
// A humidity stop with CONTINUE_ON_HUM_STOP only blocks the humidifier.
bool seqHalted() { return runAborted && !(abortResumable && CONTINUE_ON_HUM_STOP); }

float dewPointC(float t, float rh) {
  if (rh < 1.0) rh = 1.0;
  float g = log(rh / 100.0) + (17.62 * t) / (243.12 + t);
  return (243.12 * g) / (17.62 - g);
}

// ---------------------------- humidifier ----------------------------------
const char* humModeName(uint8_t m) {
  if (m == HUM_OFF) return "OFF";
  if (m == HUM_CONTINUOUS) return "CONT";
  return "INTERVAL";
}

void pressButton() {
  digitalWrite(relayPin, HIGH);
  delay(PRESS_MS);
  digitalWrite(relayPin, LOW);
  humPressCount++;
  wdt_reset();
}

// The humidifier powers up STOPPED, so cutting its power both stops the mist
// at once and puts the tracked mode back in step, whatever it was.
void humidifierPower(bool on) {
  digitalWrite(powerPin, on ? POWER_ON_LEVEL : POWER_OFF_LEVEL);
  if (humPowered && !on) powerOffSinceMs = millis();
  if (!humPowered && on) powerOnSinceMs = millis();
  humPowered = on;
  if (!on) humMode = HUM_OFF;
}

// The only way the control code switches mist, following power_relay_test:
//   ON  = from a clean power-up: cut first if powered, stay off at least
//         POWER_OFF_MIN_MS, power up, POWER_SETTLE_MS later one press
//         (STOP -> CONTINUOUS);
//   OFF = cut the power.
// ON is a sequence spread over several calls, so the boot wait never blocks
// the 1 Hz sampling: the caller keeps asking every loop until mist starts.
// Both do nothing once in the requested state.
void setMist(bool on, const char* why) {
  if (on) {
    if (humPowered && humMode == HUM_CONTINUOUS) return;          // misting
    if (humPowered && !humBooting) humidifierPower(false);        // clean power-up only
    if (!humPowered) {
      if (millis() - powerOffSinceMs < POWER_OFF_MIN_MS) return;  // still off-resetting
      humidifierPower(true);
      humBooting = true;
      return;
    }
    if (millis() - powerOnSinceMs < POWER_SETTLE_MS) return;      // still booting
    humBooting = false;
    pressButton();
    humMode = HUM_CONTINUOUS;
    mistStartMs = millis();      // bursts are timed from here, after the boot delay
  } else {
    if (!humPowered) return;
    bool wasMisting = (humMode == HUM_CONTINUOUS);
    humBooting = false;
    humidifierPower(false);
    if (!wasMisting) return;                                      // a boot cancelled
    lastMistMs = millis() - mistStartMs;
    mistEndMs = millis();
  }
  Serial.print(F("# HUM t=")); Serial.print(elapsedSecF(millis()), 1);
  Serial.print(on ? F(" mist_on") : F(" mist_off"));
  if (!on) { Serial.print(F(" mist_s=")); Serial.print(lastMistMs / 1000.0, 1); }
  Serial.print(F(" why=")); Serial.println(why);
}

// ---------------------------- bench test ----------------------------------
void benchPresses(int n) {
  if (!humPowered) { Serial.println(F("# BENCH power is cut - send w first")); return; }
  Serial.print(F("# BENCH pressing ")); Serial.print(n);
  Serial.print(F(" times, press_ms=")); Serial.print(PRESS_MS);
  Serial.print(F(" gap_ms=")); Serial.println(PRESS_GAP_MS);
  for (int i = 0; i < n; i++) {
    if (i > 0) delay(PRESS_GAP_MS);
    pressButton();
  }
  humMode = (uint8_t)((humMode + n) % HUM_MODE_COUNT);
  Serial.print(F("# BENCH done, total presses=")); Serial.print(humPressCount);
  Serial.println(n % HUM_MODE_COUNT == 0
                     ? F(" -> humidifier should be in the SAME mode as before")
                     : F(" -> humidifier should have advanced by one mode"));
}

void benchLoop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'p' || c == 'P')      benchPresses(1);
  else if (c == 'c' || c == 'C') benchPresses(3);
  else if (c == 't' || c == 'T') benchPresses(30);
  else if (c == 'm' || c == 'M') {
    // Nothing else calls setMist in bench mode: run the whole sequence here.
    while (!(humPowered && humMode == HUM_CONTINUOUS)) setMist(true, "bench");
  }
  else if (c == 'q' || c == 'Q') setMist(false, "bench");
  else if (c == 'w' || c == 'W') {
    if (humPowered) { Serial.println(F("# BENCH power is already on")); return; }
    humidifierPower(true);
    Serial.println(F("# BENCH power on - the humidifier should be STOPPED"));
  }
}

// ------------------------------ heater ------------------------------------
void heaterWrite(bool on) {
  if (on != heaterOn) {
    digitalWrite(heaterPin, on ? HIGH : LOW);
    heaterOn = on;
  }
}

void heaterUpdatePI(float temp, float target, float dtSec) {
  float err = target - temp;
  float unclamped = HEATER_BIAS + HEATER_KP * err + heaterIntegral;
  // Conditional integration: no wind-up while the output is saturated in the
  // direction the error is pushing it.
  bool saturatedHigh = (unclamped >= 1.0) && (err > 0);
  bool saturatedLow  = (unclamped <= 0.0) && (err < 0);
  if (!saturatedHigh && !saturatedLow) {
    heaterIntegral += HEATER_KI_PER_MIN * err * (dtSec / 60.0);
    heaterIntegral = constrain(heaterIntegral, -HEATER_BIAS, 1.0 - HEATER_BIAS);
  }
  heaterDuty = constrain(HEATER_BIAS + HEATER_KP * err + heaterIntegral, 0.0, 1.0);
}

void heaterUpdateOnOff(float temp, float target) {
  if (!heaterOn && temp < target - CONTROL_TOL)      heaterDuty = 1.0;
  else if (heaterOn && temp > target + CONTROL_TOL)  heaterDuty = 0.0;
}

// Called every loop iteration: turns the duty cycle into on/off slices.
void heaterOutput(unsigned long now) {
  if (heaterLatchedOff || sensorErrors > 0 || safeHold) {
    heaterWrite(false);
    return;
  }
  if (now - heaterWindowStart >= 10UL * HEATER_WINDOW_MS) heaterWindowStart = now;
  while (now - heaterWindowStart >= HEATER_WINDOW_MS) heaterWindowStart += HEATER_WINDOW_MS;
  unsigned long onMs = (unsigned long)(heaterDuty * HEATER_WINDOW_MS);
  if (onMs < HEATER_MIN_SWITCH_MS) onMs = 0;
  else if (onMs > HEATER_WINDOW_MS - HEATER_MIN_SWITCH_MS) onMs = HEATER_WINDOW_MS;
  heaterWrite((now - heaterWindowStart) < onMs);
}

// -------------------------- rolling window --------------------------------
void pushSample(float t, float rh) {
  tBuf[bufHead] = t; rhBuf[bufHead] = rh;
  bufHead = (bufHead + 1) % WIN;
  if (bufCount < WIN) bufCount++;
}

float winMean(float *b) {
  float s = 0;
  for (int i = 0; i < bufCount; i++) s += b[i];
  return bufCount ? s / bufCount : 0;
}

float winSD(float *b, float mean) {
  float s = 0;
  for (int i = 0; i < bufCount; i++) { float d = b[i] - mean; s += d * d; }
  return bufCount ? sqrt(s / bufCount) : 0;
}

// Least-squares slope, per sample, over the most recent n samples.
float winSlopeN(float *b, int n) {
  if (n > bufCount) n = bufCount;
  if (n < 5) return 0;
  float sx = 0, sy = 0, sxy = 0, sxx = 0;
  for (int i = 0; i < n; i++) {
    int idx = (bufHead - n + i + WIN) % WIN;
    float x = i, y = b[idx];
    sx += x; sy += y; sxy += x * y; sxx += x * x;
  }
  float fn = n;
  float den = fn * sxx - sx * sx;
  if (fabs(den) < 1e-6) return 0;
  return (fn * sxy - sx * sy) / den;
}

void resetWindow() { bufCount = 0; bufHead = 0; stableSince = 0; tooHumidSince = 0; }

// ------------------------- thermal boost (off) ----------------------------
bool thermalDehumidify(unsigned long now, float rh) {
  if (!TBOOST_ENABLE || runAborted) return false;
  float trigger = rhSet + TBOOST_MARGIN;

  if (boostLevel > 0) {
    bool recovered = rh < (trigger - TBOOST_RELEASE);
    bool heldLong  = (now - boostAppliedTime >= TBOOST_HOLD_MIN);
    if (recovered && heldLong) {
      boostLevel--;
      tSetActive = tSetBase + boostLevel * TBOOST_STEP;
      boostAppliedTime = now;
      tboostSeconds = 0;
      Serial.print(F("# TRESTORE t=")); Serial.print(elapsedSecF(now), 1);
      Serial.print(F(" level=")); Serial.print(boostLevel);
      Serial.print(F(" T_active=")); Serial.println(tSetActive);
      return boostLevel > 0;
    }
  }

  bool tooHumid  = rh > trigger;
  bool notMisting = (humMode == HUM_OFF) && (humOnMs == 0);   // not just between bursts
  if (tooHumid && notMisting) {
    tboostSeconds++;
    if (tboostSeconds >= TBOOST_PERSIST) {
      float nextT = tSetBase + (boostLevel + 1) * TBOOST_STEP;
      bool underCap = (nextT <= tSetBase + TBOOST_MAX_ABOVE) && (nextT <= TBOOST_CEILING);
      if (underCap && (now - boostAppliedTime >= TBOOST_HOLD_MIN)) {
        boostLevel++;
        tSetActive = nextT;
        boostAppliedTime = now;
        tboostSeconds = 0;
        setMist(false, "tboost");
        Serial.print(F("# TBOOST t=")); Serial.print(elapsedSecF(now), 1);
        Serial.print(F(" level=")); Serial.print(boostLevel);
        Serial.print(F(" T_active=")); Serial.println(tSetActive);
      } else if (!underCap) {
        tboostSeconds = 0;
        Serial.print(F("# WARN tboost_capped t=")); Serial.println(elapsedSecF(now), 1);
      }
    }
  } else {
    tboostSeconds = 0;
  }
  return boostLevel > 0;
}

// --------------------------- runaway guard --------------------------------
void abortRun(unsigned long now, const char* reason, bool resumable) {
  if (runAborted) return;
  runAborted = true;
  abortReason = reason;
  abortResumable = resumable;
  resumeOkSince = 0;
  guardState = G_ABORTED;
  humAllow = false;
  humPhase = HP_RUN;
  humOnMs = 0;
  setMist(false, "abort");         // cuts the power: safe whatever the mode
  boostLevel = 0;
  tSetActive = tSetBase;
  if (!ABORT_HOLD_TEMPERATURE) heaterLatchedOff = true;
  bool goesOn = !seqHalted();                    // change J
  if (recording && !goesOn) {
    recording = false;
    Serial.print(F("# REC_ABORTED t=")); Serial.print(elapsedSecF(now), 1);
    Serial.println(F(" reason=abort"));
  }
  Serial.print(F("# ABORT t=")); Serial.print(elapsedSecF(now), 1);
  Serial.print(F(" reason=")); Serial.print(reason);
  Serial.print(F(" RH=")); Serial.print(lastRh);
  Serial.print(F(" hum_mode=")); Serial.print(humModeName(humMode));
  Serial.print(resumable && autoResumes < MAX_AUTO_RESUMES ? F(" auto_resume=pending")
                                                           : F(" auto_resume=no"));
  if (goesOn) Serial.print(F(" humidifier=blocked sequence=continues"));
  Serial.println(ABORT_HOLD_TEMPERATURE ? F(" heater=HOLD logging continues")
                                        : F(" heater=OFF logging continues"));
}

// slopePerMin is the SHORT-window RH slope. Returns true while the guard is
// acting, which blocks normal humidity control.
bool runawayGuard(unsigned long now, float rh, float slopePerMin) {
  if (guardState == G_ABORTED) return true;
  if (rh >= RH_ABORT_CEILING) { abortRun(now, "rh_abort_ceiling", true); return true; }

  bool falling = ((rhAtGuardAction - rh) >= RECOVERY_DROP) || (slopePerMin <= RISE_EPS_PER_MIN);

  switch (guardState) {
    case G_NORMAL: {
      bool notMisting = (humMode == HUM_OFF);
      bool rising     = slopePerMin > RISE_EPS_PER_MIN;
      // Power is cut: below the ceiling a rise is room air or the walls, not
      // a fault, so only near condensation is it worth stopping the run.
      bool high       = rh > RH_CEILING;
      if (notMisting && rising && high) {
        if (++runawaySeconds >= RUNAWAY_PERSIST) {
          runawaySeconds = 0;
          Serial.print(F("# RUNAWAY t=")); Serial.print(elapsedSecF(now), 1);
          Serial.print(F(" RH=")); Serial.print(rh);
          Serial.print(F(" RH_set=")); Serial.print(rhSet);
          Serial.print(F(" slope_per_min=")); Serial.print(slopePerMin, 2);
          Serial.print(F(" hum_mode=")); Serial.println(humModeName(humMode));
          humOnMs = 0;
          setMist(false, "runaway");
          rhAtGuardAction = rh; guardActionTime = now;
          guardState = G_VERIFY;
        }
      } else {
        runawaySeconds = 0;
      }
      return false;
    }

    case G_VERIFY: {
      if (now - guardActionTime < VERIFY_WINDOW) return true;
      if (falling) {
        Serial.print(F("# RECOVERED t=")); Serial.print(elapsedSecF(now), 1);
        Serial.print(F(" RH=")); Serial.println(rh);
        guardState = G_NORMAL;
        return false;
      }
      // Power cut for longer than the mist dead time and RH still rising: the
      // humidifier cannot be the source (condensate re-evaporating from the
      // walls, or a relay that did not open). No button press can help.
      Serial.print(F("# RH_RISING_WITH_POWER_CUT t=")); Serial.print(elapsedSecF(now), 1);
      Serial.print(F(" RH=")); Serial.println(rh);
      abortRun(now, "rh_rising_with_power_cut", true);
      return true;
    }

    default:
      return true;
  }
  return true;   // unreachable; keeps the compiler from warning
}

// ----------------------- dynamic humidity control -------------------------
// Helpers are defined before use: PlatformIO / .cpp builds generate no
// prototypes.

const char* humPhaseName() {
  if (humPhase == HP_CAL_QUIET)   return "CAL_QUIET";
  if (humPhase == HP_CAL_PULSE)   return "CAL_PULSE";
  if (humPhase == HP_CAL_OBSERVE) return "CAL_OBSERVE";
  return "RUN";
}

void finishCalibration(unsigned long now, float rh) {
  float elapsedS  = (now - calT0) / 1000.0;
  float delivered = rh - calRh0 - calSlope0 * elapsedS;   // rise minus existing drift
  // Divide by the mist actually delivered: the pulse window includes the
  // humidifier's boot delay, during which nothing comes out.
  float pulseS    = (lastMistMs > 0 ? lastMistMs : CAL_PULSE_MS) / 1000.0;
  Serial.print(F("# HUM_CAL t=")); Serial.print(elapsedSecF(now), 1);
  Serial.print(F(" T=")); Serial.print(lastTemp);
  Serial.print(F(" mist_s=")); Serial.print(pulseS, 2);
  Serial.print(F(" delivered=")); Serial.print(delivered, 2);
  Serial.print(F(" drift_per_min=")); Serial.print(calSlope0 * 60.0, 3);
  if (delivered >= MIN_EXPECTED_RISE) {
    humGain = constrain(delivered / pulseS, GAIN_MIN, GAIN_MAX);
    // RH was falling before the burst at calSlope0: that loss rate, expressed
    // as duty, is a good starting point for the holding integral. Not if the
    // temperature was still climbing - heating also lowers RH, and mistaking
    // that for leakage would overestimate the holding duty.
    humIntegral = calTempSettled ? constrain(-calSlope0 / humGain, 0.0, HUM_DUTY_MAX) : 0.0;
    Serial.print(F(" gain=")); Serial.print(humGain, 3);
    Serial.print(F(" hold_duty=")); Serial.println(humIntegral, 2);
  } else {
    Serial.print(F(" -> too small, keeping gain=")); Serial.print(humGain, 3);
    Serial.println(F(" (check water level / button presses)"));
  }
  calPending = false;
  humPhase = HP_RUN;
  humCycleStart = 0;          // begin a fresh control cycle
}

// Called once per sample. rhSlopePerSec is the short-window slope.
void updateHumidity(unsigned long now, float rh, float rhSlopePerSec,
                    float tMean, float tSlopePerSec) {
  // Calibration phases: abandon (and retry later) if a guard withdraws permission.
  if (humPhase != HP_RUN && !humAllow) {
    humPhase = HP_RUN;
    humCycleStart = 0;
    return;
  }
  if (humPhase == HP_CAL_QUIET) {
    if (now - calPhaseStart >= CAL_QUIET_MS) {
      calRh0 = rh; calSlope0 = rhSlopePerSec; calT0 = now;
      calPhaseStart = now;                     // pulse start
      humPhase = HP_CAL_PULSE;
      lastMistMs = 0;
    }
    return;
  }
  if (humPhase == HP_CAL_PULSE) {
    if (now - calPhaseStart >= CAL_PULSE_MS) humPhase = HP_CAL_OBSERVE;
    return;
  }
  if (humPhase == HP_CAL_OBSERVE) {
    if (now - calPhaseStart >= CAL_PULSE_MS + CAL_OBSERVE_MS) finishCalibration(now, rh);
    return;
  }

  // ---- HP_RUN: start a calibration once temperature has settled ----
  if (calPending && !recording) {
    bool tSettled = fabs(tMean - tSetBase) <= CAL_T_TOL &&
                    fabs(tSlopePerSec * 60.0) <= CAL_T_SLOPE_MAX;
    if (humAllow && bufCount >= CAL_MIN_SAMPLES && rh < RH_CEILING - CAL_HEADROOM &&
        (tSettled || now - calPendingSince >= CAL_T_TIMEOUT_MS)) {
      humPhase = HP_CAL_QUIET;
      calPhaseStart = now;
      calTempSettled = tSettled;
      Serial.print(F("# HUM_CAL_START t=")); Serial.print(elapsedSecF(now), 1);
      Serial.print(F(" T=")); Serial.print(lastTemp);
      Serial.println(tSettled ? F(" (temperature settled)") : F(" (temperature timeout)"));
    }
    // No mist until calibrated: leftover mist would corrupt the measurement.
    humDuty = 0.0;
    humOnMs = 0;
    humCycleStart = 0;
    return;
  }

  // ---- HP_RUN: new cycle every HUM_PERIOD_MS ----
  if (humCycleStart != 0 && now - humCycleStart < HUM_PERIOD_MS) return;
  humCycleStart = (humCycleStart == 0) ? now : humCycleStart + HUM_PERIOD_MS;
  if (now - humCycleStart >= HUM_PERIOD_MS) humCycleStart = now;   // fell behind
  burstDone = false;
  if (humMode == HUM_CONTINUOUS) mistStartMs = now;   // carried over: time this burst from now

  float err = rhSet - (rh + rhSlopePerSec * DEAD_TIME_S);
  float k   = 1.0 / (humGain * HUM_TC_S);          // duty per %RH of error
  float u   = humIntegral + k * err;
  bool satHigh = (u >= HUM_DUTY_MAX) && (err > 0);
  bool satLow  = (u <= 0.0) && (err < 0);
  if (humAllow && !satHigh && !satLow) {
    humIntegral += k * err * (HUM_PERIOD_MS / 1000.0) / HUM_TI_S;
    humIntegral = constrain(humIntegral, 0.0, HUM_DUTY_MAX);
  }
  humDuty = humAllow ? constrain(humIntegral + k * err, 0.0, HUM_DUTY_MAX) : 0.0;

  unsigned long onMs = (unsigned long)(humDuty * HUM_PERIOD_MS);
  if (onMs < HUM_SLICE_MIN_MS) onMs = 0;
  else if (onMs > HUM_PERIOD_MS - max(HUM_WAIT_MIN_MS, HUM_SLICE_MIN_MS)) onMs = HUM_PERIOD_MS;
  humOnMs = onMs;

  // Pinned at maximum duty and still well short: say so once per condition.
  if (humDuty >= HUM_DUTY_MAX - 0.01 && err > 2.0) {
    if (dutyMaxSince == 0) dutyMaxSince = now;
    if (!unreachWarned && now - dutyMaxSince >= UNREACH_WARN_MS) {
      unreachWarned = true;
      Serial.print(F("# WARN rh_unreachable_at_max_duty t="));
      Serial.print(elapsedSecF(now), 1);
      Serial.print(F(" RH=")); Serial.print(rh);
      Serial.print(F(" RH_set=")); Serial.print(rhSet);
      Serial.println(F(" -> humidifier output cannot beat chamber losses here"));
    }
  } else {
    dutyMaxSince = 0;
  }
}

// Called every loop iteration: turns the chosen duty into burst and wait.
void humidifierOutput(unsigned long now) {
  if (safeHold || sequenceDone || runAborted || !humAllow || sensorErrors > 0) {
    setMist(false, "blocked");
    burstDone = true;            // a burst cut short is not restarted this cycle
    return;
  }
  if (humPhase == HP_CAL_PULSE) {
    setMist((now - calPhaseStart) < CAL_PULSE_MS, "cal_pulse");
    return;
  }
  if (humPhase != HP_RUN || humCycleStart == 0) {
    setMist(false, "cal_hold");
    return;
  }
  // The burst starts at the top of the cycle and runs for humOnMs of actual
  // mist, timed from after the boot delay. A full-period burst stays on
  // across the cycle boundary instead of blipping off.
  bool on;
  if (humOnMs >= HUM_PERIOD_MS)            on = true;
  else if (humOnMs == 0 || burstDone)      on = false;
  else if (humMode != HUM_CONTINUOUS)      on = true;          // start this cycle's burst
  else if (now - mistStartMs >= humOnMs) { on = false; burstDone = true; }
  else                                     on = true;
  setMist(on, on ? "burst" : "wait");
}

// ------------------------------ output ------------------------------------
const char* guardName() {
  if (guardState == G_NORMAL) return "OK";
  if (guardState == G_VERIFY) return "VERIFY";
  return "ABORTED";
}

int condNumber() {          // 0 = reference block, 1.. = grid point
  return refBlock ? 0 : condIndex + 1;
}

// 0 settle, 1 record, 2 aborted, 3 dry-down, 4 done, 5 safe hold,
// 8 failsafe heating, 9 failsafe paused (note 15)
int phaseCode() {
  if (safeHold)     return 5;
  if (seqHalted())  return 2;        // change J: a continuing humidity stop shows 0/1
  if (fsState == FS_PAUSED)  return 9;
  if (fsState == FS_HEATING) return 8;
  if (drying)       return 3;
  if (sequenceDone) return 4;
  return recording ? 1 : 0;
}

void logDataLine(unsigned long now, float temp, float rh, float dew) {
  Serial.print(elapsedSecF(now), 3);          Serial.print(',');
  Serial.print(sampleCount);                  Serial.print(',');
  Serial.print(temp, 2);                      Serial.print(',');
  Serial.print(rh, 2);                        Serial.print(',');
  Serial.print(dew, 2);                       Serial.print(',');
  Serial.print(heaterDuty, 2);                Serial.print(',');
  Serial.print(heaterOn ? 1 : 0);             Serial.print(',');
  Serial.print(humDuty, 2);                   Serial.print(',');
  Serial.print(humMode);                      Serial.print(',');
  Serial.print(humPowered ? 1 : 0);           Serial.print(',');
  Serial.print(phaseCode());                  Serial.print(',');
  Serial.print(condNumber());                 Serial.print(',');
  Serial.print(tSetActive, 1);                Serial.print(',');
  Serial.println(rhSet, 1);
}

void printStatus(unsigned long now) {
  Serial.print(F("# STATUS t=")); Serial.print(elapsedSecF(now), 0);
  Serial.print(F(" phase=")); Serial.print(phaseCode());
  Serial.print(F(" cond=")); Serial.print(condNumber());
  Serial.print(F("/")); Serial.print(N_COND);
  Serial.print(F(" T=")); Serial.print(lastTemp);
  Serial.print(F("/")); Serial.print(tSetActive);
  Serial.print(F(" heat_duty=")); Serial.print(heaterDuty, 2);
  Serial.print(F(" RH=")); Serial.print(lastRh);
  Serial.print(F("/")); Serial.print(rhSet);
  Serial.print(F(" RHsd=")); Serial.print(lastRhSd);
  Serial.print(F(" dew=")); Serial.print(lastDew);
  Serial.print(F(" hum_ctl=")); Serial.print(humPhaseName());
  Serial.print(F(" hum_duty=")); Serial.print(humDuty, 2);
  Serial.print(F(" burst_s=")); Serial.print(humOnMs / 1000.0, 1);
  Serial.print(F(" hold_duty=")); Serial.print(humIntegral, 2);
  Serial.print(F(" gain=")); Serial.print(humGain, 3);
  Serial.print(F(" cal_pending=")); Serial.print(calPending ? 1 : 0);
  Serial.print(F(" guard=")); Serial.print(guardName());
  Serial.print(F(" hum=")); Serial.print(humModeName(humMode));
  Serial.print(F(" power=")); Serial.print(humPowered ? F("on") : F("cut"));
  Serial.print(F(" presses=")); Serial.print(humPressCount);
  Serial.print(F(" tboost=")); Serial.print(boostLevel);
  Serial.print(F(" failsafe=")); Serial.print(fsName());
  Serial.print(F(" sensor_err=")); Serial.println(sensorErrors);
  if (runAborted && !seqHalted()) {              // change J
    Serial.print(F("# ALERT HUMIDITY STOP reason=")); Serial.print(abortReason);
    Serial.print(F(": humidifier power cut"));
    if (autoResumes < MAX_AUTO_RESUMES) {
      Serial.print(F(" until RH is below ")); Serial.print(RH_CEILING - RESUME_MARGIN, 0);
      Serial.print(F(" % and not rising for ")); Serial.print(RESUME_HOLD_MS / 1000UL);
      Serial.print(F(" s"));
    } else {
      Serial.print(F(" for the rest of the run (auto resumes used up)"));
    }
    Serial.println(F("; the sequence and recordings continue."));
  } else if (runAborted) {
    Serial.print(F("# ALERT run STOPPED, reason=")); Serial.print(abortReason);
    if (abortResumable && autoResumes < MAX_AUTO_RESUMES) {
      Serial.print(F(". It resumes by itself once RH is below "));
      Serial.print(RH_CEILING - RESUME_MARGIN, 0);
      Serial.print(F(" % and not rising for "));
      Serial.print(RESUME_HOLD_MS / 1000UL);
      Serial.println(F(" s; venting the chamber speeds that up."));
    } else {
      Serial.println(F(". It will not restart by itself: fix the cause, then "
                       "press RESET to start again."));
    }
  }
  if (drying) {
    Serial.println(F("# DRYDOWN open the chamber to room air now; heater "
                     "holding temperature, humidifier power cut"));
  }
  if (fsState == FS_HEATING) {
    Serial.print(F("# ALERT FAILSAFE heating to bring RH down, T_active="));
    Serial.println(tSetActive);
  }
  if (fsState == FS_PAUSED) {
    Serial.print(F("# ALERT PAUSED by the humidity failsafe: humidifier off, heater "
                   "holding T_active=")); Serial.print(tSetActive);
    Serial.println(F(". Send r to resume this condition."));
  }
}

void printMarker(const char* tag, unsigned long now) {
  Serial.print(F("# ")); Serial.print(tag);
  Serial.print(F(" t=")); Serial.print(elapsedSecF(now), 1);
  Serial.print(F(" T=")); Serial.print(tSetBase);
  Serial.print(F(" RH=")); Serial.print(rhSet);
  if (tSetBase == REF_TEMP && rhSet == REF_RH) Serial.print(F(" [REF]"));
  Serial.println();
}

void printSettleDiag(unsigned long now) {
  Serial.print(F("# SETTLE_DIAG t=")); Serial.print(elapsedSecF(now), 1);
  if (settleSamples == 0) { Serial.println(F(" window never filled")); return; }
  float n = settleSamples;
  Serial.print(F(" pct_pass RHmean=")); Serial.print(100.0 * passRhMean / n, 0);
  Serial.print(F(" RHsd="));    Serial.print(100.0 * passRhSd / n, 0);
  Serial.print(F(" RHslope=")); Serial.print(100.0 * passRhSlope / n, 0);
  Serial.print(F(" Tmean="));   Serial.print(100.0 * passTMean / n, 0);
  Serial.print(F(" Tslope="));  Serial.println(100.0 * passTSlope / n, 0);
}

// --------------------------- grid sequencing ------------------------------
void startRecording(unsigned long now, float tMean, float rhMean, float rhSd) {
  recording = true;
  recordStart = now;
  Serial.print(F("# REC t=")); Serial.print(elapsedSecF(now), 1);
  Serial.print(F(" T=")); Serial.print(tSetBase);
  Serial.print(F(" RH=")); Serial.print(rhSet);
  Serial.print(F(" | Tmean=")); Serial.print(tMean);
  Serial.print(F(" RHmean=")); Serial.print(rhMean);
  Serial.print(F(" RHsd=")); Serial.print(rhSd);
  Serial.print(F(" settle_s=")); Serial.print((now - conditionStart) / 1000UL);
  if (fabs(rhMean - rhSet) > RH_MEAN_TOL || fabs(tMean - tSetBase) > T_MEAN_TOL)
    Serial.print(F(" OFF_TARGET"));
  if (tSetBase == REF_TEMP && rhSet == REF_RH) Serial.print(F(" [REF]"));
  Serial.println();
}

void advanceCondition(unsigned long now) {
  recording = false;
  runawaySeconds = 0;
  dutyMaxSince = 0; unreachWarned = false;
  boostLevel = 0; tboostSeconds = 0; boostAppliedTime = now;
  if (guardState != G_ABORTED) guardState = G_NORMAL;
  settleSamples = passRhMean = passRhSd = passRhSlope = passTMean = passTSlope = 0;
  // The holding integral is kept: a higher RH point needs at least as much.

  if (refBlock) {
    // Reference block done: go to the first grid point. It is a new
    // temperature, so re-measure the humidifier as for any temperature step.
    refBlock = false;
    condIndex = 0;
    calPending = true;
    calPendingSince = now;
    humIntegral = 0.0;
  } else {
    condIndex++;
    if (condIndex >= N_COND) {
      condIndex = N_COND - 1;                       // keep the index in range for logging
      sequenceDone = true;
      drying = true;
      dryStart = now;
      humOnMs = 0;
      humPhase = HP_RUN;
      setMist(false, "sequence_done");
      tSetActive = tSetBase;                        // hold last temperature
      Serial.print(F("# DONE t=")); Serial.print(elapsedSecF(now), 1);
      Serial.println(F(" -> DRYDOWN: vent the chamber; heater holds for DRYDOWN_MS"));
      return;
    }
    // New temperature: %RH per second of mist changes, so re-measure the
    // humidifier once the new temperature has settled. The holding duty
    // learned at the previous 85 % point would keep misting while RH is
    // still far above the new 50 % target, so it restarts from zero until
    // the calibration sets a fresh starting value.
    if (COND_T[condIndex] != COND_T[condIndex - 1]) {
      calPending = true;
      calPendingSince = now;
      humIntegral = 0.0;
    }
  }
  tSetBase = COND_T[condIndex];
  tSetActive = tSetBase;
  rhSet = COND_RH[condIndex];
  conditionStart = now;
  resetWindow();
  printMarker("SETTLE", now);
}

void skipCondition(unsigned long now, const char* reason, float tMean, float rhMean) {
  Serial.print(F("# SKIP t=")); Serial.print(elapsedSecF(now), 1);
  Serial.print(F(" reason=")); Serial.print(reason);
  Serial.print(F(" T_set=")); Serial.print(tSetBase);
  Serial.print(F(" RH_set=")); Serial.print(rhSet);
  Serial.print(F(" Tmean=")); Serial.print(tMean);
  Serial.print(F(" RHmean=")); Serial.println(rhMean);
  advanceCondition(now);
}

// ----------------------------- auto resume --------------------------------
// Called every sample while the run is stopped (note 13).
void tryAutoResume(unsigned long now, float rh, float slopePerMin) {
  if (!abortResumable || autoResumes >= MAX_AUTO_RESUMES) return;
  bool safe = (rh < RH_CEILING - RESUME_MARGIN) && (slopePerMin <= RISE_EPS_PER_MIN);
  if (!safe) { resumeOkSince = 0; return; }
  if (resumeOkSince == 0) resumeOkSince = now;
  if (now - resumeOkSince < RESUME_HOLD_MS) return;

  autoResumes++;
  runAborted = false;
  abortReason = "";
  guardState = G_NORMAL;
  runawaySeconds = 0;
  resumeOkSince = 0;
  if (!ABORT_HOLD_TEMPERATURE) heaterLatchedOff = false;
  humCycleStart = 0;
  dutyMaxSince = 0; unreachWarned = false;
  if (CONTINUE_ON_HUM_STOP) {               // change J: the sequence never stopped
    Serial.print(F("# RESUME t=")); Serial.print(elapsedSecF(now), 1);
    Serial.print(F(" RH=")); Serial.print(rh);
    Serial.print(F(" auto_resume=")); Serial.print(autoResumes);
    Serial.print(F("/")); Serial.print(MAX_AUTO_RESUMES);
    Serial.println(F(" humidifier=allowed sequence=unchanged"));
    return;
  }
  settleSamples = passRhMean = passRhSd = passRhSlope = passTMean = passTSlope = 0;
  conditionStart = now;                     // the stopped condition starts again
  resetWindow();
  Serial.print(F("# RESUME t=")); Serial.print(elapsedSecF(now), 1);
  Serial.print(F(" RH=")); Serial.print(rh);
  Serial.print(F(" auto_resume=")); Serial.print(autoResumes);
  Serial.print(F("/")); Serial.println(MAX_AUTO_RESUMES);
  printMarker("SETTLE", now);
}

// -------------------------- humidity failsafe -----------------------------
// Note 15. Back to normal: the condition settles again from the start.
void failsafeResume(unsigned long now, const char* why) {
  fsState = FS_NORMAL;
  fsRisingS = fsFallingS = 0;
  tSetActive = tSetBase;
  humCycleStart = 0;
  dutyMaxSince = 0; unreachWarned = false;
  settleSamples = passRhMean = passRhSd = passRhSlope = passTMean = passTSlope = 0;
  conditionStart = now;
  resetWindow();
  Serial.print(F("# FS_RESUME t=")); Serial.print(elapsedSecF(now), 1);
  Serial.print(F(" by=")); Serial.print(why);
  Serial.print(F(" RH=")); Serial.println(lastRh);
  printMarker("SETTLE", now);
}

// Returns true while the failsafe has taken over (heating or paused).
bool humidityFailsafe(unsigned long now, float rh, float slopePerMin) {
  if (!FS_ENABLE) return false;
  if (fsState == FS_NORMAL) {
    bool quiet  = humMode == HUM_OFF && humOnMs == 0 && !humBooting &&
                  humPhase == HP_RUN && now - mistEndMs >= FS_AFTER_MIST_MS;
    bool rising = rh > rhSet + RH_MEAN_TOL && slopePerMin >= FS_RISE_PER_MIN;   // change K: not decreasing
    fsRisingS = (quiet && rising) ? fsRisingS + 1 : 0;
    if (fsRisingS < FS_TRIGGER_S) return false;
    fsRisingS = fsFallingS = 0;
    fsState = FS_HEATING;
    fsHeatStart = fsStepAt = now;
    humOnMs = 0;
    setMist(false, "failsafe");
    if (recording) {
      recording = false;
      Serial.print(F("# REC_ABORTED t=")); Serial.print(elapsedSecF(now), 1);
      Serial.println(F(" reason=failsafe"));
    }
    tSetActive = min(tSetActive + FS_HEAT_STEP_C, FS_HEAT_MAX_C);
    Serial.print(F("# FAILSAFE t=")); Serial.print(elapsedSecF(now), 1);
    Serial.print(F(" RH=")); Serial.print(rh);
    Serial.print(F(" RH_set=")); Serial.print(rhSet);
    Serial.print(F(" slope_per_min=")); Serial.print(slopePerMin, 2);
    Serial.print(F(" -> RH above the band, not decreasing, no mist for 600 s, heating to T_active="));
    Serial.println(tSetActive);
    return true;
  }
  if (fsState == FS_HEATING) {
    fsFallingS = (slopePerMin < -FS_FALL_PER_MIN) ? fsFallingS + 1 : 0;
    bool fell    = fsFallingS >= FS_FALLING_S;
    bool tooLong = now - fsHeatStart >= FS_HEAT_MAX_MS;
    if (fell || tooLong) {
      fsState = FS_PAUSED;
      fsPausedAt = now;
      Serial.print(F("# FS_PAUSE t=")); Serial.print(elapsedSecF(now), 1);
      Serial.print(F(" RH=")); Serial.print(rh);
      Serial.print(fell ? F(" (RH falling for 30 s)") : F(" (heating time limit, RH not falling)"));
      Serial.print(F(" -> paused, heater holding T_active=")); Serial.print(tSetActive);
      Serial.println(F("; send r to resume"));
      return true;
    }
    if (fsFallingS == 0 && now - fsStepAt >= FS_STEP_WAIT_MS &&
        tSetActive < FS_HEAT_MAX_C - 0.1) {
      tSetActive = min(tSetActive + FS_HEAT_STEP_C, FS_HEAT_MAX_C);
      fsStepAt = now;
      Serial.print(F("# FAILSAFE t=")); Serial.print(elapsedSecF(now), 1);
      Serial.print(F(" RH still not falling, heating to T_active="));
      Serial.println(tSetActive);
    }
    return true;
  }
  // FS_PAUSED
  if (FS_AUTO_RESUME_MS > 0 && now - fsPausedAt >= FS_AUTO_RESUME_MS) {
    failsafeResume(now, "auto");
    return false;
  }
  return true;
}

// ------------------------------ per sample --------------------------------
void handleSample(unsigned long now) {
  float temp = 0, humidity = 0;
  error = sensor.measureSingleShot(REPEATABILITY_MEDIUM, false, temp, humidity);   // change C

  if (error != NO_ERROR) {
    sensorErrors++;                  // heaterOutput() and humidifierOutput() stop both
    if (sensorErrors >= SENSOR_FAULT_LIMIT) {
      humAllow = false;
      humOnMs = 0;
    }
    errorToString(error, errorMessage, sizeof errorMessage);
    Serial.print(F("# ERR t=")); Serial.print(elapsedSecF(now), 1);
    Serial.print(F(" n=")); Serial.print(sensorErrors);
    Serial.print(F(" heater=forced_off humidifier=forced_off ")); Serial.println(errorMessage);
    return;
  }
  sensorErrors = 0;

  float dew = dewPointC(temp, humidity);
  lastTemp = temp; lastRh = humidity; lastDew = dew;

  if (temp > T_ABS_MAX && !heaterLatchedOff) {
    heaterLatchedOff = true;
    heaterDuty = 0;
    abortRun(now, "over_temperature", false);
  }

  logDataLine(now, temp, humidity, dew);
  sampleCount++;

  if (safeHold) return;

  pushSample(temp, humidity);
  float rhMean  = winMean(rhBuf);
  float tMean   = winMean(tBuf);
  float rhSd    = winSD(rhBuf, rhMean);
  float rhSlopeLong  = winSlopeN(rhBuf, WIN);        // %/s  (stability)
  float tSlopeLong   = winSlopeN(tBuf, WIN);         // C/s  (stability)
  float rhSlopeShort = winSlopeN(rhBuf, SHORT_WIN);  // %/s  (prediction, guard)
  lastRhSd = rhSd;

  // ---- temperature ----
  bool boosted = thermalDehumidify(now, humidity);
  if (USE_PI_HEATER) heaterUpdatePI(temp, tSetActive, SENSOR_INTERVAL / 1000.0);
  else               heaterUpdateOnOff(temp, tSetActive);

  // ---- dry-down / done: no mist ----
  if (sequenceDone) {
    humAllow = false;
    if (drying && now - dryStart >= DRYDOWN_MS) {
      drying = false;
      heaterLatchedOff = true;
      heaterDuty = 0;
      Serial.print(F("# END t=")); Serial.print(elapsedSecF(now), 1);
      Serial.print(F(" heater off, RH=")); Serial.println(humidity);
    }
    return;
  }

  // ---- a humidity stop lifts by itself once the chamber is safe (note 13) ----
  if (runAborted) tryAutoResume(now, humidity, rhSlopeShort * 60.0);

  // ---- humidity safety and control ----
  float coldSurface = isnan(wallTempC) ? temp : min(temp, wallTempC);
  bool dewBlock  = dew > (coldSurface - DEW_MARGIN_C);
  bool guardBusy = runawayGuard(now, humidity, rhSlopeShort * 60.0);
  humAllow = !runAborted && !guardBusy && !boosted && !dewBlock
             && (humidity < RH_CEILING) && fsState == FS_NORMAL;
  if (!runAborted) updateHumidity(now, humidity, rhSlopeShort, tMean, tSlopeLong);

  if (seqHalted()) return;           // change J: a humidity stop lets the sequence go on

  // ---- humidity failsafe (note 15): heat, then pause everything ----
  if (humidityFailsafe(now, humidity, rhSlopeShort * 60.0)) {
    stableSince = 0;
    conditionStart = now;            // the sequence's timers stop while it acts
    return;
  }

  // ---- stability, recording, skipping ----
  if (boosted) {
    stableSince = 0;
    if (recording) {
      recording = false;
      Serial.print(F("# REC_ABORTED t=")); Serial.print(elapsedSecF(now), 1);
      Serial.println(F(" reason=tboost"));
    }
    return;
  }

  if (recording) {
    if (now - recordStart >= RECORD_DURATION) advanceCondition(now);
    return;
  }

  // A calibration burst deliberately disturbs RH: don't judge stability during it.
  if (humPhase != HP_RUN) {
    stableSince = 0;
    return;
  }

  if (bufCount >= WIN) {
    bool okRhMean  = fabs(rhMean - rhSet) <= RH_MEAN_TOL;
    bool okRhSd    = rhSd <= RH_SD_MAX;
    bool okRhSlope = fabs(rhSlopeLong * 60.0) <= RH_SLOPE_MAX;
    bool okTMean   = fabs(tMean - tSetBase) <= T_MEAN_TOL;
    bool okTSlope  = fabs(tSlopeLong * 60.0) <= T_SLOPE_MAX;
    settleSamples++;
    if (okRhMean)  passRhMean++;
    if (okRhSd)    passRhSd++;
    if (okRhSlope) passRhSlope++;
    if (okTMean)   passTMean++;
    if (okTSlope)  passTSlope++;

    if (okRhMean && okRhSd && okRhSlope && okTMean && okTSlope) {
      if (stableSince == 0) stableSince = now;
      if (now - stableSince >= DWELL_MS) {
        startRecording(now, tMean, rhMean, rhSd);
        return;
      }
    } else {
      stableSince = 0;
    }

    // Temperature has settled, the controller has asked for no mist and RH is
    // still too high: nothing in a humidifier-only chamber will bring it down.
    bool tooHumid = rhMean > rhSet + RH_MEAN_TOL;
    if (okTMean && tooHumid && humMode == HUM_OFF && humOnMs == 0) {
      if (tooHumidSince == 0) tooHumidSince = now;
      if (now - tooHumidSince >= SKIP_GRACE_MS) {
        if (RECORD_UNREACHED) {
          Serial.print(F("# WARN recording_off_target reason=too_humid t="));
          Serial.println(elapsedSecF(now), 1);
          startRecording(now, tMean, rhMean, rhSd);
        } else {
          skipCondition(now, "too_humid", tMean, rhMean);
        }
        return;
      }
    } else {
      tooHumidSince = 0;
    }
  }

  if (now - conditionStart >= SETTLE_TIMEOUT) {
    printSettleDiag(now);
    bool onTarget = (fabs(rhMean - rhSet) <= RH_MEAN_TOL) &&
                    (fabs(tMean - tSetBase) <= T_MEAN_TOL);
    if (onTarget || RECORD_UNREACHED) {
      if (onTarget) Serial.print(F("# WARN unstable_but_on_target t="));
      else          Serial.print(F("# WARN recording_off_target reason=unreachable t="));
      Serial.println(elapsedSecF(now), 1);
      startRecording(now, tMean, rhMean, rhSd);
    } else {
      skipCondition(now, "unreachable", tMean, rhMean);
    }
  }
}

// =============================== SETUP ====================================
void setup() {
  uint8_t resetCause = MCUSR;   // may already be cleared by some bootloaders
  MCUSR = 0;
  wdt_disable();

  // Humidifier power first: whatever the last run left behind, it is off from
  // here on, and it will power up STOPPED. The level is set before the pin
  // becomes an output, so an active-low module never sees a LOW blip.
  digitalWrite(powerPin, POWER_OFF_LEVEL);
  pinMode(powerPin, OUTPUT);
  powerOffSinceMs = millis();
  pinMode(relayPin, OUTPUT);  digitalWrite(relayPin, LOW);
  pinMode(heaterPin, OUTPUT); digitalWrite(heaterPin, LOW);

  Serial.begin(115200);
  while (!Serial) delay(10);

  if (BENCH_TEST) {
    Serial.println(F("# BENCH_TEST mode: heater off, no control, humidifier "
                     "power cut. Send m / q to test mist on / off; w, then p, c "
                     "or t to test presses."));
    return;               // no sensor, no watchdog, control never starts
  }

  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true);   // change B: a stuck bus errors out instead of hanging
#endif
  sensor.begin(Wire, SHT30_I2C_ADDR_44);
  sensor.stopMeasurement(); delay(1);
  sensor.softReset(); delay(100);
  // change C: no periodic mode; handleSample() takes one single-shot reading per sample.

  Serial.print(F("# CONFIG v3 stage2_chamber_mega read=single_shot rec_end=sequencer list="));
  for (int i = 0; i < N_COND; i++) {
    if (i) Serial.print(',');
    Serial.print(COND_T[i], 0); Serial.print('/'); Serial.print(COND_RH[i], 0);
  }
  Serial.print(F(" start=")); Serial.print(START_COND);
  Serial.print(F(" hum_stop=")); Serial.print(CONTINUE_ON_HUM_STOP ? F("continue") : F("halt"));
  Serial.print(F(" fs_trigger_s=")); Serial.print(FS_TRIGGER_S);
  Serial.print(F(" wire_timeout=25ms"));
  Serial.print(F(" heater=")); Serial.print(USE_PI_HEATER ? F("PI") : F("onoff"));
  Serial.print(F(" humidity=PI_duty period_s=")); Serial.print(HUM_PERIOD_MS / 1000UL);
  Serial.print(F(" hum_off=power_cut settle_ms=")); Serial.print(POWER_SETTLE_MS);
  Serial.print(F(" relay_active=")); Serial.print(POWER_RELAY_ACTIVE_HIGH ? F("high") : F("low"));
  Serial.print(F(" off_min_ms=")); Serial.print(POWER_OFF_MIN_MS);
  Serial.print(F(" tboost=")); Serial.print(TBOOST_ENABLE ? F("on") : F("off"));
  Serial.print(F(" failsafe=")); Serial.print(FS_ENABLE ? F("on") : F("off"));
  Serial.print(F(" ceiling=")); Serial.print(RH_CEILING);
  Serial.print(F(" abort=")); Serial.print(RH_ABORT_CEILING);
  Serial.print(F(" ref_first=")); Serial.print(REF_BLOCK_FIRST ? 1 : 0);
  Serial.print(F(" dew_margin=")); Serial.println(DEW_MARGIN_C);
  Serial.println(F("# COLUMNS t_sec,sample,Temp,RH,DewPt,heater_duty,heater_on,"
                   "hum_duty,hum_mode,hum_power,phase,cond,T_set,RH_set"));
  Serial.println(F("# hum_mode 0=OFF 1=CONT 2=INTERVAL | hum_power 0=cut 1=on | "
                   "phase 0=settle 1=record 2=aborted 3=drydown 4=done 5=safe_hold "
                   "8=failsafe_heating 9=failsafe_paused"));
  Serial.println(F("# cond 0=reference block (REF_TEMP / REF_RH), 1.. = grid point"));

  runStartMs = millis();
  lastSensorRead = runStartMs;
  lastStatusPrint = runStartMs;
  heaterWindowStart = runStartMs;
  conditionStart = runStartMs;
  boostAppliedTime = runStartMs;
  calPendingSince = runStartMs;
  refBlock = REF_BLOCK_FIRST;
  condIndex = START_COND - 1;                                    // change H
  tSetBase = refBlock ? REF_TEMP : COND_T[condIndex];
  tSetActive = tSetBase;
  rhSet = refBlock ? REF_RH : COND_RH[condIndex];
  resetWindow();

  if (resetCause & (1 << WDRF)) {
    safeHold = true;
    Serial.println(F("# SAFE_HOLD watchdog reset: heater off, humidifier power cut. "
                     "Check the chamber, then reset to start a new run."));
  } else {
    printMarker("SETTLE", runStartMs);
  }

  wdt_enable(WDTO_8S);
}

// ================================ LOOP ====================================
void loop() {
  if (BENCH_TEST) { benchLoop(); return; }

  unsigned long now = millis();
  wdt_reset();

  if (Serial.available()) {          // n = skip to the next condition, r = resume (note 15)
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      if (fsState != FS_NORMAL) failsafeResume(now, "operator");
      else Serial.println(F("# nothing to resume: the failsafe is not active"));
    } else if ((c == 'a' || c == 'A') && recording && !seqHalted() && !sequenceDone && !safeHold) {
      // change G: the PC sequencer has finished this condition's heater-voltage sweep
      Serial.print(F("# REC_DONE t=")); Serial.print(elapsedSecF(now), 1);
      Serial.print(F(" reason=vsweep_complete rec_s="));
      Serial.println((now - recordStart) / 1000UL);
      advanceCondition(now);
    } else if ((c == 'n' || c == 'N') && !seqHalted() && !sequenceDone && !safeHold) {
      if (fsState != FS_NORMAL) {
        Serial.println(F("# SKIP refused: the humidity failsafe is active, send r first"));
      } else {
        humPhase = HP_RUN;                          // drop a calibration in progress
        skipCondition(now, "operator", lastTemp, lastRh);
      }
    }
  }

  heaterOutput(now);
  humidifierOutput(now);

  if (now - lastSensorRead >= SENSOR_INTERVAL) {
    lastSensorRead += SENSOR_INTERVAL;                       // fixed rate
    if (now - lastSensorRead >= SENSOR_INTERVAL) lastSensorRead = now;  // badly late: resync
    handleSample(now);
  }

  if (now - lastStatusPrint >= STATUS_INTERVAL) {
    lastStatusPrint = now;
    printStatus(now);
  }
}
