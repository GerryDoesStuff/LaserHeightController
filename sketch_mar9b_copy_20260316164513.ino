/*
  Mega2560 + DRV8825 + MAX485 + Phoskey PDL-400 (Modbus RTU-like)

  Fixes included:
    1) Signed distance decoding: negative distances now decode correctly
       (distance register interpreted as signed 32-bit 16.16 fixed-point with 0.01 mm units).
    2) Motor enable/disable commands added + motion paths auto-enable the motor if disabled.

  Commands (all end with 'ok' or 'err ...'):
    HELP
    STATUS
    GET
    SET <mm>        - move to target and hold (maintain)
    GO <mm>         - move to target once and stop holding
    STOP
    MOTOR_ON        - enable stepper driver (DRV8825 EN = LOW)
    MOTOR_OFF       - disable stepper driver (DRV8825 EN = HIGH)
    CAL <steps_per_mm>
    PID <kp> <ki> <kd>
    ATUNE <amp_mm_s> <cycles> <noise_mm>
    ATUNE_STOP
    ZERO / UNZERO
    SETMIN / SETMAX
    LIMITS
    A1READ
    CLRFAULT

  Pins
    DRV8825: DIR=32, STEP=34, SLP=36, EN=46
    MAX485:  DI -> TX1 (18), RO -> RX1 (19), DE=2, RE=3
    Buttons: 50 (jog-), 51 (jog+), wired to GND when pressed (INPUT_PULLUP)
    Analog:  A1 is read directly (PDL-400 I/O output)

  Wiring note
    Serial1: TX1=18, RX1=19. MAX485 DI must connect to TX1, RO to RX1.
*/

#include <AccelStepper.h>
#include <math.h>

// ---------------- Pins ----------------
static const uint8_t PIN_DIR = 32;
static const uint8_t PIN_STEP = 34;
static const uint8_t PIN_SLP = 36;
static const uint8_t PIN_EN  = 46;

static const uint8_t PIN_RS485_DE = 2;
static const uint8_t PIN_RS485_RE = 3;

static const uint8_t PIN_BTN_NEG = 50;
static const uint8_t PIN_BTN_POS = 51;

// ---------------- Stepper setup ----------------
AccelStepper stepper(AccelStepper::DRIVER, PIN_STEP, PIN_DIR);

// Mechanics: MUST set correctly
volatile float STEPS_PER_MM = 320.0f;   // set via CAL command

// Speeds (steps/s)
volatile float JOG_FINE_SPS = 150.0f;
volatile float JOG_SLOW_SPS = 800.0f;
volatile float JOG_FAST_SPS = 4000.0f;

static const uint32_t JOG_FINE_MS = 500UL;
static const uint32_t JOG_FAST_MS = 5000UL;

volatile float MAX_SPS      = 6000.0f;
volatile float ACCEL_SPS2   = 8000.0f;

// ---------------- Motor enable state ----------------
volatile bool motorEnabled = true; // reflects requested driver enable state (not sleep pin)

// ---------------- Control loop ----------------
struct PID {
  float kp = 200.0f;
  float ki = 0.0f;
  float kd = 0.0f;
  float i  = 0.0f;
  float prevErr = 0.0f;
} pid;

volatile bool closedLoopEnabled = false;  // SET mode
volatile bool goActive = false;           // GO mode (one-shot)
volatile float setpoint_mm = 0.0f;

// Limits
volatile bool limitsConfigured = false;
volatile float minDist_mm = 0.0f;
volatile float maxDist_mm = 0.0f;
volatile long  minSteps   = 0;
volatile long  maxSteps   = 0;

// Fault handling
volatile bool faulted = false;
volatile uint8_t commFailCount = 0;
static const uint8_t COMM_FAIL_LIMIT = 5;

// ---------------- Sensor / Modbus ----------------
static const uint8_t SENSOR_ADDR = 0x01;
static const uint32_t SENSOR_BAUD = 9600;

static const uint16_t REG_DISTANCE = 0x003B;     // 2 regs
static const uint16_t COIL_ZERO_ADJ = 0x0002;    // write coil via 0x05

// Timing
static const uint32_t SENSOR_PERIOD_MS = 20; // 50 Hz reads
uint32_t lastSensorMs = 0;
float lastMeas_mm = NAN;

// Measurement smoothing
static float measFilt_mm = NAN;
static const float MEAS_ALPHA = 0.2f;

// Speed smoothing / slew limiting
volatile float targetSpeed_sps = 0.0f;
volatile float currentSpeed_sps = 0.0f;
volatile float SPEED_SLEW_SPS2 = 12000.0f; // steps/s^2
static uint32_t lastSlewUs = 0;

// Button press timing
struct PressState {
  bool prev = false;
  uint32_t tDown = 0;
} btnPos, btnNeg;

// Closed-loop motion shaping
volatile float POS_DEADBAND_MM = 0.05f;
volatile float MIN_SPEED_SPS   = 200.0f;

// ---------------- Auto-tune (relay method) ----------------
struct AutoTune {
  bool active = false;

  float relayAmp_mm_s = 2.0f;
  float noiseBand_mm = 0.02f;
  uint8_t cyclesTarget = 6;

  int8_t relayState = +1;

  float pvMax = -1e9f;
  float pvMin = +1e9f;

  uint32_t prevCycleMs = 0;
  uint8_t  halfSwitchCount = 0;

  uint8_t cyclesDone = 0;
  float sumPeriod_s = 0.0f;
  float sumAmp_mm = 0.0f;

  uint32_t startMs = 0;
} atune;

// ---------------- Serial command input ----------------
String line;

// ---------------- Reply helpers ----------------
void reply_ok() { Serial.println(F("ok")); }
void reply_err(const __FlashStringHelper* msg) { Serial.print(F("err ")); Serial.println(msg); }

// ---------------- Motor helpers ----------------
// DRV8825 EN is active-low: LOW = enabled, HIGH = disabled
void motorOn() {
  digitalWrite(PIN_EN, LOW);
  motorEnabled = true;
}
void motorOff() {
  digitalWrite(PIN_EN, HIGH);
  motorEnabled = false;
  targetSpeed_sps = 0.0f;
}
void ensureMotorOnForMotion() {
  if (!motorEnabled) motorOn();
}

// ---------------- Utilities ----------------
static inline void rs485TxEnable(bool en) {
  digitalWrite(PIN_RS485_DE, en ? HIGH : LOW);
  digitalWrite(PIN_RS485_RE, en ? HIGH : LOW);
}

uint16_t modbusCRC16(const uint8_t* buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

// Read holding registers (0x03)
bool modbusReadRegs(uint8_t addr, uint16_t reg, uint16_t count, uint16_t* out) {
  uint8_t req[8];
  req[0] = addr;
  req[1] = 0x03;
  req[2] = (uint8_t)(reg >> 8);
  req[3] = (uint8_t)(reg & 0xFF);
  req[4] = (uint8_t)(count >> 8);
  req[5] = (uint8_t)(count & 0xFF);
  uint16_t crc = modbusCRC16(req, 6);
  req[6] = (uint8_t)(crc & 0xFF);
  req[7] = (uint8_t)(crc >> 8);

  const uint8_t expectedLen = 5 + 2 * count;

  while (Serial1.available()) Serial1.read();

  rs485TxEnable(true);
  delayMicroseconds(50);
  Serial1.write(req, sizeof(req));
  Serial1.flush();
  delayMicroseconds(50);
  rs485TxEnable(false);

  uint8_t resp[64];
  uint32_t t0 = millis();
  uint8_t idx = 0;
  while ((millis() - t0) < 50) {
    while (Serial1.available() && idx < sizeof(resp)) {
      resp[idx++] = (uint8_t)Serial1.read();
    }
    if (idx >= expectedLen) break;
  }
  if (idx != expectedLen) return false;

  uint16_t rcrc = (uint16_t)resp[idx - 2] | ((uint16_t)resp[idx - 1] << 8);
  uint16_t ccrc = modbusCRC16(resp, idx - 2);
  if (rcrc != ccrc) return false;

  if (resp[0] != addr || resp[1] != 0x03) return false;
  if (resp[2] != (uint8_t)(2 * count)) return false;

  for (uint16_t i = 0; i < count; i++) {
    out[i] = ((uint16_t)resp[3 + 2 * i] << 8) | (uint16_t)resp[4 + 2 * i];
  }
  return true;
}

// Write single coil (0x05)
bool modbusWriteCoil(uint8_t addr, uint16_t coil, bool on) {
  uint8_t req[8];
  req[0] = addr;
  req[1] = 0x05;
  req[2] = (uint8_t)(coil >> 8);
  req[3] = (uint8_t)(coil & 0xFF);
  req[4] = on ? 0xFF : 0x00;
  req[5] = 0x00;
  uint16_t crc = modbusCRC16(req, 6);
  req[6] = (uint8_t)(crc & 0xFF);
  req[7] = (uint8_t)(crc >> 8);

  while (Serial1.available()) Serial1.read();

  rs485TxEnable(true);
  delayMicroseconds(50);
  Serial1.write(req, sizeof(req));
  Serial1.flush();
  delayMicroseconds(50);
  rs485TxEnable(false);

  uint8_t resp[8];
  uint32_t t0 = millis();
  uint8_t idx = 0;
  while ((millis() - t0) < 50) {
    while (Serial1.available() && idx < 8) resp[idx++] = (uint8_t)Serial1.read();
    if (idx >= 8) break;
  }
  if (idx != 8) return false;

  uint16_t rcrc = (uint16_t)resp[6] | ((uint16_t)resp[7] << 8);
  uint16_t ccrc = modbusCRC16(resp, 6);
  if (rcrc != ccrc) return false;

  for (uint8_t i = 0; i < 6; i++) if (resp[i] != req[i]) return false;
  return true;
}

// --------- FIX #1: signed distance decoding ----------
bool readDistanceMm(float &mmOut) {
  uint16_t regs[2];
  if (!modbusReadRegs(SENSOR_ADDR, REG_DISTANCE, 2, regs)) return false;

  // Combine into signed 32-bit (two's complement).
  // High word contains sign for negative values.
  int32_t raw = (int32_t)(((uint32_t)regs[0] << 16) | (uint32_t)regs[1]);

  // 16.16 fixed-point with 0.01 mm units:
  // mm = raw / (65536 * 100)
  mmOut = (float)raw / 6553600.0f;
  return true;
}

// ---------------- Fault handling ----------------
void applyFault(const __FlashStringHelper* reason) {
  faulted = true;
  closedLoopEnabled = false;
  goActive = false;
  atune.active = false;
  targetSpeed_sps = 0.0f;
  stepper.stop();

  motorOff(); // also sets motorEnabled=false

  Serial.print(F("FAULT "));
  Serial.println(reason);
}

void clearFault() {
  faulted = false;
  commFailCount = 0;
  // Do not force-enable motor here; keep user state.
}

// ---------------- Limits helpers ----------------
void enforceSoftLimitsOnSpeed() {
  if (!limitsConfigured) return;

  long p = stepper.currentPosition();

  if (p <= minSteps && targetSpeed_sps < 0) targetSpeed_sps = 0;
  if (p >= maxSteps && targetSpeed_sps > 0) targetSpeed_sps = 0;
}

// ---------------- Jog logic ----------------
float jogSpeedFromHold(uint32_t heldMs) {
  if (heldMs < JOG_FINE_MS) return JOG_FINE_SPS;
  if (heldMs < JOG_FAST_MS) return JOG_SLOW_SPS;
  return JOG_FAST_SPS;
}

void handleJogButtons() {
  bool pos = (digitalRead(PIN_BTN_POS) == LOW);
  bool neg = (digitalRead(PIN_BTN_NEG) == LOW);

  auto updatePress = [](PressState &ps, bool now) {
    if (now && !ps.prev) ps.tDown = millis();
    ps.prev = now;
  };

  updatePress(btnPos, pos);
  updatePress(btnNeg, neg);

  if (faulted) return;
  if (atune.active) return;

  if (pos && neg) {
    targetSpeed_sps = 0;
    return;
  }

  if (pos) {
    ensureMotorOnForMotion();   // FIX #2
    closedLoopEnabled = false;
    goActive = false;
    uint32_t held = millis() - btnPos.tDown;
    targetSpeed_sps = +jogSpeedFromHold(held);
  } else if (neg) {
    ensureMotorOnForMotion();   // FIX #2
    closedLoopEnabled = false;
    goActive = false;
    uint32_t held = millis() - btnNeg.tDown;
    targetSpeed_sps = -jogSpeedFromHold(held);
  } else {
    if (!closedLoopEnabled && !goActive) targetSpeed_sps = 0;
  }
}

// ---------------- Speed slew (only place we call stepper.setSpeed) ----------------
void updateSpeedSlew() {
  uint32_t nowUs = micros();
  if (lastSlewUs == 0) lastSlewUs = nowUs;
  float dt = (nowUs - lastSlewUs) * 1e-6f;
  lastSlewUs = nowUs;
  if (dt <= 0) return;

  float maxDelta = SPEED_SLEW_SPS2 * dt;
  float delta = targetSpeed_sps - currentSpeed_sps;

  if (delta >  maxDelta) delta =  maxDelta;
  if (delta < -maxDelta) delta = -maxDelta;

  currentSpeed_sps += delta;
  stepper.setSpeed(currentSpeed_sps);
}

// ---------------- Shared position controller (writes targetSpeed_sps) ----------------
void runPositionControl(float meas_mm, float dt_s) {
  if (faulted) return;
  if (atune.active) return;
  if (!closedLoopEnabled && !goActive) return;

  ensureMotorOnForMotion(); // FIX #2

  if (limitsConfigured) {
    if (meas_mm < (minDist_mm - 1.0f) || meas_mm > (maxDist_mm + 1.0f)) {
      applyFault(F("distance_out_of_range"));
      return;
    }
  }

  float err = setpoint_mm - meas_mm;

  if (fabs(err) <= POS_DEADBAND_MM) {
    pid.i = 0.0f;
    pid.prevErr = err;
    targetSpeed_sps = 0.0f;

    if (goActive) {
      goActive = false;
      closedLoopEnabled = false;
    }
    return;
  }

  pid.i += err * dt_s;
  float derr = (dt_s > 0) ? (err - pid.prevErr) / dt_s : 0.0f;
  pid.prevErr = err;

  float v_mm_s = pid.kp * err + pid.ki * pid.i + pid.kd * derr;

  float v_sps = v_mm_s * STEPS_PER_MM;
  if (v_sps > MAX_SPS) v_sps = MAX_SPS;
  if (v_sps < -MAX_SPS) v_sps = -MAX_SPS;

  if (fabs(v_sps) < MIN_SPEED_SPS) {
    v_sps = (v_sps >= 0) ? MIN_SPEED_SPS : -MIN_SPEED_SPS;
  }

  targetSpeed_sps = v_sps;
}

// ---------------- Auto-tune (relay / limit cycle) ----------------
void startAutoTune(float relayAmp_mm_s, uint8_t cycles, float noiseBand_mm) {
  if (faulted) return;

  ensureMotorOnForMotion(); // FIX #2

  atune.active = true;
  closedLoopEnabled = false;
  goActive = false;

  atune.relayAmp_mm_s = relayAmp_mm_s;
  atune.cyclesTarget = cycles;
  atune.noiseBand_mm = noiseBand_mm;

  atune.relayState = +1;
  atune.pvMax = -1e9f;
  atune.pvMin = +1e9f;

  atune.prevCycleMs = 0;
  atune.halfSwitchCount = 0;

  atune.cyclesDone = 0;
  atune.sumPeriod_s = 0.0f;
  atune.sumAmp_mm = 0.0f;

  atune.startMs = millis();

  float v_sps = (float)atune.relayState * atune.relayAmp_mm_s * STEPS_PER_MM;
  if (v_sps > MAX_SPS) v_sps = MAX_SPS;
  if (v_sps < -MAX_SPS) v_sps = -MAX_SPS;
  targetSpeed_sps = v_sps;

  Serial.println(F("ATUNE_START"));
}

void autoTuneStep(float meas_mm) {
  if (!atune.active || faulted) return;
  if (!isfinite(meas_mm)) return;

  uint32_t now = millis();
  if ((now - atune.startMs) < 500UL) {
    float v_sps = (float)atune.relayState * atune.relayAmp_mm_s * STEPS_PER_MM;
    if (v_sps > MAX_SPS) v_sps = MAX_SPS;
    if (v_sps < -MAX_SPS) v_sps = -MAX_SPS;
    targetSpeed_sps = v_sps;
    return;
  }

  float err = setpoint_mm - meas_mm;

  if (meas_mm > atune.pvMax) atune.pvMax = meas_mm;
  if (meas_mm < atune.pvMin) atune.pvMin = meas_mm;

  bool switchNow = false;
  if (atune.relayState > 0) {
    if (err < -atune.noiseBand_mm) switchNow = true;
  } else {
    if (err > +atune.noiseBand_mm) switchNow = true;
  }

  if (switchNow) {
    atune.relayState = -atune.relayState;
    atune.halfSwitchCount++;

    if (atune.halfSwitchCount >= 2) {
      if (atune.prevCycleMs != 0) {
        uint32_t dt_ms = now - atune.prevCycleMs;
        float period_s = dt_ms / 1000.0f;

        float a_mm = (atune.pvMax - atune.pvMin) * 0.5f;

        if (a_mm > 1e-4f && period_s > 1e-3f) {
          atune.sumPeriod_s += period_s;
          atune.sumAmp_mm += a_mm;
          atune.cyclesDone++;
        }
      }

      atune.prevCycleMs = now;
      atune.halfSwitchCount = 0;
      atune.pvMax = -1e9f;
      atune.pvMin = +1e9f;
    }
  }

  float v_sps = (float)atune.relayState * atune.relayAmp_mm_s * STEPS_PER_MM;
  if (v_sps > MAX_SPS) v_sps = MAX_SPS;
  if (v_sps < -MAX_SPS) v_sps = -MAX_SPS;
  targetSpeed_sps = v_sps;

  if (atune.cyclesDone >= atune.cyclesTarget) {
    float Tu = atune.sumPeriod_s / (float)atune.cyclesDone;
    float a  = atune.sumAmp_mm / (float)atune.cyclesDone;
    float d  = atune.relayAmp_mm_s;

    float Ku = (4.0f * d) / (3.1415926f * a);

    pid.kp = 0.6f * Ku;
    pid.ki = 1.2f * Ku / Tu;
    pid.kd = 0.075f * Ku * Tu;

    pid.i = 0.0f;
    pid.prevErr = 0.0f;

    atune.active = false;
    closedLoopEnabled = true;

    Serial.print(F("ATUNE_DONE Ku=")); Serial.print(Ku, 6);
    Serial.print(F(" Tu=")); Serial.print(Tu, 6);
    Serial.print(F(" PID ")); Serial.print(pid.kp, 6);
    Serial.print(F(" ")); Serial.print(pid.ki, 6);
    Serial.print(F(" ")); Serial.println(pid.kd, 6);
    Serial.println(F("ok"));
  }
}

// ---------------- Status/help ----------------
void printHelp() {
  Serial.println(F("Commands (final line is 'ok' or 'err ...'):"));
  Serial.println(F("HELP              - Show this list."));
  Serial.println(F("STATUS            - Print current measured distance and mode (IDLE/SET/GO)."));
  Serial.println(F("GET               - Read distance once and print it (DIST_MM ...)."));
  Serial.println(F("SET <mm>          - Move to target and maintain position."));
  Serial.println(F("GO <mm>           - Move to target once, then stop maintaining."));
  Serial.println(F("STOP              - Stop motion and exit SET/GO/ATUNE."));
  Serial.println(F("MOTOR_ON          - Enable stepper driver (DRV8825 EN=LOW)."));
  Serial.println(F("MOTOR_OFF         - Disable stepper driver (DRV8825 EN=HIGH)."));
  Serial.println(F("CAL <steps_per_mm>- Set steps/mm scaling."));
  Serial.println(F("PID <kp> <ki> <kd>- Set PID gains."));
  Serial.println(F("ATUNE <amp> <cyc> <noise> - Auto tune PID (relay oscillation)."));
  Serial.println(F("ATUNE_STOP        - Abort auto-tune and stop motion."));
  Serial.println(F("ZERO / UNZERO     - Toggle sensor zero-adjust coil."));
  Serial.println(F("SETMIN / SETMAX   - Capture current distance+steps as soft limits."));
  Serial.println(F("LIMITS            - Print soft limit configuration."));
  Serial.println(F("A1READ            - Read analog A1 (raw ADC and volts)."));
  Serial.println(F("CLRFAULT          - Clear fault (does not force motor enable)."));
  Serial.println(F("Jog buttons (50/51)- manual override while held: 0-0.5s fine, 0.5-5s slow, >5s fast."));
}

void printStatus() {
  Serial.print(F("meas_mm=")); Serial.print(lastMeas_mm, 3);
  Serial.print(F(" set_mm=")); Serial.print(setpoint_mm, 3);
  Serial.print(F(" mode="));
  if (goActive) Serial.print(F("GO"));
  else if (closedLoopEnabled) Serial.print(F("SET"));
  else Serial.print(F("IDLE"));
  Serial.print(F(" motor=")); Serial.print(motorEnabled ? 1 : 0);
  Serial.print(F(" steps=")); Serial.print(stepper.currentPosition());
  Serial.print(F(" speed_sps=")); Serial.print(stepper.speed(), 1);
  Serial.print(F(" fault=")); Serial.print(faulted ? 1 : 0);
  Serial.print(F(" commFail=")); Serial.print(commFailCount);
  Serial.print(F(" pid=")); Serial.print(pid.kp, 3); Serial.print(F(",")); Serial.print(pid.ki, 3); Serial.print(F(",")); Serial.print(pid.kd, 3);
  Serial.println();
}

// ---------------- Command handler ----------------
void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  String u = cmd;
  u.toUpperCase();

  if (u == "HELP") { printHelp(); reply_ok(); return; }
  if (u == "STATUS") { printStatus(); reply_ok(); return; }
  if (u == "CLRFAULT") { clearFault(); reply_ok(); return; }

  if (u == "MOTOR_ON") { motorOn(); reply_ok(); return; }
  if (u == "MOTOR_OFF") { motorOff(); reply_ok(); return; }

  if (u == "STOP") {
    closedLoopEnabled = false;
    goActive = false;
    atune.active = false;
    targetSpeed_sps = 0.0f;
    reply_ok();
    return;
  }

  if (u == "A1READ") {
    int raw = analogRead(A1);
    float volts = raw * (5.0f / 1023.0f);
    Serial.print(F("A1 RAW ")); Serial.print(raw);
    Serial.print(F(" V ")); Serial.println(volts, 4);
    reply_ok();
    return;
  }

  if (u == "GET") {
    float mm;
    if (!readDistanceMm(mm)) { reply_err(F("read")); return; }
    Serial.print(F("DIST_MM ")); Serial.println(mm, 3);
    reply_ok();
    return;
  }

  if (u.startsWith("SET ")) {
    ensureMotorOnForMotion(); // FIX #2
    setpoint_mm = cmd.substring(4).toFloat();
    closedLoopEnabled = true;
    goActive = false;
    atune.active = false;
    reply_ok();
    return;
  }

  if (u.startsWith("GO ")) {
    ensureMotorOnForMotion(); // FIX #2
    setpoint_mm = cmd.substring(3).toFloat();
    goActive = true;
    closedLoopEnabled = false;
    atune.active = false;
    reply_ok();
    return;
  }

  if (u.startsWith("CAL ")) {
    float v = cmd.substring(4).toFloat();
    if (!(v > 0.0f)) { reply_err(F("cal")); return; }
    STEPS_PER_MM = v;
    reply_ok();
    return;
  }

  if (u.startsWith("PID ")) {
    int a = cmd.indexOf(' ');
    int b = cmd.indexOf(' ', a + 1);
    int c = cmd.indexOf(' ', b + 1);
    if (a < 0 || b < 0 || c < 0) { reply_err(F("pid_args")); return; }

    float kp = cmd.substring(a + 1, b).toFloat();
    float ki = cmd.substring(b + 1, c).toFloat();
    float kd = cmd.substring(c + 1).toFloat();

    pid.kp = kp; pid.ki = ki; pid.kd = kd;
    pid.i = 0; pid.prevErr = 0;
    reply_ok();
    return;
  }

  if (u.startsWith("ATUNE ")) {
    int a = cmd.indexOf(' ');
    int b = cmd.indexOf(' ', a + 1);
    int c = cmd.indexOf(' ', b + 1);
    if (a < 0 || b < 0 || c < 0) { reply_err(F("atune_args")); return; }

    float amp = cmd.substring(a + 1, b).toFloat();
    int cyc   = cmd.substring(b + 1, c).toInt();
    float nb  = cmd.substring(c + 1).toFloat();

    if (amp <= 0.0f || cyc < 3 || cyc > 20 || nb < 0.0f) { reply_err(F("atune_range")); return; }

    startAutoTune(amp, (uint8_t)cyc, nb);
    reply_ok();
    return;
  }

  if (u == "ATUNE_STOP") {
    atune.active = false;
    targetSpeed_sps = 0.0f;
    reply_ok();
    return;
  }

  if (u == "ZERO") {
    if (!modbusWriteCoil(SENSOR_ADDR, COIL_ZERO_ADJ, true)) { reply_err(F("zero")); return; }
    reply_ok();
    return;
  }

  if (u == "UNZERO") {
    if (!modbusWriteCoil(SENSOR_ADDR, COIL_ZERO_ADJ, false)) { reply_err(F("unzero")); return; }
    reply_ok();
    return;
  }

  if (u == "SETMIN") {
    float mm;
    if (!readDistanceMm(mm)) { reply_err(F("read")); return; }
    minDist_mm = mm;
    minSteps = stepper.currentPosition();
    limitsConfigured = true;
    reply_ok();
    return;
  }

  if (u == "SETMAX") {
    float mm;
    if (!readDistanceMm(mm)) { reply_err(F("read")); return; }
    maxDist_mm = mm;
    maxSteps = stepper.currentPosition();
    limitsConfigured = true;
    reply_ok();
    return;
  }

  if (u == "LIMITS") {
    Serial.print(F("limitsConfigured=")); Serial.println(limitsConfigured ? 1 : 0);
    Serial.print(F("minDist_mm=")); Serial.println(minDist_mm, 3);
    Serial.print(F("maxDist_mm=")); Serial.println(maxDist_mm, 3);
    Serial.print(F("minSteps=")); Serial.println(minSteps);
    Serial.print(F("maxSteps=")); Serial.println(maxSteps);
    reply_ok();
    return;
  }

  reply_err(F("unknown"));
}

// ---------------- Serial line reader ----------------
void readSerialLine() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (line.length()) {
        String cmd = line;
        line = "";
        handleCommand(cmd);
      }
    } else {
      if (line.length() < 200) line += ch;
    }
  }
}

// ---------------- Setup/loop ----------------
void setup() {
  pinMode(PIN_SLP, OUTPUT);
  digitalWrite(PIN_SLP, HIGH);

  pinMode(PIN_EN, OUTPUT);
  motorOn(); // sets motorEnabled=true

  pinMode(PIN_RS485_DE, OUTPUT);
  pinMode(PIN_RS485_RE, OUTPUT);
  rs485TxEnable(false);

  pinMode(PIN_BTN_POS, INPUT_PULLUP);
  pinMode(PIN_BTN_NEG, INPUT_PULLUP);

  Serial.begin(115200);
  Serial1.begin(SENSOR_BAUD);

  stepper.setMaxSpeed(MAX_SPS);
  stepper.setAcceleration(ACCEL_SPS2);

  targetSpeed_sps = 0.0f;
  currentSpeed_sps = 0.0f;
  stepper.setSpeed(0.0f);
  lastSlewUs = micros();
}

void loop() {
  readSerialLine();

  uint32_t now = millis();
  static uint32_t lastCtrlMs = 0;

  if (now - lastSensorMs >= SENSOR_PERIOD_MS) {
    lastSensorMs = now;

    float mm;
    if (readDistanceMm(mm)) {
      if (!isfinite(measFilt_mm)) measFilt_mm = mm;
      measFilt_mm = MEAS_ALPHA * mm + (1.0f - MEAS_ALPHA) * measFilt_mm;

      lastMeas_mm = measFilt_mm;
      commFailCount = 0;

      float dt_s = (lastCtrlMs == 0) ? (SENSOR_PERIOD_MS / 1000.0f)
                                     : ((now - lastCtrlMs) / 1000.0f);
      lastCtrlMs = now;

      if (atune.active) autoTuneStep(measFilt_mm);
      else runPositionControl(measFilt_mm, dt_s);
    } else {
      commFailCount++;
      if (commFailCount >= COMM_FAIL_LIMIT) {
        applyFault(F("rs485_comm_loss"));
      }
    }
  }

  handleJogButtons();
  enforceSoftLimitsOnSpeed();
  updateSpeedSlew();

  stepper.runSpeed();
}