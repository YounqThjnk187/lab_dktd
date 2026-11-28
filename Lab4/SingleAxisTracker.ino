/*
  SINGLE AXIS SOLAR TRACKER - adapted from the supplied v4.ino (Dual Axis V3)
  ESP32 classic, Arduino-ESP32 Core 3.x or 2.x, no ESP32Servo library.
  LDR L: GPIO34, R: GPIO35. 3V3 -- LDR -- ADC -- 10k -- GND.
  PAN: GPIO18, external regulated 5V servo supply, common GND.
  Serial 115200, newline: H = help, ? = parameters, Q = CSV toggle.
  Set STARTUP_SWEEP=true only for the optional safe-range sweep demonstration.
  Calibrate the direction and pulse/angle limits on the actual mechanism.
*/
#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <esp_arduino_version.h>

// ---------------- Hardware ----------------
constexpr uint8_t LDR_PINS[2] = {34, 35}; // L, R
constexpr uint8_t PAN_PIN = 18;
constexpr uint8_t PAN_CHANNEL = 0; // Core 2.x only
constexpr uint32_t PWM_FREQ = 50;
constexpr uint8_t PWM_BITS = 13;
constexpr float PWM_PERIOD_US = 20000.0f;
constexpr uint32_t PWM_MAX_DUTY = (1UL << PWM_BITS) - 1;
constexpr float PULSE_MIN_US = 1000.0f, PULSE_MAX_US = 2000.0f;

// ---------------- Mechanics ----------------
constexpr float PAN_HOME = 90.0f;
constexpr float PAN_MIN = 20.0f, PAN_MAX = 160.0f;
// Retain original PAN direction; verify on the actual one-axis rig.
constexpr float PAN_DIRECTION = -1.0f;
constexpr bool STARTUP_SWEEP = false; // true only for optional sweep

// ---------------- Timing / sampling ----------------
constexpr uint32_t CONTROL_MS = 20;        // matches the 50 Hz servo frame
constexpr uint32_t SERIAL_MS = 200;
constexpr uint8_t MEDIAN_N = 5;
constexpr uint16_t ADC_SAMPLE_GAP_US = 150;

// ---------------- Fixed control constants ----------------
constexpr float I_LIMIT_RATIO = 0.5f;      // |I term| <= ratio * maxSpeed
constexpr float HOME_KP = 1.5f;            // deg/s per deg of home error
constexpr float HOME_SPEED = 4.0f;         // deg/s, gentle return at dusk
constexpr float HOME_TOLERANCE = 0.3f;     // deg
constexpr float LIGHT_WAKE_RATIO = 1.5f;   // wake threshold = L * ratio
constexpr uint32_t DARK_CONFIRM_MS = 3000; // ignore passing clouds / hands
constexpr uint32_t LIGHT_CONFIRM_MS = 2000;

// ---------------- Saturation guard ----------------
constexpr bool ENABLE_SATURATION_GUARD = true;
constexpr uint16_t SATURATED_ADC = 4090;
constexpr float OTHER_LDR_MAX = 350.0f; // heuristic; strong asymmetric light can also trigger
constexpr uint32_t FAULT_CONFIRM_MS = 2000;

// ---------------- Live-tunable parameters ----------------
struct Tuning {
  float kp;         // deg/s per unit error
  float ki;         // deg/s per (unit error * s)
  float kd;         // deg/s per (unit error / s)
  float dbHigh;     // start moving above this |error|
  float dbLow;      // stop moving below this |error|
  float dTau;       // s, D-term low-pass time constant
  float emaAlpha;
  float maxSpeed;   // deg/s
  float maxAccel;   // deg/s^2
  float maxStepDeg; // deg per control cycle
  float minLight;   // average ADC (sum / 2) below which it is "night"
};

Tuning tune = {
  20.0f, 0.5f, 0.4f,
  0.06f, 0.03f,
  0.10f,
  0.20f,
  8.0f, 30.0f, 0.25f,
  125.0f,
};

// ---------------- Axis state ----------------
struct Axis {
  uint8_t pin, channel;
  float minDeg, maxDeg, home, direction;
  float angle;     // commanded angle [deg]
  float vel;       // actual ramped velocity, angle frame [deg/s]
  float integ;     // integral contribution, error frame [deg/s]
  float prevMeas;
  float dFilt;     // filtered d(measurement)/dt
  float err;       // last normalized error (for logging)
  float cmd;       // last PID velocity command, error frame (for logging)
  bool moving;     // Schmitt deadband state
  bool hasPrev;
  uint32_t lastDuty;
};

// Explicit prototypes avoid Arduino sketch preprocessor issues with custom types.
uint32_t angleToDuty(const Axis &ax, float angle);
void writeDuty(Axis &ax, uint32_t duty);
void outputAxis(Axis &ax);
void releaseAxis(Axis &ax);
void resetPid(Axis &ax);
bool atLimitPushingOut(const Axis &ax, float angleFrameVel);
float pidUpdate(Axis &ax, float meas, float dt);
void moveAxis(Axis &ax, float targetVel, float dt);
bool homeAxis(Axis &ax, float dt);
void sampleSensors(bool initialize = false);

Axis pan  = {PAN_PIN,  PAN_CHANNEL,  PAN_MIN,  PAN_MAX,  PAN_HOME,  PAN_DIRECTION,
             PAN_HOME,  0, 0, 0, 0, 0, 0, false, false, UINT32_MAX};
enum class Mode : uint8_t { TRACKING, HOMING, SLEEPING };
Mode mode = Mode::TRACKING;

float raw[2] = {0, 0};
float filtered[2] = {0, 0};
float gain[2] = {1, 1}; // calibrate only with controlled uniform light
uint32_t suspiciousSince[2] = {0, 0};
uint32_t lastControl = 0, lastSerial = 0;
uint32_t darkSince = 0, brightSince = 0, homeSince = 0;
bool darkPending = false, brightPending = false, homePending = false;
bool suspiciousPending[2] = {false, false};
constexpr uint32_t HOME_SETTLE_MS = 500;
bool csvEnabled = true;
const char *stateName = "INIT";

// =====================================================================
// Sensors
// =====================================================================
uint16_t medianRead(uint8_t pin) {
  uint16_t a[MEDIAN_N];
  for (uint8_t i = 0; i < MEDIAN_N; ++i) {
    a[i] = analogRead(pin);
    delayMicroseconds(ADC_SAMPLE_GAP_US);
  }
  for (uint8_t i = 1; i < MEDIAN_N; ++i) {
    uint16_t key = a[i];
    int j = i - 1;
    while (j >= 0 && a[j] > key) { a[j + 1] = a[j]; --j; }
    a[j + 1] = key;
  }
  return a[MEDIAN_N / 2];
}

void sampleSensors(bool initialize) {
  for (int i = 0; i < 2; ++i) {
    raw[i] = medianRead(LDR_PINS[i]);
    float calibrated = raw[i] * gain[i];
    filtered[i] = initialize ? calibrated
                : tune.emaAlpha * calibrated + (1.0f - tune.emaAlpha) * filtered[i];
  }
}

bool detectFault(uint32_t now, float rawTotal) {
  if (!ENABLE_SATURATION_GUARD) return false;
  bool fault = false;
  for (int i = 0; i < 2; ++i) {
    bool suspicious = raw[i] >= SATURATED_ADC &&
                      (rawTotal - raw[i]) <= OTHER_LDR_MAX;
    if (suspicious) {
      if (!suspiciousPending[i]) { suspiciousSince[i] = now; suspiciousPending[i] = true; }
      if (now - suspiciousSince[i] >= FAULT_CONFIRM_MS) fault = true;
    } else {
      suspiciousPending[i] = false;
    }
  }
  return fault;
}

// =====================================================================
// Servo output
// =====================================================================
bool initPwm() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttach(PAN_PIN, PWM_FREQ, PWM_BITS);
#else
  double f1 = ledcSetup(PAN_CHANNEL, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PAN_PIN, PAN_CHANNEL);
  return f1 > 0;
#endif
}

uint32_t angleToDuty(const Axis &ax, float angle) {
  angle = constrain(angle, ax.minDeg, ax.maxDeg);
  float pulse = PULSE_MIN_US + (PULSE_MAX_US - PULSE_MIN_US) * angle / 180.0f;
  return (uint32_t)lroundf((pulse / PWM_PERIOD_US) * PWM_MAX_DUTY);
}

// Skipping identical duty writes avoids re-latching the LEDC every cycle.
void writeDuty(Axis &ax, uint32_t duty) {
  if (duty == ax.lastDuty) return;
  ax.lastDuty = duty;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(ax.pin, duty);
#else
  ledcWrite(ax.channel, duty);
#endif
}

void outputAxis(Axis &ax) { writeDuty(ax, angleToDuty(ax, ax.angle)); }

// Duty 0 stops control pulses, not the 5V supply; holding behaviour depends on servo.
void releaseAxis(Axis &ax) { writeDuty(ax, 0); }

// =====================================================================
// Control
// =====================================================================
void resetPid(Axis &ax) {
  ax.integ = 0.0f;
  ax.dFilt = 0.0f;
  ax.hasPrev = false;
  ax.moving = false;
  ax.err = 0.0f;
  ax.cmd = 0.0f;
}

bool atLimitPushingOut(const Axis &ax, float angleFrameVel) {
  return (angleFrameVel > 0.0f && ax.angle >= ax.maxDeg - 1e-3f) ||
         (angleFrameVel < 0.0f && ax.angle <= ax.minDeg + 1e-3f);
}

// meas: normalized imbalance (setpoint 0). Returns velocity command in the
// error frame [deg/s]; caller applies the axis direction sign.
float pidUpdate(Axis &ax, float meas, float dt) {
  ax.err = meas;
  float absE = fabsf(meas);

  // D on the filtered measurement, updated every cycle (even in HOLD) so it is
  // primed and does not kick when the deadband releases or the error is
  // reshaped by the deadband offset below.
  float dRaw = ax.hasPrev ? (meas - ax.prevMeas) / dt : 0.0f;
  ax.prevMeas = meas;
  ax.hasPrev = true;
  ax.dFilt += (dt / (tune.dTau + dt)) * (dRaw - ax.dFilt);

  // Schmitt-trigger deadband.
  if (!ax.moving && absE > tune.dbHigh) ax.moving = true;
  else if (ax.moving && absE <= tune.dbLow) ax.moving = false;

  if (!ax.moving) {
    ax.integ = 0.0f; // bumpless re-entry
    ax.cmd = 0.0f;
    return 0.0f;
  }

  // Shift by DB_LOW so the command fades to exactly zero at the stop boundary.
  float e = copysignf(absE - tune.dbLow, meas);

  float kp = tune.kp;
  float ki = tune.ki;
  float kd = tune.kd;

  float p = kp * e;
  float d = constrain(kd * ax.dFilt, -tune.maxSpeed, tune.maxSpeed);
  float unsat = p + ax.integ + d;

  // Anti-windup: conditional integration + hard clamp.
  bool pushingSaturation = (unsat >  tune.maxSpeed && e > 0.0f) ||
                           (unsat < -tune.maxSpeed && e < 0.0f);
  bool pushingLimit = atLimitPushingOut(ax, ax.direction * e);
  if (!pushingSaturation && !pushingLimit) {
    float iLim = I_LIMIT_RATIO * tune.maxSpeed;
    ax.integ = constrain(ax.integ + ki * e * dt, -iLim, iLim);
  }

  ax.cmd = constrain(p + ax.integ + d, -tune.maxSpeed, tune.maxSpeed);
  return ax.cmd;
}

// Velocity ramp (accel limit) + per-cycle step clamp, in the angle frame.
void moveAxis(Axis &ax, float targetVel, float dt) {
  float dv = tune.maxAccel * dt;
  ax.vel += constrain(targetVel - ax.vel, -dv, dv);

  float step = constrain(ax.vel * dt, -tune.maxStepDeg, tune.maxStepDeg);
  ax.vel = step / dt; // keep the ramp state consistent with the real motion

  float want = ax.angle + step;
  float next = constrain(want, ax.minDeg, ax.maxDeg);
  if (next != want) ax.vel = 0.0f; // hit a mechanical limit
  ax.angle = next;
}

// Returns true when the axis has settled at home.
bool homeAxis(Axis &ax, float dt) {
  float diff = ax.home - ax.angle;
  float target = constrain(HOME_KP * diff, -HOME_SPEED, HOME_SPEED);
  moveAxis(ax, target, dt);
  if (fabsf(ax.home - ax.angle) < HOME_TOLERANCE && fabsf(ax.vel) < 0.2f) {
    ax.angle = ax.home;
    ax.vel = 0.0f;
    return true;
  }
  return false;
}

// =====================================================================
// Serial live tuning
// =====================================================================
struct Param { const char *key; float *ptr; float lo, hi; };

// Longer keys first so "DB" is not parsed as "D".
const Param PARAMS[] = {
  {"DB", &tune.dbHigh,     0.0f,  0.5f},
  {"DL", &tune.dbLow,      0.0f,  0.5f},
  {"DT", &tune.dTau,       0.0f,  2.0f},
  {"P",  &tune.kp,         0.0f,  500.0f},
  {"I",  &tune.ki,         0.0f,  500.0f},
  {"D",  &tune.kd,         0.0f,  100.0f},
  {"A",  &tune.emaAlpha,   0.01f, 1.0f},
  {"S",  &tune.maxSpeed,   0.5f,  60.0f},
  {"C",  &tune.maxAccel,   1.0f,  1000.0f},
  {"X",  &tune.maxStepDeg, 0.01f, 5.0f},
  {"L",  &tune.minLight,   0.0f,  4095.0f},
};

void printParams() {
  Serial.printf("# P=%.4f I=%.4f D=%.4f DB=%.4f DL=%.4f DT=%.3f A=%.3f\n",
                tune.kp, tune.ki, tune.kd, tune.dbHigh, tune.dbLow,
                tune.dTau, tune.emaAlpha);
  Serial.printf("# S=%.2f C=%.2f X=%.3f L=%.1f CSV=%d\n",
                tune.maxSpeed, tune.maxAccel, tune.maxStepDeg,
                tune.minLight, csvEnabled ? 1 : 0);
}

void printHelp() {
  Serial.println("# Commands: P<v> I<v> D<v> DB<v> DL<v> DT<v> A<v> S<v> C<v> X<v> L<v>");
  Serial.println("#           Q=toggle CSV  ?=params  H=help   e.g. P18  DB0.05  A0.15");
}

void handleCommand(char *line) {
  // Uppercase and strip spaces in place.
  char *w = line;
  for (char *r = line; *r; ++r) {
    if (!isspace((unsigned char)*r)) *w++ = (char)toupper((unsigned char)*r);
  }
  *w = '\0';
  if (line[0] == '\0') return;

  if (strcmp(line, "?") == 0) { printParams(); return; }
  if (strcmp(line, "H") == 0) { printHelp(); return; }
  if (strcmp(line, "Q") == 0) {
    csvEnabled = !csvEnabled;
    Serial.printf("# CSV %s\n", csvEnabled ? "ON" : "OFF");
    return;
  }

  for (const Param &p : PARAMS) {
    size_t n = strlen(p.key);
    if (strncmp(line, p.key, n) != 0) continue;

    const char *numStr = line + n;
    char *end = nullptr;
    float v = strtof(numStr, &end);
    if (end == numStr || *end != '\0' || !isfinite(v) || v < p.lo || v > p.hi) {
      Serial.printf("# ERR %s: value must be %.3f..%.3f\n", p.key, p.lo, p.hi);
      return;
    }
    *p.ptr = v;

    // Keep DB_LOW <= DB_HIGH.
    if (p.ptr == &tune.dbHigh) tune.dbLow = tune.dbHigh * 0.5f;
    if (p.ptr == &tune.dbLow && tune.dbLow > tune.dbHigh) tune.dbLow = tune.dbHigh;
    if (p.ptr == &tune.ki) { pan.integ = 0.0f; }

    Serial.printf("# OK %s=%.4f\n", p.key, *p.ptr);
    return;
  }
  Serial.printf("# ERR unknown command '%s' (H for help)\n", line);
}

void pollSerial() {
  static char buf[32];
  static uint8_t len = 0;
  static bool overflow = false;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (!overflow && len > 0) {
        buf[len] = '\0';
        handleCommand(buf);
      }
      len = 0;
      overflow = false;
    } else if (overflow) {
      // drop until end of line
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    } else {
      overflow = true;
      Serial.println("# ERR line too long");
    }
  }
}

// =====================================================================
// Logging
// =====================================================================
void printCsv(uint32_t now) {
  // DATA,ms,L,R,Lf,Rf,error,angle,velocity,state
  Serial.printf("DATA,%lu,%.0f,%.0f,%.1f,%.1f,%.4f,%.2f,%.2f,%s\n",
    (unsigned long)now, raw[0], raw[1], filtered[0], filtered[1],
    pan.err, pan.angle, pan.vel, stateName);
}

// Optional sweep using the same speed/acceleration/angle constraints.
void sweepDemo() {
  const float targets[] = {PAN_MIN, PAN_HOME, PAN_MAX, PAN_HOME};
  for (float target : targets) {
    uint32_t started = millis();
    while (fabsf(target - pan.angle) > 0.3f || fabsf(pan.vel) > 0.2f) {
      if ((uint32_t)(millis() - started) > 45000) {
        pan.vel = 0; outputAxis(pan);
        Serial.println("# Sweep timeout; check tuning"); return;
      }
      float v = constrain(HOME_KP * (target - pan.angle), -tune.maxSpeed, tune.maxSpeed);
      moveAxis(pan, v, CONTROL_MS / 1000.0f);
      outputAxis(pan); delay(CONTROL_MS);
    }
    pan.angle = target; pan.vel = 0; outputAxis(pan); delay(500);
  }
}

bool confirmed(bool condition, bool &pending, uint32_t &since,
               uint32_t now, uint32_t duration) {
  if (!condition) { pending = false; return false; }
  if (!pending) { pending = true; since = now; }
  return (uint32_t)(now - since) >= duration;
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  for (uint8_t pin : LDR_PINS) pinMode(pin, INPUT);
  if (!initPwm()) {
    Serial.println("ERROR: servo PWM initialization failed");
    while (true) delay(1000);
  }
  // First pulse commands HOME; center the unloaded mechanism before power-up.
  outputAxis(pan); delay(500);
  if (STARTUP_SWEEP) sweepDemo();
  sampleSensors(true);
  lastControl = lastSerial = millis();
  Serial.println("# Single Axis Solar Tracker | PID velocity + slew limit + night sleep");
  Serial.println("# DATA,ms,L,R,Lf,Rf,error,angle,velocity,state");
  Serial.println("# TRACK / HOLD / SENSOR_FAULT / HOMING / SLEEP");
  printHelp(); printParams();
}

void loop() {
  pollSerial();
  uint32_t now = millis();
  if ((uint32_t)(now - lastControl) < CONTROL_MS) return;
  float dt = (uint32_t)(now - lastControl) / 1000.0f;
  lastControl = now;
  dt = constrain(dt, 0.001f, 0.10f);
  sampleSensors();
  float rawTotal = raw[0] + raw[1];
  float total = filtered[0] + filtered[1];
  float avgLight = total * 0.5f;
  bool fault = detectFault(now, rawTotal);
  float wakeLevel = fminf(4095.0f, tune.minLight * LIGHT_WAKE_RATIO);
  bool darkConfirmed = confirmed(!fault && avgLight < tune.minLight,
                         darkPending, darkSince, now, DARK_CONFIRM_MS);
  bool brightConfirmed = confirmed(!fault && avgLight >= wakeLevel,
                         brightPending, brightSince, now, LIGHT_CONFIRM_MS);

  // Fault takes priority over all modes; sleeping stays without pulses.
  if (fault) {
    resetPid(pan); homePending = false;
    if (mode != Mode::SLEEPING) moveAxis(pan, 0.0f, dt);
    stateName = "SENSOR_FAULT";
  } else switch (mode) {
    case Mode::TRACKING: {
      if (darkConfirmed) {
        resetPid(pan); mode = Mode::HOMING; homePending = false;
        stateName = "HOMING"; break;
      }
      if (total <= 0.0f || (raw[0] >= SATURATED_ADC && raw[1] >= SATURATED_ADC)) {
        resetPid(pan); moveAxis(pan, 0.0f, dt); stateName = "HOLD"; break;
      }
      // Positive error means the left LDR is brighter.
      float e = (filtered[0] - filtered[1]) / total;
      float v = pidUpdate(pan, e, dt);
      moveAxis(pan, pan.direction * v, dt);
      stateName = (!pan.moving && fabsf(pan.vel) < 0.05f) ? "HOLD" : "TRACK";
      break;
    }
    case Mode::HOMING: {
      if (brightConfirmed) {
        mode = Mode::TRACKING; homePending = false; resetPid(pan);
        stateName = "TRACK"; break;
      }
      bool atHome = homeAxis(pan, dt);
      stateName = "HOMING";
      // Keep HOME pulses for a dwell; this does not prove physical arrival.
      if (confirmed(atHome, homePending, homeSince, now, HOME_SETTLE_MS)) {
        mode = Mode::SLEEPING; stateName = "SLEEP";
      }
      break;
    }
    case Mode::SLEEPING: {
      if (brightConfirmed) {
        pan.lastDuty = UINT32_MAX; resetPid(pan); pan.vel = 0;
        mode = Mode::TRACKING; stateName = "TRACK";
      } else stateName = "SLEEP";
      break;
    }
  }
  if (mode == Mode::SLEEPING) releaseAxis(pan); else outputAxis(pan);
  if (csvEnabled && (uint32_t)(now - lastSerial) >= SERIAL_MS) {
    lastSerial = now; printCsv(now);
  }
}
