/* CE212 - Lab 5: Dual Axis Solar Tracker / FSM & safety
   Based on v4.ino; Arduino-ESP32 Core 3.x recommended; Core 2.x branch included.
   GPIO 23 button -> GND (INPUT_PULLUP). Existing LDR and servo wiring unchanged.
   Serial 115200, Newline: AUTO, MANUAL, LEFT, RIGHT, UP, DOWN, IDLE,
   STOP, CLEAR, HANG, HELP. HANG only in IDLE; unload mechanism first.
   Boot IDLE, no PWM until operator starts. FAILSAFE holds last commanded angle
   if PWM was enabled. No encoder, no certified emergency stop.
*/
#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <esp_arduino_version.h>
#include <esp_task_wdt.h>
#include <esp_system.h>

// ---------------- Hardware ----------------
constexpr uint8_t LDR_PINS[4] = {34, 35, 32, 33}; // TL TR BL BR
constexpr uint8_t PAN_PIN = 18, TILT_PIN = 19;
constexpr uint8_t PAN_CHANNEL = 0, TILT_CHANNEL = 1; // Core 2.x only
constexpr uint32_t PWM_FREQ = 50;
constexpr uint8_t PWM_BITS = 13;
constexpr float PWM_PERIOD_US = 20000.0f;
constexpr uint32_t PWM_MAX_DUTY = (1UL << PWM_BITS) - 1;
constexpr float PULSE_MIN_US = 1000.0f, PULSE_MAX_US = 2000.0f;

// ---------------- Mechanics ----------------
constexpr float PAN_HOME = 90.0f, TILT_HOME = 90.0f;
constexpr float PAN_MIN = 20.0f, PAN_MAX = 160.0f;
constexpr float TILT_MIN = 20.0f, TILT_MAX = 160.0f;
// Verified on your rig in V2: keep these signs.
constexpr float PAN_DIRECTION = -1.0f;
constexpr float TILT_DIRECTION = +1.0f;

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
constexpr uint16_t SATURATED_ADC = 4090;
constexpr float OTHER_THREE_MAX_SUM = 350.0f;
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
  float tiltRatio;  // tilt gains = pan gains * tiltRatio
  float minLight;   // average ADC (sum / 4) below which it is "night"
};

Tuning tune = {
  20.0f, 0.5f, 0.4f,
  0.06f, 0.03f,
  0.10f,
  0.20f,
  8.0f, 30.0f, 0.25f,
  0.75f,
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

Axis pan  = {PAN_PIN,  PAN_CHANNEL,  PAN_MIN,  PAN_MAX,  PAN_HOME,  PAN_DIRECTION,
             PAN_HOME,  0, 0, 0, 0, 0, 0, false, false, UINT32_MAX};
Axis tilt = {TILT_PIN, TILT_CHANNEL, TILT_MIN, TILT_MAX, TILT_HOME, TILT_DIRECTION,
             TILT_HOME, 0, 0, 0, 0, 0, 0, false, false, UINT32_MAX};

enum class Mode : uint8_t { IDLE, AUTO, MANUAL, HOMING, FAILSAFE };
Mode mode = Mode::IDLE;

float raw[4] = {0, 0, 0, 0};
float filtered[4] = {0, 0, 0, 0};
float gain[4] = {1, 1, 1, 1}; // calibrate only with controlled uniform light
uint32_t lastControl = 0, lastSerial = 0;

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

void sampleSensors(bool initialize = false) {
  for (int i = 0; i < 4; ++i) {
    raw[i] = medianRead(LDR_PINS[i]) * gain[i];
    filtered[i] = initialize ? raw[i]
                : tune.emaAlpha * raw[i] + (1.0f - tune.emaAlpha) * filtered[i];
  }
}

// =====================================================================
// Servo output
// =====================================================================
bool initPwm() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttach(PAN_PIN, PWM_FREQ, PWM_BITS) &&
         ledcAttach(TILT_PIN, PWM_FREQ, PWM_BITS);
#else
  double f1 = ledcSetup(PAN_CHANNEL, PWM_FREQ, PWM_BITS);
  double f2 = ledcSetup(TILT_CHANNEL, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PAN_PIN, PAN_CHANNEL);
  ledcAttachPin(TILT_PIN, TILT_CHANNEL);
  return f1 > 0 && f2 > 0;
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

// Duty 0 = no command pulses; not a power disconnect or guaranteed brake.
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
float pidUpdate(Axis &ax, float meas, float gainScale, float dt) {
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
  else if (ax.moving && absE < tune.dbLow) ax.moving = false;

  if (!ax.moving) {
    ax.integ = 0.0f; // bumpless re-entry
    ax.cmd = 0.0f;
    return 0.0f;
  }

  // Shift by DB_LOW so the command fades to exactly zero at the stop boundary.
  float e = copysignf(absE - tune.dbLow, meas);

  float kp = tune.kp * gainScale;
  float ki = tune.ki * gainScale;
  float kd = tune.kd * gainScale;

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
// Lab 5: FSM, button, watchdog and safety
// =====================================================================
constexpr uint8_t BUTTON_PIN = 23;
constexpr uint32_t DEBOUNCE_MS = 40, WDT_MS = 3000;
constexpr uint32_t RECOVER_MS = 2000;
constexpr float JOG_DEG = 5.0f;
struct Timer { bool active = false; uint32_t since = 0; };
Timer badTimer, goodTimer, darkTimer, brightTimer;
bool pwmReady = false, wdtReady = false, armed = false, nightIdle = false;
bool suspicious = false, healthyConfirmed = false, darkConfirmed = false, brightConfirmed = false;
bool buttonRaw = HIGH, buttonStable = HIGH;
uint32_t buttonChanged = 0;
float manualPan = PAN_HOME, manualTilt = TILT_HOME;
const char *reason = "BOOT";

bool confirmed(Timer &t, bool condition, uint32_t now, uint32_t duration);
bool confirmed(Timer &t, bool condition, uint32_t now, uint32_t duration) {
  if (!condition) { t.active = false; return false; }
  if (!t.active) { t.active = true; t.since = now; }
  return (uint32_t)(now - t.since) >= duration;
}

const char *modeName(Mode m) {
  switch (m) {
    case Mode::IDLE: return "IDLE";
    case Mode::AUTO: return "AUTO";
    case Mode::MANUAL: return "MANUAL";
    case Mode::HOMING: return "HOMING";
    case Mode::FAILSAFE: return "FAILSAFE";
  }
  return "UNKNOWN";
}

void stopMotion() {
  resetPid(pan); resetPid(tilt);
  pan.vel = tilt.vel = 0.0f;
  manualPan = pan.angle; manualTilt = tilt.angle;
}

void enterMode(Mode next, const char *why) {
  if (mode == next) return;
  stopMotion();
  Serial.printf("STATE,%lu,%s->%s,%s\n", (unsigned long)millis(),
                modeName(mode), modeName(next), why);
  mode = next; reason = why;
  nightIdle = false;
  if (next == Mode::AUTO || next == Mode::MANUAL) {
    armed = true;
    darkTimer.active = false; brightTimer.active = false;
  }
}

void trip(const char *why) {
  if (mode != Mode::FAILSAFE) enterMode(Mode::FAILSAFE, why);
}

bool initWatchdog() {
  esp_err_t err;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = WDT_MS;
  cfg.idle_core_mask = 0;  // monitor the explicitly subscribed loop task
  cfg.trigger_panic = true;
  err = esp_task_wdt_init(&cfg);
  if (err == ESP_ERR_INVALID_STATE) err = esp_task_wdt_reconfigure(&cfg);
#else
  err = esp_task_wdt_init(WDT_MS / 1000, true);
#endif
  if (err != ESP_OK) return false;
  if (esp_task_wdt_status(nullptr) != ESP_OK) {
    if (esp_task_wdt_add(nullptr) != ESP_OK) return false;
  }
  return esp_task_wdt_reset() == ESP_OK;
}

void startMode(Mode requested) {
  if (mode == Mode::FAILSAFE || !pwmReady || !wdtReady || suspicious || !healthyConfirmed) {
    Serial.println("REJECT: clear fault / wait for healthy sensors (2 s)"); return;
  }
  enterMode(requested, "OPERATOR");
}

void toggleMode() {
  if (mode == Mode::MANUAL || mode == Mode::IDLE) startMode(Mode::AUTO);
  else if (mode == Mode::AUTO || mode == Mode::HOMING) startMode(Mode::MANUAL);
  else Serial.println("REJECT: FAILSAFE latched; use CLEAR");
}

void pollButton(uint32_t now) {
  bool level = digitalRead(BUTTON_PIN);
  if (level != buttonRaw) { buttonRaw = level; buttonChanged = now; }
  if (level != buttonStable && (uint32_t)(now - buttonChanged) >= DEBOUNCE_MS) {
    buttonStable = level;
    if (level == LOW) toggleMode();
  }
}

void help() {
  Serial.println("AUTO MANUAL LEFT RIGHT UP DOWN IDLE STOP CLEAR HANG HELP");
  Serial.println("Button GPIO23: IDLE->AUTO; AUTO/HOMING<->MANUAL; FAILSAFE locked");
}

void handleCommand(const char *line) {
  if (!strcmp(line, "AUTO")) { startMode(Mode::AUTO); return; }
  if (!strcmp(line, "MANUAL")) { startMode(Mode::MANUAL); return; }
  if (!strcmp(line, "STOP")) { trip("OPERATOR_STOP"); return; }
  if (!strcmp(line, "IDLE")) {
    if (mode != Mode::FAILSAFE) { enterMode(Mode::IDLE, "OPERATOR_IDLE"); nightIdle = false; }
    return;
  }
  if (!strcmp(line, "CLEAR")) {
    if (mode == Mode::FAILSAFE && pwmReady && wdtReady && healthyConfirmed && !suspicious)
      enterMode(Mode::IDLE, "ACK_FAULT");
    else Serial.println("REJECT: fault not clear or not ready");
    return;
  }
  if (!strcmp(line, "HANG")) {
    if (mode != Mode::IDLE || !wdtReady) { Serial.println("REJECT: HANG requires IDLE"); return; }
    // Demo only, with unloaded mechanism. Do not feed TWDT during this stall.
    if (pwmReady) { releaseAxis(pan); releaseAxis(tilt); }
    armed = false;
    Serial.println("TEST: deliberate stall, waiting for TWDT reset"); Serial.flush();
    while (true) delay(100);
  }
  if (!strcmp(line, "HELP")) { help(); return; }
  if (mode != Mode::MANUAL || suspicious) { Serial.println("REJECT: manual jog unavailable"); return; }
  if (!strcmp(line, "LEFT")) manualPan += PAN_DIRECTION * JOG_DEG;
  else if (!strcmp(line, "RIGHT")) manualPan -= PAN_DIRECTION * JOG_DEG;
  else if (!strcmp(line, "UP")) manualTilt += TILT_DIRECTION * JOG_DEG;
  else if (!strcmp(line, "DOWN")) manualTilt -= TILT_DIRECTION * JOG_DEG;
  else { Serial.println("ERR: unknown command"); return; }
  manualPan = constrain(manualPan, PAN_MIN, PAN_MAX);
  manualTilt = constrain(manualTilt, TILT_MIN, TILT_MAX);
}

void pollSerial() {
  static char buf[32]; static uint8_t n = 0; static bool overflow = false;
  // Bounded parsing prevents continuous input from starving control.
  for (int i = 0; i < 64 && Serial.available(); ++i) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (n && !overflow) { buf[n] = '\0'; handleCommand(buf); }
      n = 0; overflow = false;
    } else if (!overflow && !isspace((unsigned char)c)) {
      if (n < sizeof(buf)-1) buf[n++] = (char)toupper((unsigned char)c);
      else overflow = true;
    }
  }
}

void updateSafety(uint32_t now) {
  float total = raw[0]+raw[1]+raw[2]+raw[3];
  bool allSat = true, isolatedSat = false;
  for (int i = 0; i < 4; ++i) {
    allSat &= raw[i] >= SATURATED_ADC;
    isolatedSat |= raw[i] >= SATURATED_ADC && total-raw[i] <= OTHER_THREE_MAX_SUM;
  }
  suspicious = allSat || isolatedSat;
  healthyConfirmed = confirmed(goodTimer, !suspicious, now, RECOVER_MS);
  if (confirmed(badTimer, suspicious, now, FAULT_CONFIRM_MS))
    trip(allSat ? "ALL_LDR_SATURATED" : "ISOLATED_LDR_SATURATED");
  float avg = (filtered[0]+filtered[1]+filtered[2]+filtered[3])*0.25f;
  darkConfirmed = confirmed(darkTimer, !suspicious && avg < tune.minLight, now, DARK_CONFIRM_MS);
  brightConfirmed = confirmed(brightTimer, !suspicious && avg >= tune.minLight*LIGHT_WAKE_RATIO, now, LIGHT_CONFIRM_MS);
}

void trackAuto(float dt) {
  float left=filtered[0]+filtered[2], right=filtered[1]+filtered[3];
  float top=filtered[0]+filtered[1], bottom=filtered[2]+filtered[3];
  float total=left+right;
  if (total <= 0.0f) { stopMotion(); return; }
  float vPan=pidUpdate(pan,(left-right)/total,1.0f,dt);
  float vTilt=pidUpdate(tilt,(top-bottom)/total,tune.tiltRatio,dt);
  moveAxis(pan,pan.direction*vPan,dt);
  moveAxis(tilt,tilt.direction*vTilt,dt);
}

void jogAxis(Axis &ax, float target, float dt) {
  float diff=target-ax.angle;
  moveAxis(ax,constrain(HOME_KP*diff,-HOME_SPEED,HOME_SPEED),dt);
  if (fabsf(target-ax.angle)<HOME_TOLERANCE && fabsf(ax.vel)<0.2f) {
    ax.angle=target; ax.vel=0.0f;
  }
}

void stepFSM(float dt) {
  // Immediate inhibit while suspicious; confirmed fault latches FAILSAFE.
  if (suspicious) { stopMotion(); return; }
  switch (mode) {
    case Mode::IDLE:
      if (nightIdle && brightConfirmed) enterMode(Mode::AUTO,"DAYLIGHT");
      break;
    case Mode::AUTO:
      if (darkConfirmed) enterMode(Mode::HOMING,"DARK_3S");
      else trackAuto(dt);
      break;
    case Mode::MANUAL:
      jogAxis(pan,manualPan,dt); jogAxis(tilt,manualTilt,dt);
      break;
    case Mode::HOMING: {
      if (brightConfirmed) { enterMode(Mode::AUTO,"DAYLIGHT"); break; }
      bool p=homeAxis(pan,dt), t=homeAxis(tilt,dt);
      if (p && t) { enterMode(Mode::IDLE,"HOME_REACHED"); nightIdle=true; }
      break;
    }
    case Mode::FAILSAFE:
      // No position update. Keep last command if already armed.
      break;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  buttonRaw = buttonStable = digitalRead(BUTTON_PIN);
  analogReadResolution(12); analogSetAttenuation(ADC_11db);
  for (uint8_t pin : LDR_PINS) pinMode(pin, INPUT);
  pwmReady=initPwm();
  if (pwmReady) { releaseAxis(pan); releaseAxis(tilt); }
  wdtReady=initWatchdog();
  sampleSensors(true);
  lastControl=lastSerial=millis();
  Serial.printf("BOOT,reset_reason=%d,mode=IDLE\n", (int)esp_reset_reason());
  if (!pwmReady || !wdtReady) trip("INIT_ERROR");
  help();
  Serial.println("DATA,ms,TL,TR,BL,BR,pan_cmd,tilt_cmd,mode,suspicious,reason");
}

void loop() {
  uint32_t now=millis();
  if ((uint32_t)(now-lastControl)<CONTROL_MS) { delay(1); return; }
  float dt=constrain((uint32_t)(now-lastControl)/1000.0f,0.001f,0.10f);
  lastControl=now;
  sampleSensors(); updateSafety(now);
  pollButton(now); pollSerial();
  stepFSM(dt);
  if (pwmReady) {
    if (armed) { outputAxis(pan); outputAxis(tilt); }
    else { releaseAxis(pan); releaseAxis(tilt); }
  }
  if ((uint32_t)(now-lastSerial)>=SERIAL_MS) {
    lastSerial=now;
    Serial.printf("DATA,%lu,%.0f,%.0f,%.0f,%.0f,%.2f,%.2f,%s,%d,%s\n",
      (unsigned long)now,raw[0],raw[1],raw[2],raw[3],pan.angle,tilt.angle,
      modeName(mode),(int)suspicious,reason);
  }
  // Feed only after the full control cycle has completed successfully.
  if (wdtReady && esp_task_wdt_reset()!=ESP_OK) { wdtReady=false; trip("WDT_FEED_ERROR"); }
}
