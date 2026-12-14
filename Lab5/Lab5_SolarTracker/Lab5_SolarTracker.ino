/* Lab 5 CE212 — reconstructed from v4.ino and the previous Lab 5 report.
   Host-stub tests are not physical ESP32 measurements. Arduino Core 3.x recommended.
   4 LDR: GPIO34/35/32/33; PWM: GPIO18/19; button GPIO23 to GND.
   Servo external regulated 5V; common ground. No automatic movement after boot.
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
constexpr bool ENABLE_SATURATION_GUARD = true;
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
uint32_t darkSince = 0, brightSince = 0;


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

// Duty 0 = no pulses: SG90 stops holding torque and draws only idle current.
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


// ---------------- FSM and safety ----------------
constexpr uint8_t BUTTON_PIN = 23;
constexpr uint32_t DEBOUNCE_MS = 40, WDT_MS = 3000;
bool pwmReady = false, wdtReady = false, armed = false, suspicious = false;
bool nightIdle = false, rawButton = HIGH, stableButton = HIGH;
uint32_t buttonSince = 0, badSince = 0, goodSince = 0;
bool badTimer = false, goodTimer = false, darkTimer = false, brightTimer = false;
float manualPan = 90, manualTilt = 90;
const char* faultReason = "NONE";
const char* modeName() {
  switch(mode) {
    case Mode::IDLE: return "IDLE"; case Mode::AUTO: return "AUTO";
    case Mode::MANUAL: return "MANUAL"; case Mode::HOMING: return "HOMING";
    case Mode::FAILSAFE: return "FAILSAFE";
  } return "UNKNOWN";
}
void stopMotion() { resetPid(pan); resetPid(tilt); pan.vel = tilt.vel = 0; }
void setMode(Mode next, const char* reason) {
  if (next == mode) return;
  const char* old = modeName();
  stopMotion(); mode = next; darkTimer = brightTimer = false;
  if(next != Mode::IDLE) nightIdle = false;
  if(next == Mode::MANUAL) { manualPan = pan.angle; manualTilt = tilt.angle; }
  if(next == Mode::AUTO || next == Mode::MANUAL || next == Mode::HOMING) armed = pwmReady;
  if(next == Mode::FAILSAFE) faultReason = reason;
  Serial.printf("STATE,%lu,%s,%s,%s\n", (unsigned long)millis(),old,modeName(),reason);
}
bool readyToRun(uint32_t now) {
  return pwmReady && wdtReady && !suspicious && goodTimer && now-goodSince >= LIGHT_CONFIRM_MS;
}
void updateSafety(uint32_t now) {
  float total=raw[0]+raw[1]+raw[2]+raw[3];
  bool allSat = true, oneSat = false;
  for(int i=0;i<4;i++) { allSat &= raw[i]>=SATURATED_ADC;
    oneSat |= raw[i]>=SATURATED_ADC && total-raw[i]<=OTHER_THREE_MAX_SUM; }
  suspicious=allSat||oneSat;
  if(suspicious) {
    goodTimer=false; stopMotion(); darkTimer=brightTimer=false;
    if(!badTimer) { badSince=now; badTimer=true; Serial.printf("WARN,%lu,%s\n",(unsigned long)now,allSat?"ALL_SAT":"SINGLE_SAT"); }
    if(now-badSince>=FAULT_CONFIRM_MS && mode!=Mode::FAILSAFE) setMode(Mode::FAILSAFE,allSat?"ALL_SAT":"SINGLE_SAT");
  } else {
    badTimer=false; if(!goodTimer) { goodSince=now; goodTimer=true; }
  }
}
void requestMode(Mode next,const char* reason) {
  if(mode==Mode::FAILSAFE || !readyToRun(millis())) { Serial.println("REJECT,MODE_LOCKED_OR_NOT_READY"); return; }
  setMode(next,reason);
}
void pollButton(uint32_t now) {
  bool b=digitalRead(BUTTON_PIN);
  if(b!=rawButton) { rawButton=b; buttonSince=now; }
  if(b!=stableButton && now-buttonSince>=DEBOUNCE_MS) {
    stableButton=b;
    if(b==LOW) requestMode((mode==Mode::AUTO||mode==Mode::HOMING)?Mode::MANUAL:Mode::AUTO,"BUTTON");
  }
}
void printHelp() { Serial.println("HELP,AUTO MANUAL LEFT RIGHT UP DOWN IDLE STOP CLEAR HANG HELP"); }
void handleCommand(char* cmd) {
  for(char* c=cmd;*c;c++) *c=toupper((unsigned char)*c);
  Serial.printf("CMD,%s\n",cmd);
  if(!strcmp(cmd,"HELP")) {printHelp();return;}
  if(!strcmp(cmd,"STOP")) {setMode(Mode::FAILSAFE,"STOP");return;}
  if(!strcmp(cmd,"CLEAR")) {
    if(mode==Mode::FAILSAFE && readyToRun(millis())) { faultReason="NONE"; setMode(Mode::IDLE,"CLEAR"); }
    else Serial.println("REJECT,CLEAR_NOT_READY"); return;
  }
  if(mode==Mode::FAILSAFE) {Serial.println("REJECT,FAILSAFE_LOCKED");return;}
  if(!strcmp(cmd,"AUTO")) {requestMode(Mode::AUTO,"SERIAL");return;}
  if(!strcmp(cmd,"MANUAL")) {requestMode(Mode::MANUAL,"SERIAL");return;}
  if(!strcmp(cmd,"IDLE")) {nightIdle=false;setMode(Mode::IDLE,"SERIAL");return;}
  if(!strcmp(cmd,"HANG")) {
    if(mode!=Mode::IDLE || !wdtReady) {Serial.println("REJECT,HANG_REQUIRES_IDLE_WDT");return;}
    if(pwmReady) {releaseAxis(pan);releaseAxis(tilt);} armed=false;
    Serial.println("HANG,NO_FEED,EXPECTED_TIMEOUT_MS=3000");
    while(true) delay(100);
  }
  if(mode!=Mode::MANUAL || suspicious) {Serial.println("REJECT,MANUAL_REQUIRED");return;}
  if(!strcmp(cmd,"LEFT")) manualPan-=5;
  else if(!strcmp(cmd,"RIGHT")) manualPan+=5;
  else if(!strcmp(cmd,"UP")) manualTilt+=5;
  else if(!strcmp(cmd,"DOWN")) manualTilt-=5;
  else {Serial.println("REJECT,UNKNOWN_COMMAND");return;}
  manualPan=constrain(manualPan,pan.minDeg,pan.maxDeg);
  manualTilt=constrain(manualTilt,tilt.minDeg,tilt.maxDeg);
  Serial.printf("TARGET,%.2f,%.2f\n",manualPan,manualTilt);
}
void pollSerial() {
  static char buf[32];static uint8_t n=0;static bool overflow=false;
  for(int i=0;i<64 && Serial.available();i++) {
    char c=Serial.read();
    if(c=='\n'||c=='\r') {if(n&&!overflow){buf[n]=0;handleCommand(buf);}n=0;overflow=false;}
    else if(!overflow) {if(n<sizeof(buf)-1)buf[n++]=c;else overflow=true;}
  }
}
bool initWatchdog() {
  esp_err_t e;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg={};cfg.timeout_ms=WDT_MS;cfg.idle_core_mask=0;cfg.trigger_panic=true;
  e=esp_task_wdt_init(&cfg);
  if(e==ESP_ERR_INVALID_STATE)e=esp_task_wdt_reconfigure(&cfg);
#else
  e=esp_task_wdt_init(WDT_MS/1000,true);
#endif
  if(e!=ESP_OK) return false;
  if(esp_task_wdt_status(nullptr)==ESP_OK)return true;
  return esp_task_wdt_add(nullptr)==ESP_OK;
}
void printCsv(uint32_t now) {
  Serial.printf("DATA,%lu,%.0f,%.0f,%.0f,%.0f,%.2f,%.2f,%s,%d,%s\n",(unsigned long)now,
    raw[0],raw[1],raw[2],raw[3],pan.angle,tilt.angle,modeName(),suspicious?1:0,faultReason);
}
void setup() {
  Serial.begin(115200);Serial.printf("BOOT,reset_reason=%d\n",(int)esp_reset_reason());
  analogReadResolution(12);analogSetAttenuation(ADC_11db);
  for(uint8_t pin:LDR_PINS)pinMode(pin,INPUT);
  pinMode(BUTTON_PIN,INPUT_PULLUP); rawButton=stableButton=digitalRead(BUTTON_PIN);
  pwmReady=initPwm();if(pwmReady){releaseAxis(pan);releaseAxis(tilt);}
  sampleSensors(true);wdtReady=initWatchdog();
  Serial.printf("INIT,PWM=%d,WDT=%d,MODE=IDLE\n",pwmReady,wdtReady);
  Serial.println("DATA,ms,TL,TR,BL,BR,pan_deg,tilt_deg,mode,suspicious,reason");
  if(!pwmReady||!wdtReady)setMode(Mode::FAILSAFE,"INIT_ERROR");
  lastControl=lastSerial=millis();
}
void loop() {
  uint32_t now=millis();
  if(now-lastControl<CONTROL_MS)return;
  float dt=constrain((now-lastControl)*0.001f,0.001f,0.1f);lastControl=now;
  sampleSensors();updateSafety(now);pollButton(now);pollSerial();
  float left=filtered[0]+filtered[2],right=filtered[1]+filtered[3];
  float top=filtered[0]+filtered[1],bottom=filtered[2]+filtered[3],total=left+right;
  float avg=total/4;
  if(!suspicious) {
    if(avg>=tune.minLight*LIGHT_WAKE_RATIO) {if(!brightTimer){brightTimer=true;brightSince=now;}}
    else brightTimer=false;
    bool awake=brightTimer&&now-brightSince>=LIGHT_CONFIRM_MS;
    switch(mode) {
      case Mode::IDLE: if(nightIdle&&awake&&readyToRun(now))setMode(Mode::AUTO,"LIGHT");break;
      case Mode::AUTO:
        if(avg<tune.minLight) {if(!darkTimer){darkTimer=true;darkSince=now;} stopMotion();
          if(now-darkSince>=DARK_CONFIRM_MS)setMode(Mode::HOMING,"DARK");}
        else {darkTimer=false; if(total>0){float vp=pidUpdate(pan,(left-right)/total,1,dt);
          float vt=pidUpdate(tilt,(top-bottom)/total,tune.tiltRatio,dt);
          moveAxis(pan,pan.direction*vp,dt);moveAxis(tilt,tilt.direction*vt,dt);}}break;
      case Mode::MANUAL: moveAxis(pan,constrain(HOME_KP*(manualPan-pan.angle),-HOME_SPEED,HOME_SPEED),dt);
        moveAxis(tilt,constrain(HOME_KP*(manualTilt-tilt.angle),-HOME_SPEED,HOME_SPEED),dt);break;
      case Mode::HOMING:
        if(awake&&readyToRun(now))setMode(Mode::AUTO,"LIGHT");
        else {bool p=homeAxis(pan,dt),t=homeAxis(tilt,dt);if(p&&t){setMode(Mode::IDLE,"HOME");nightIdle=true;}}break;
      case Mode::FAILSAFE: break;
    }
  }
  if(pwmReady&&armed){outputAxis(pan);outputAxis(tilt);}
  if(now-lastSerial>=SERIAL_MS){lastSerial=now;printCsv(now);}
  if(wdtReady&&esp_task_wdt_reset()!=ESP_OK){wdtReady=false;setMode(Mode::FAILSAFE,"WDT_FEED_ERROR");}
}
