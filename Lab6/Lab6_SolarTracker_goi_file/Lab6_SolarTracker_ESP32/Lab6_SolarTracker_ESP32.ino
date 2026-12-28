/*
  LAB 6 - DATA-DRIVEN PIPELINE - SOLAR TRACKER 2 TRUC (Nhom 8 - CE212)
  Chi can 1 board ESP32 DevKit V1 + cap USB. Khong can LDR / servo.

  Bo dieu khien (median 5 mau, EMA, sai lech chuan hoa, PID van toc, deadband,
  anti-windup, ramp, gioi han goc, PWM 50 Hz/13 bit) viet lai theo tham so trong
  bao cao do an. Phan "VIRTUAL PLANT" thay cho 4 LDR + 2 servo SG90 vi hien
  khong con phan cung => MOI SO LIEU LDR/GOC O CHE DO NAY LA SO LIEU MO PHONG.

  Lenh Serial (115200, ket thuc bang newline):
    HELP | STATUS | STOP
    DAQ            chay kich ban thu thap du lieu (~12 phut), xuat CSV
    EXP,PID        thi nghiem vong kin voi PID goc (~220 s)
    EXP,ML         thi nghiem vong kin voi mo hinh hoc tu du lieu (~220 s)
    $MODEL,c1,...,c12*CS   nap 12 he so tu may tinh (CS = XOR checksum, hex)
    PRED,errPan,errTilt,s  tinh thu mo hinh, tra ve dPWM (us)
    CLEAR          xoa mo hinh trong NVS
*/
#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

#define USE_VIRTUAL_PLANT 1      // 1: cam bien + servo ao;  0: LDR that o GPIO34,35,32,33

// ---------- Kieu du lieu (dat tren cung de Arduino IDE sinh prototype dung) ----------
struct Axis {
  float cmd, vel;                // goc lenh (do), van toc lenh sau ramp (do/s)
  float integ, dFilt, prevErr;   // trang thai PID
  bool  moving;                  // Schmitt deadband
  int   lastDuty;
};
struct ServoSim { float ang; };  // goc co khi mo phong
enum RunMode { M_IDLE, RUN_DAQ, RUN_EXP };
enum Ctrl { CTRL_SWEEP, CTRL_PID, CTRL_ML };

// ---------- Chan & tham so theo bao cao ----------
const int PIN_LDR[4] = {34, 35, 32, 33};     // TL, TR, BL, BR
const int PIN_PAN = 18, PIN_TILT = 19, PIN_LED = 2;
const float KP = 20.0f, KI = 0.5f, KD = 0.4f, D_TAU = 0.10f, TILT_RATIO = 0.75f;
const float DB_HIGH = 0.06f, DB_LOW = 0.03f, EMA_A = 0.20f;
const float VMAX = 8.0f, AMAX = 30.0f, STEP_MAX = 0.25f;
const float ANG_MIN = 20.0f, ANG_MAX = 160.0f, ANG_HOME = 90.0f;
const float DIR_PAN = -1.0f;     // errPan > 0 (trai sang hon) -> giam goc Pan (theo bao cao)
const float DIR_TILT = +1.0f;    // errTilt > 0 (tren sang hon) -> tang goc Tilt (quy uoc mo phong)
const uint32_t CTRL_MS = 20, LOG_MS = 200;

// ---------- Mo hinh data-driven ----------
// dPWM_pan  = c0 + c1*eP + c2*eT + c3*eP^3 + c4*eP*s + c5*s        (us)
// dPWM_tilt = c6 + c7*eP + c8*eT + c9*eT^3 + c10*eT*s + c11*s      (us)
// eP, eT: sai lech chuan hoa;  s = trung binh ADC sau loc / 4095
const int N_COEF = 12;
float coef[N_COEF];
bool modelLoaded = false;
uint8_t modelCrc = 0;
const float US_PER_DEG = 1000.0f / 180.0f;
const float ML_K = 2.0f;                      // 1/s: van toc = ML_K * goc lech du doan
const float ML_START = 1.5f, ML_STOP = 0.6f;  // deadband theo do
Preferences prefs;

// ---------- Trang thai ----------
Axis pan, tilt;
float raw_[4], filt[4], errPan = 0, errTilt = 0, sLevel = 0;
RunMode runMode = M_IDLE;
Ctrl ctrl = CTRL_SWEEP;
const char *stateStr = "IDLE";
int scene = 0;
uint32_t tStart = 0, lastCtrl = 0, lastLog = 0, sceneT0 = 0;
char rx[320]; int rxLen = 0;

float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// ====================== VIRTUAL PLANT ======================
float srcPan = 90, srcTilt = 90, srcLux = 1.0f;     // huong & cuong do nguon sang
ServoSim simPan = {90}, simTilt = {90};
uint32_t rng = 2463534242UL;
float rnd01() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (rng >> 8) / 16777216.0f; }
float gauss() { float s = 0; for (int i = 0; i < 12; i++) s += rnd01(); return s - 6.0f; }
float sigm(float x) { return 1.0f / (1.0f + expf(-x)); }

// Do lech dac tinh 4 kenh: suy tu pha DARK, Hinh 5.2 bao cao do an.
// 50% (theo log) quy cho sai khac linh kien, 50% cho anh sang nen khong deu (gia dinh).
const float K_LDR[4] = {0.888f, 1.121f, 0.900f, 1.092f};
const float K_AMB[4] = {0.85f, 1.18f, 0.86f, 1.14f};
const float GAMMA_LDR = 0.70f;      // so mu dien hinh cua CdS
const float SIG_X[4] = {-1, +1, -1, +1};   // -1: trai, +1: phai
const float SIG_Y[4] = {+1, +1, -1, -1};   // +1: tren, -1: duoi

int virtualAdc(int i, float dPan, float dTilt, float flick) {
  // Vach ngan: LDR phia nguon sang duoc chieu, phia doi dien bi che
  float t = sigm((SIG_X[i] * dPan + 6.0f) / 8.0f) * sigm((SIG_Y[i] * dTilt + 6.0f) / 8.0f);
  float cosInc = cosf(dPan * 0.0174533f) * cosf(dTilt * 0.0174533f);
  if (cosInc < 0) cosInc = 0;
  float E = 0.30f * K_AMB[i] * (srcLux < 0.05f ? srcLux : 1.0f)
            + srcLux * 20.0f * (0.02f + 0.98f * t) * cosInc * flick;
  float g = K_LDR[i] * powf(E, GAMMA_LDR);          // = R_10k / R_LDR
  float v = 3.3f * g / (1.0f + g);                  // cau phan ap, LDR keo len 3V3
  float adc = v / 3.12f * 4095.0f + 9.0f * gauss(); // ADC 11 dB bao hoa ~3.12 V
  if (rnd01() < 0.01f) adc += (rnd01() - 0.5f) * 1500.0f;  // gai nhieu don le
  return (int)clampf(adc, 0, 4095);
}
void servoStep(ServoSim &s, int duty, float dt) {
  float target = ((float)duty / 8191.0f * 20000.0f - 1000.0f) * 0.18f; // luong tu PWM 13 bit
  float d = target - s.ang;
  if (fabsf(d) < 0.4f) return;                         // vung chet/ro co khi SG90
  float step = (d - (d > 0 ? 0.4f : -0.4f)) * dt / (0.06f + dt);
  s.ang += clampf(step, -400.0f * dt, 400.0f * dt);
}

// ====================== DOC CAM BIEN ======================
float readMedian(int i) {
  int a[5];
#if USE_VIRTUAL_PLANT
  float dP = srcPan - simPan.ang, dT = srcTilt - simTilt.ang;
  float flick = 1.0f + 0.015f * gauss();
#endif
  for (int k = 0; k < 5; k++) {
#if USE_VIRTUAL_PLANT
    int v = virtualAdc(i, dP, dT, flick);
#else
    int v = analogRead(PIN_LDR[i]); delayMicroseconds(150);
#endif
    int j = k; while (j > 0 && a[j - 1] > v) { a[j] = a[j - 1]; j--; } a[j] = v;
  }
  return (float)a[2];
}
void readSensors(bool init) {
  for (int i = 0; i < 4; i++) {
    raw_[i] = readMedian(i);
    filt[i] = init ? raw_[i] : EMA_A * raw_[i] + (1.0f - EMA_A) * filt[i];
  }
  float tot = filt[0] + filt[1] + filt[2] + filt[3];
  if (tot > 0) {
    errPan  = ((filt[0] + filt[2]) - (filt[1] + filt[3])) / tot;
    errTilt = ((filt[0] + filt[1]) - (filt[2] + filt[3])) / tot;
  }
  sLevel = tot / 4.0f / 4095.0f;
}

// ====================== CHAP HANH ======================
void pwmInit() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PAN, 50, 13); ledcAttach(PIN_TILT, 50, 13);
#else
  ledcSetup(0, 50, 13); ledcAttachPin(PIN_PAN, 0);
  ledcSetup(1, 50, 13); ledcAttachPin(PIN_TILT, 1);
#endif
}
int angleToDuty(float a) { return (int)lroundf((1000.0f + a * US_PER_DEG) / 20000.0f * 8191.0f); }
void writeAxis(Axis &ax, int pin, int ch) {
  int d = angleToDuty(ax.cmd);
  if (d == ax.lastDuty) return;
  ax.lastDuty = d;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, d); (void)ch;
#else
  ledcWrite(ch, d); (void)pin;
#endif
}
void resetAxis(Axis &a, float ang) {
  a.cmd = ang; a.vel = 0; a.integ = 0; a.dFilt = 0; a.prevErr = 0; a.moving = false; a.lastDuty = -1;
}
void moveAxis(Axis &a, float vCmd, float dt) {
  a.vel += clampf(vCmd - a.vel, -AMAX * dt, AMAX * dt);
  a.cmd += clampf(a.vel * dt, -STEP_MAX, STEP_MAX);
  if (a.cmd <= ANG_MIN) { a.cmd = ANG_MIN; a.vel = 0; }
  if (a.cmd >= ANG_MAX) { a.cmd = ANG_MAX; a.vel = 0; }
}

// ====================== DIEU KHIEN ======================
float pidVel(Axis &a, float e, float ratio, float dir, float dt) {
  float dRaw = (e - a.prevErr) / dt; a.prevErr = e;
  a.dFilt += dt / (D_TAU + dt) * (dRaw - a.dFilt);
  float ae = fabsf(e);
  if (!a.moving && ae > DB_HIGH) a.moving = true;
  if (a.moving && ae < DB_LOW) a.moving = false;
  if (!a.moving) { a.integ = 0; return 0; }
  float ep = (e > 0 ? 1.0f : -1.0f) * (ae - DB_LOW);
  float P = KP * ratio * ep, D = clampf(KD * ratio * a.dFilt, -VMAX, VMAX);
  float unsat = P + a.integ + D;
  float push = dir * e;
  bool wind = (fabsf(unsat) > VMAX && unsat * e > 0) ||
              (a.cmd <= ANG_MIN && push < 0) || (a.cmd >= ANG_MAX && push > 0);
  if (!wind) a.integ = clampf(a.integ + KI * ratio * ep * dt, -0.5f * VMAX, 0.5f * VMAX);
  return dir * clampf(P + a.integ + D, -VMAX, VMAX);
}
void predict(float eP, float eT, float s, float &dPanUs, float &dTiltUs) {
  dPanUs  = coef[0] + coef[1] * eP + coef[2] * eT + coef[3] * eP * eP * eP + coef[4] * eP * s + coef[5] * s;
  dTiltUs = coef[6] + coef[7] * eP + coef[8] * eT + coef[9] * eT * eT * eT + coef[10] * eT * s + coef[11] * s;
}
float mlVel(Axis &a, float dUs) {
  float deg = dUs / US_PER_DEG, ad = fabsf(deg);
  if (!a.moving && ad > ML_START) a.moving = true;
  if (a.moving && ad < ML_STOP) a.moving = false;
  return a.moving ? clampf(ML_K * deg, -VMAX, VMAX) : 0;
}

// ====================== KICH BAN ======================
float hash01(uint32_t n) { n = (n ^ 61) ^ (n >> 16); n *= 9; n ^= n >> 4; n *= 0x27d4eb2dUL; n ^= n >> 15; return (n & 0xFFFF) / 65535.0f; }
float tri(float x) { x -= floorf(x); return x < 0.25f ? 4 * x : (x < 0.75f ? 2 - 4 * x : 4 * x - 4); } // -1..1, tri(0)=0

const int DAQ_SCENES = 16; const uint32_t DAQ_SCENE_MS = 45000;
// 14 muc sang den + 1 canh nang gat (bao hoa) + 1 canh toi
const float DAQ_LUX[DAQ_SCENES] = {0.25f,0.40f,0.60f,0.90f,1.30f,1.80f,0.30f,0.50f,0.75f,1.10f,1.50f,0.35f,0.70f,1.00f, 40.0f, 0.0008f};

void startScene(int k) {
  scene = k; sceneT0 = millis();
  if (runMode == RUN_DAQ) {
    srcPan  = 60.0f + 5.0f * floorf(13.0f * hash01(k * 7 + 3));   // vi tri den da biet: 60..120
    srcTilt = 60.0f + 5.0f * floorf(13.0f * hash01(k * 13 + 5));
    srcLux = DAQ_LUX[k];
    resetAxis(pan, srcPan); resetAxis(tilt, srcTilt);
    simPan.ang = srcPan; simTilt.ang = srcTilt;
    readSensors(true);
  }
}
const int EXP_SEG = 8;
const uint32_t EXP_MS[EXP_SEG] = {25000,25000,25000,25000,25000,25000,60000,10000};
const float EXP_PAN[EXP_SEG]  = {110, 75, 100, 60, 125, 90,  60, 80};
const float EXP_TILT[EXP_SEG] = {100, 80, 115, 95, 70, 90,  80, 60};
const float EXP_LUX[EXP_SEG]  = {0.8f,0.8f,0.35f,1.4f,0.5f,1.0f,1.0f,40.0f};

void finishRun() {
  Serial.printf("END,%s,%lu\n", runMode == RUN_DAQ ? "DAQ" : (ctrl == CTRL_ML ? "EXP_ML" : "EXP_PID"), (unsigned long)(millis() - tStart));
  runMode = M_IDLE; stateStr = "IDLE"; digitalWrite(PIN_LED, LOW);
}
void printHeader() {
  Serial.printf("INFO,source=%s\n", USE_VIRTUAL_PLANT ? "SIMULATED_LDR_ON_ESP32" : "REAL_LDR");
  Serial.println("HEADER,ms,TL,TR,BL,BR,errPan,errTilt,panDeg,tiltDeg,panDegPerS,tiltDegPerS,state,scene,ctrl,s,refPan,refTilt,simPanTrue,simTiltTrue");
}
void startRun(RunMode m, Ctrl c) {
  runMode = m; ctrl = c; tStart = millis(); lastCtrl = tStart; lastLog = tStart - LOG_MS;
#if USE_VIRTUAL_PLANT
  rng = (m == RUN_DAQ) ? (esp_random() | 1) : 2463534242UL;   // EXP dung chung seed de so sanh cong bang
#endif
  printHeader();
  resetAxis(pan, ANG_HOME); resetAxis(tilt, ANG_HOME); simPan.ang = ANG_HOME; simTilt.ang = ANG_HOME;
  srcPan = srcTilt = ANG_HOME;
  if (m == RUN_EXP) { srcPan = EXP_PAN[0]; srcTilt = EXP_TILT[0]; srcLux = EXP_LUX[0]; }
  startScene(0); readSensors(true);
  digitalWrite(PIN_LED, HIGH);
}

void controlStep(float dt) {
  uint32_t now = millis();
  float t = (now - sceneT0) / 1000.0f;
  if (runMode == RUN_DAQ) {
    if (now - sceneT0 >= DAQ_SCENE_MS) { if (scene + 1 >= DAQ_SCENES) { finishRun(); return; } startScene(scene + 1); t = 0; }
    // quet tam giac quanh vi tri den: Pan +-35 do (7,8 do/s), Tilt +-25 do (5 do/s)
    float p0 = pan.cmd, t0 = tilt.cmd;
    pan.cmd  = clampf(srcPan  + 35.0f * tri(t / 17.9f), ANG_MIN, ANG_MAX);
    tilt.cmd = clampf(srcTilt + 25.0f * tri(t / 20.0f), ANG_MIN, ANG_MAX);
    pan.vel = (pan.cmd - p0) / dt; tilt.vel = (tilt.cmd - t0) / dt;
    stateStr = "SWEEP";
  } else {
    if (now - sceneT0 >= EXP_MS[scene]) { if (scene + 1 >= EXP_SEG) { finishRun(); return; } startScene(scene + 1); t = 0; }
    srcPan = EXP_PAN[scene]; srcTilt = EXP_TILT[scene]; srcLux = EXP_LUX[scene];
    if (scene == 6) { srcPan += 1.0f * t; srcTilt += 0.4f * t; }  // nguon sang di chuyen deu
  }
#if USE_VIRTUAL_PLANT
  servoStep(simPan, angleToDuty(pan.cmd), dt); servoStep(simTilt, angleToDuty(tilt.cmd), dt);
#endif
  readSensors(false);

  if (runMode == RUN_EXP) {
    bool sat = filt[0] > 4060 && filt[1] > 4060 && filt[2] > 4060 && filt[3] > 4060;
    float vp = 0, vt = 0;
    if (ctrl == CTRL_PID) {
      vp = pidVel(pan, errPan, 1.0f, DIR_PAN, dt);
      vt = pidVel(tilt, errTilt, TILT_RATIO, DIR_TILT, dt);
    } else if (sat || sLevel * 4095.0f < 125.0f) {
      pan.moving = tilt.moving = false;              // ngoai mien hop le cua mo hinh -> giu
    } else {
      float up, ut; predict(errPan, errTilt, sLevel, up, ut);
      vp = mlVel(pan, up); vt = mlVel(tilt, ut);
    }
    stateStr = sat ? "SATURATED" : ((pan.moving || tilt.moving) ? "TRACK" : "HOLD");
    moveAxis(pan, vp, dt); moveAxis(tilt, vt, dt);
  }
  writeAxis(pan, PIN_PAN, 0); writeAxis(tilt, PIN_TILT, 1);
}

void logRow() {
  Serial.printf("DATA,%lu,%d,%d,%d,%d,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%s,%d,%s,%.4f,%.2f,%.2f,%.2f,%.2f\n",
    (unsigned long)(millis() - tStart), (int)raw_[0], (int)raw_[1], (int)raw_[2], (int)raw_[3],
    errPan, errTilt, pan.cmd, tilt.cmd, pan.vel, tilt.vel, stateStr, scene,
    ctrl == CTRL_ML ? "ML" : (ctrl == CTRL_PID ? "PID" : "SWEEP"), sLevel,
    srcPan, srcTilt, simPan.ang, simTilt.ang);
}

// ====================== GIAO TIEP VOI MAY TINH ======================
void printStatus() {
  Serial.printf("STATUS,model=%s,crc=%02X,uptime_ms=%lu\n", modelLoaded ? "LOADED" : "NONE", modelCrc, (unsigned long)millis());
  if (modelLoaded) {
    Serial.print("COEF");
    for (int i = 0; i < N_COEF; i++) Serial.printf(",%.6g", coef[i]);
    Serial.println();
  }
}
void handleModel(char *line) {            // $MODEL,c1,..,c12*CS
  char *star = strchr(line, '*');
  if (!star) { Serial.println("NACK,NO_CHECKSUM"); return; }
  uint8_t cs = 0; for (char *p = line + 1; p < star; p++) cs ^= (uint8_t)*p;
  char *endp; long got = strtol(star + 1, &endp, 16);
  if (endp == star + 1 || got != cs) { Serial.printf("NACK,CHECKSUM,expected=%02X\n", cs); return; }
  *star = 0;
  float tmp[N_COEF]; int n = 0; char *p = strchr(line, ',');
  while (p) {
    char *q; float v = strtof(p + 1, &q);
    if (q == p + 1 || (*q != ',' && *q != 0)) { Serial.println("NACK,FORMAT"); return; }
    if (n >= N_COEF) { Serial.println("NACK,COUNT"); return; }
    if (!isfinite(v) || fabsf(v) > 1e5f) { Serial.println("NACK,RANGE"); return; }
    tmp[n++] = v; p = (*q == ',') ? q : NULL;
  }
  if (n != N_COEF) { Serial.println("NACK,COUNT"); return; }
  memcpy(coef, tmp, sizeof(coef)); modelLoaded = true; modelCrc = cs;
  prefs.begin("lab6", false); prefs.putBytes("coef", coef, sizeof(coef)); prefs.putUChar("crc", cs); prefs.end();
  Serial.printf("ACK,MODEL,n=%d,crc=%02X,saved=NVS\n", n, cs);
  printStatus();
}
void handleLine(char *s) {
  if (!strncmp(s, "$MODEL,", 7)) {
    if (runMode != M_IDLE) Serial.println("NACK,BUSY"); else handleModel(s);
  } else if (!strcmp(s, "STOP")) { if (runMode != M_IDLE) finishRun(); Serial.println("ACK,STOP"); }
  else if (!strcmp(s, "STATUS")) printStatus();
  else if (runMode != M_IDLE) Serial.println("NACK,BUSY");
  else if (!strcmp(s, "DAQ")) { Serial.println("ACK,DAQ"); startRun(RUN_DAQ, CTRL_SWEEP); }
  else if (!strcmp(s, "EXP,PID")) { Serial.println("ACK,EXP,PID"); startRun(RUN_EXP, CTRL_PID); }
  else if (!strcmp(s, "EXP,ML")) {
    if (!modelLoaded) { Serial.println("NACK,NO_MODEL"); return; }
    Serial.println("ACK,EXP,ML"); startRun(RUN_EXP, CTRL_ML);
  } else if (!strncmp(s, "PRED,", 5)) {
    float a, b, c, up, ut;
    if (!modelLoaded) Serial.println("NACK,NO_MODEL");
    else if (sscanf(s + 5, "%f,%f,%f", &a, &b, &c) != 3) Serial.println("NACK,FORMAT");
    else { predict(a, b, c, up, ut); Serial.printf("PRED,%.4f,%.4f\n", up, ut); }
  } else if (!strcmp(s, "CLEAR")) {
    prefs.begin("lab6", false); prefs.clear(); prefs.end(); modelLoaded = false; modelCrc = 0;
    Serial.println("ACK,CLEAR");
  } else if (!strcmp(s, "HELP")) Serial.println("INFO,commands: STATUS DAQ EXP,PID EXP,ML $MODEL,..*CS PRED,eP,eT,s STOP CLEAR");
  else Serial.println("NACK,UNKNOWN");
}
void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (rxLen < 0) { Serial.println("NACK,TOO_LONG"); rxLen = 0; continue; }
      rx[rxLen] = 0; if (rxLen > 0) handleLine(rx); rxLen = 0;
    } else if (rxLen >= 0) { if (rxLen < (int)sizeof(rx) - 1) rx[rxLen++] = c; else rxLen = -1; }
  }
}

void setup() {
  Serial.setRxBufferSize(1024);
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT); digitalWrite(PIN_LED, LOW);
#if !USE_VIRTUAL_PLANT
  analogReadResolution(12); analogSetAttenuation(ADC_11db);
#endif
  pwmInit(); resetAxis(pan, ANG_HOME); resetAxis(tilt, ANG_HOME);
  writeAxis(pan, PIN_PAN, 0); writeAxis(tilt, PIN_TILT, 1);
  prefs.begin("lab6", false);
  if (prefs.getBytesLength("coef") == sizeof(coef)) {
    prefs.getBytes("coef", coef, sizeof(coef)); modelCrc = prefs.getUChar("crc", 0); modelLoaded = true;
  }
  prefs.end();
  delay(200);
  Serial.println(); Serial.println("READY,LAB6_SOLAR_TRACKER,v1");
  printStatus();
}
void loop() {
  pollSerial();
  if (runMode == M_IDLE) return;
  uint32_t now = millis();
  if (now - lastCtrl >= CTRL_MS) {
    float dt = clampf((now - lastCtrl) / 1000.0f, 0.001f, 0.10f);
    lastCtrl = now;
    controlStep(dt);
    if (runMode != M_IDLE && now - lastLog >= LOG_MS) { lastLog += LOG_MS; logRow(); }
  }
}
