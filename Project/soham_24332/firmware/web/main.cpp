// Same controller as ctrl/main.cpp (NN feed-forward + bounded secant trim, all on the ESP32),
// plus a small web page. Adds a WiFi access point "FingerCtrl" (password finger123)
// with a web page at http://192.168.4.1 to enter the target angle.
// Serial commands still work. Data stream is off by default here: "S1" on, "S0" off.
// MPU6050-angle controller: "T<deg>" -> servo moves so the MPU sits at <deg>.
// Feed-forward: inverse NN (target, current MPU angle, last servo cmd) -> servo cmd.
// Then closed-loop trim on the measured MPU angle (disable with "C0", enable "C1").
// Other commands: "A<deg>" raw servo (open loop), "Z" print status.
// Stream (100 Hz): t_ms,servo_deg,target,ang_fast,ang_avg,state,ax,ay,az  (ax.. raw counts)
//   state: 0 idle, 1 settling after move, 2 trimming
// Event lines: "# DONE target,meas,err,servo,iters,mode,t_ms"
#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <math.h>
#include <WiFi.h>
#include <WebServer.h>
#include "../ctrl/nn_model.h"
#include "../ctrl/lut.h"

const int SDA_PIN = 6, SCL_PIN = 7, SERVO_PIN = 10;
const uint8_t MPU = 0x69;
const int US_MIN = 500, US_MAX = 2400;
const unsigned long PERIOD_MS = 10;
const float TOL = 0.06f;               // deg, accepted error (single settled measurement)
const int MAX_TRIM = 12;               // max correction moves per target
const float TOL_GROW = 0.012f;         // tolerance grows each move, stops hunting on stick-slip plateaus
const float TRIM_GAIN = 0.9f;          // fraction of the estimated correction applied per iteration
const float GAIN_EST = 0.28f;          // first-iteration plant gain guess [mpu-deg / servo-deg]
const float GAIN_MIN = 0.10f, GAIN_MAX = 0.45f, MAX_STEP = 8.0f;   // secant gain clamp, max servo step per trim
const float DEAD_SERVO = 20.0f;        // servo angle used for targets below NN_Y_MIN (dead zone)

Servo myservo;
WebServer server(80);
const char *AP_SSID = "FingerCtrl", *AP_PASS = "finger123";
bool streamOn = false;
unsigned long moveStart = 0;
float dTarget = 0, dMeas = 0, dErr = 0, dServo = 0; int dIters = 0, dMode = -1, nDone = 0; unsigned long dMs = 0;
#include "page.h"
float servoDeg = 0, target = 0, gbias[3];
bool mpuOk = false, trimOn = true;
int ffMode = 0;   // 0 NN, 1 linear inverse, 2 lookup-table inverse, 3 none (feedback only)
int state = 0, iters = 0, okCount = 0;
unsigned long cmdTime = 0, quietSince = 0;
float dBase = 0, dAmp = 0; int dK = 0, dN = 50; unsigned long dLast = 0; const unsigned long DITHER_MS = 20;   // optional decaying dither (D cmd, state 3)
const int NAVG = 25;                  // 0.25 s average -> noise ~0.04 deg
float ring[NAVG]; int rpos = 0, rcount = 0;
float angFast = 0, angAvg = 0;
float lastCmd = 0, lastMeas = 0, lastErr = 0, gFilt = 0.28f, scale = 0.9f; bool haveLast = false;   // trim state

void writeServo(float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  servoDeg = deg;
  myservo.writeMicroseconds((int)lroundf(US_MIN + (US_MAX - US_MIN) * deg / 180.0f));
}

bool wr(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuInit() {
  bool ok = wr(0x6B, 0x80); delay(100);
  ok &= wr(0x6B, 0x01); ok &= wr(0x1A, 0x03); ok &= wr(0x19, 0x09);
  ok &= wr(0x1B, 0x00); ok &= wr(0x1C, 0x00);
  return ok;
}

bool readMpu(int16_t *v) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, 14) != 14) return false;
  for (int i = 0; i < 7; i++) { int16_t hi = Wire.read(); v[i] = (hi << 8) | Wire.read(); }
  return true;
}

float accAngle(const float *a) {
  float d = a[0] * CAL_N[0] + a[1] * CAL_N[1] + a[2] * CAL_N[2];
  float p[3] = {a[0] - d * CAL_N[0], a[1] - d * CAL_N[1], a[2] - d * CAL_N[2]};
  float pu = p[0] * CAL_U[0] + p[1] * CAL_U[1] + p[2] * CAL_U[2];
  float pv = p[0] * CAL_V[0] + p[1] * CAL_V[1] + p[2] * CAL_V[2];
  return CAL_SIGN * (atan2f(pv, pu) * 57.29578f - CAL_PHI0);
}

float nnServo(float yt, float yc, float xl) {
  float in[3] = {yt / 35.0f, yc / 35.0f, xl / 180.0f};
  float h1[NN_H], h2[NN_H];
  for (int i = 0; i < NN_H; i++) {
    float s = NN_B1[i];
    for (int j = 0; j < 3; j++) s += NN_W1[i * 3 + j] * in[j];
    h1[i] = tanhf(s);
  }
  for (int i = 0; i < NN_H; i++) {
    float s = NN_B2[i];
    for (int j = 0; j < NN_H; j++) s += NN_W2[i * NN_H + j] * h1[j];
    h2[i] = tanhf(s);
  }
  float o = NN_B3[0];
  for (int j = 0; j < NN_H; j++) o += NN_W3[j] * h2[j];
  return o * 180.0f;
}

float ringMean() {
  int n = rcount < NAVG ? rcount : NAVG; float s = 0;
  for (int i = 0; i < n; i++) s += ring[i];
  return n ? s / n : 0;
}

void startMove(float y) {
  target = y;
  if (y < NN_Y_MIN) writeServo(DEAD_SERVO);
  else if (ffMode == 0) writeServo(nnServo(constrain(y, NN_Y_MIN, NN_Y_MAX), angAvg, servoDeg));
  else if (ffMode == 1) writeServo((y - LIN_B) / LIN_A);
  else if (ffMode == 2) {
    float u = constrain((y - LUT_Y0) / LUT_DY, 0.0f, (float)(LUT_N - 1));
    int i = (int)u; if (i > LUT_N - 2) i = LUT_N - 2;
    writeServo(LUT_X[i] + (u - i) * (LUT_X[i + 1] - LUT_X[i]));
  }
  moveStart = millis();
  cmdTime = millis(); quietSince = 0; iters = 0; okCount = 0; state = 1; haveLast = false; gFilt = GAIN_EST; scale = TRIM_GAIN;
}

void reportDone(float err, int mode, unsigned long now) {
  Serial.printf("# DONE %.3f,%.3f,%.3f,%.2f,%d,%d,%lu\n", target, angAvg, err, servoDeg, iters, mode, now);
  dTarget = target; dMeas = angAvg; dErr = err; dServo = servoDeg; dIters = iters; dMode = mode;
  dMs = now - moveStart; nDone++;
  state = 0;
}

void handleCmd(const String &l) {
  if (l.length() < 1) return;
  if (l[0] == 'T') startMove(l.substring(1).toFloat());
  else if (l[0] == 'A') { writeServo(l.substring(1).toFloat()); state = 0; target = 0; }
  else if (l[0] == 'D') {                        // D<deg>,<amp>[,<frames>]
    float b = 0, a = 3; int n = 50;
    sscanf(l.c_str() + 1, "%f,%f,%d", &b, &a, &n);
    dBase = b; dAmp = a; dN = n; dK = 0; dLast = 0; state = 3; target = 0;
  }
  else if (l[0] == 'F') ffMode = l.substring(1).toInt();
  else if (l[0] == 'C') trimOn = l.substring(1).toInt() != 0;
  else if (l[0] == 'S') streamOn = l.substring(1).toInt() != 0;
  else if (l[0] == 'Z') Serial.printf("# STATUS servo=%.2f ang=%.3f trim=%d state=%d\n", servoDeg, angAvg, trimOn, state);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(SDA_PIN, SCL_PIN); Wire.setClock(400000);
  myservo.attach(SERVO_PIN, US_MIN, US_MAX);
  writeServo(0);
  mpuOk = mpuInit();
  // gyro bias at rest: wait for the servo, then average 2 s
  delay(2500);
  double sg[3] = {0, 0, 0}; int n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 2000) {
    int16_t v[7];
    if (readMpu(v)) { sg[0] += v[4]; sg[1] += v[5]; sg[2] += v[6]; n++; }
    delay(10);
  }
  for (int i = 0; i < 3; i++) gbias[i] = n ? sg[i] / n / 131.0f : 0;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/set", []() {
    if (!server.hasArg("deg")) { server.send(400, "text/plain", "need deg"); return; }
    float y = server.arg("deg").toFloat();
    if (y < 0 || y > NN_Y_MAX) { server.send(400, "text/plain", "out of range"); return; }
    startMove(y); server.send(200, "text/plain", "ok");
  });
  server.on("/servo", []() {
    float u = server.arg("deg").toFloat();
    writeServo(u); state = 0; target = 0; server.send(200, "text/plain", "ok");
  });
  server.on("/status", []() {
    char b[320];
    snprintf(b, sizeof b, "{\"target\":%.3f,\"ang\":%.3f,\"fast\":%.3f,\"servo\":%.2f,\"state\":%d,\"iters\":%d,\"mpu\":%d,"
             "\"n\":%d,\"d\":{\"target\":%.3f,\"meas\":%.3f,\"err\":%.3f,\"servo\":%.2f,\"iters\":%d,\"mode\":%d,\"ms\":%lu}}",
             target, angAvg, angFast, servoDeg, state, iters, mpuOk, nDone, dTarget, dMeas, dErr, dServo, dIters, dMode, dMs);
    server.send(200, "application/json", b);
  });
  server.begin();
  Serial.printf("# WIFI AP %s pass %s ip %s\n", AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
  Serial.println(mpuOk ? "# READY ctrl: T<deg> target, A<deg> raw servo, C0/C1 trim, Z status" : "# ERR mpu");
}

void loop() {
  static unsigned long next = 0;
  static String line;
  server.handleClient();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { handleCmd(line); line = ""; }
    else if (c != '\r') line += c;
  }
  unsigned long now = millis();
  if (now < next) return;
  next = now + PERIOD_MS;
  int16_t v[7];
  if (!readMpu(v)) { Serial.println("# ERR read"); return; }
  float a[3] = {v[0] / 16384.0f, v[1] / 16384.0f, v[2] / 16384.0f};
  float g[3] = {v[4] / 131.0f - gbias[0], v[5] / 131.0f - gbias[1], v[6] / 131.0f - gbias[2]};
  angFast = accAngle(a);
  ring[rpos] = angFast; rpos = (rpos + 1) % NAVG; if (rcount < NAVG) rcount++;
  angAvg = ringMean();
  bool quiet = fabsf(g[0]) < 1.5f && fabsf(g[1]) < 1.5f && fabsf(g[2]) < 1.5f;
  if (!quiet) quietSince = 0; else if (quietSince == 0) quietSince = now;

  if (state == 3 && now - dLast >= DITHER_MS) {
    dLast = now; dK++;
    if (dK >= dN) { writeServo(dBase); state = 0; }
    else writeServo(dBase + ((dK & 1) ? 1.0f : -1.0f) * dAmp * (1.0f - (float)dK / dN));
  }
  unsigned long minWait = (state == 2) ? 200 : 400;          // trim moves are small -> shorter gate
  unsigned long needQuiet = (state == 2) ? 300 : 400;        // ms of quiet gyro before measuring (ring = 0.25 s)
  if ((state == 1 || state == 2) && now - cmdTime > minWait) {
    bool settled = quietSince && (now - quietSince > needQuiet);
    bool timeout = now - cmdTime > 6000;
    if (settled || timeout) {
      float err = target - angAvg;
      if (!trimOn || target < NN_Y_MIN) {
        reportDone(err, 0, now);
      } else if (fabsf(err) < TOL + TOL_GROW * iters) {
        reportDone(err, 1, now);
      } else if (iters >= MAX_TRIM) {
        reportDone(err, 2, now);
      } else {
        if (haveLast && fabsf(servoDeg - lastCmd) > 0.3f) {      // secant plant gain, low-pass filtered
          float g = constrain((angAvg - lastMeas) / (servoDeg - lastCmd), GAIN_MIN, GAIN_MAX);
          gFilt = 0.5f * gFilt + 0.5f * g;
        }
        if (haveLast) {                                          // damp on sign flip, push when stuck
          if (err * lastErr < 0) scale = fmaxf(0.3f, scale * 0.6f);
          else if (fabsf(err) > 0.7f * fabsf(lastErr)) scale = fminf(1.5f, scale * 1.3f);
        }
        lastCmd = servoDeg; lastMeas = angAvg; lastErr = err; haveLast = true;
        float step = constrain(scale * err / gFilt, -MAX_STEP, MAX_STEP);
        iters++;
        writeServo(servoDeg + step);
        cmdTime = now; quietSince = 0; state = 2;
      }
    }
  }
  if (streamOn) Serial.printf("%lu,%.2f,%.3f,%.3f,%.3f,%d,%d,%d,%d\n", now, servoDeg, target, angFast, angAvg, state,
                v[0], v[1], v[2]);
}
