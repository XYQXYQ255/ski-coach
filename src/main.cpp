#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>

// ============ CONFIG ============
const char* AP_SSID = "SkiCoach";
const char* AP_PASS = "12345678";

// I2C0: Left foot MPU6050
const int I2C0_SDA = 41, I2C0_SCL = 42;
const uint8_t MPU_L_ADDR = 0x68;

// I2C1: Right foot MPU6050
const int I2C1_SDA = 4, I2C1_SCL = 5;
const uint8_t MPU_R_ADDR = 0x68;

// Motors
const int MOTOR_L_PIN = 7, MOTOR_L_CH = 0;
const int MOTOR_R_PIN = 8, MOTOR_R_CH = 1;
const int MOTOR_FREQ = 1000, MOTOR_RES = 8;

// Thresholds
const float FALL_ACCEL = 3.0f;
const float FALL_ANGLE = 45.0f;
const float LEAN_BACK_THRESH = 25.0f;
const float ASYMMETRY_THRESH = 15.0f;
const int CALIB_SAMPLES = 100;

// ============ STATE ============
// Left MPU6050
float lPitch=0, lRoll=0, lAccel=1.0;
bool lOk=false, lCalibrated=false, lCalibrating=false;
int lCalibCount=0;
float lCalibSumP=0, lCalibSumR=0, lOffsetP=0, lOffsetR=0;

// Right MPU6050
float rPitch=0, rRoll=0, rAccel=1.0;
bool rOk=false, rCalibrated=false, rCalibrating=false;
int rCalibCount=0;
float rCalibSumP=0, rCalibSumR=0, rOffsetP=0, rOffsetR=0;

// Motors
int motorL=0, motorR=0;
unsigned long motorLEnd=0, motorREnd=0;
int motorLIntensity = 200, motorRIntensity = 200; // 0-255 PWM

// Mode & feedback
String userMode = "student"; // "coach" or "student"
bool recording = false, hasReference = false;
unsigned long recordStart = 0;
String recordData = ""; // coach reference JSON
bool studentRecording = false;
unsigned long studentStart = 0;
String studentData = "";
float devThreshold = 10.0f; // degrees
float devLPitch=0, devLRoll=0, devRPitch=0, devRRoll=0;

// Reference points for comparison
struct RefPoint { float lP, lR, rP, rR; };
RefPoint refPoints[300];
int refPointCount = 0;
int score = -1; // -1 = no score
String grade = "";

// Fall detection
bool fallConfirmed = false;
unsigned long fallTime = 0;

// Timing
unsigned long lastMPU20=0, lastMotor10=0;

// ============ OBJECTS ============
WebServer server(80);

// ============ FORWARD ============
extern const char INDEX_HTML[] PROGMEM;
void handleRoot();
void handleAPIState();
void handleAPIControl();
bool initMPU(int sda, int scl, uint8_t addr, bool useWire1);
void readMPU(int sda, int scl, uint8_t addr, bool useWire1, float &p, float &r, float &a, bool ok, bool calibrating, bool calibrated, float &offsetP, float &offsetR, int &calibCount, float &calibSumP, float &calibSumR);
void startCalib(bool &calibrating, bool &calibrated, int &count, float &sumP, float &sumR, float &offP, float &offR, const char* label);
void runCalib(float rawP, float rawR, bool &calibrating, bool &calibrated, int &count, float &sumP, float &sumR, float &offP, float &offR, const char* label);
void evaluateFall();
void updateFeedback();
void buzzMotor(int &mode, unsigned long &end, int ch, int newMode);
void updateMotor(int &mode, unsigned long &end, int ch);
String stateJson();

// ============ I2C HELPERS ============
bool i2cWriteByte(TwoWire &w, uint8_t addr, uint8_t reg, uint8_t val) {
  w.beginTransmission(addr); w.write(reg); w.write(val);
  return w.endTransmission() == 0;
}

// ============ MPU6050 ============
bool initMPU(int sda, int scl, uint8_t addr, bool useWire1) {
  TwoWire &w = useWire1 ? Wire1 : Wire;
  w.beginTransmission(addr);
  if (w.endTransmission() != 0) return false;
  i2cWriteByte(w, addr, 0x6B, 0x00);
  i2cWriteByte(w, addr, 0x1C, 0x08);
  i2cWriteByte(w, addr, 0x1B, 0x00);
  i2cWriteByte(w, addr, 0x1A, 0x04);
  return true;
}

void readMPU(int sda, int scl, uint8_t addr, bool useWire1,
             float &p, float &r, float &a, bool ok,
             bool calibrating, bool calibrated,
             float &offsetP, float &offsetR,
             int &calibCount, float &calibSumP, float &calibSumR) {
  if (!ok) return;
  TwoWire &w = useWire1 ? Wire1 : Wire;
  w.beginTransmission(addr); w.write(0x3B);
  if (w.endTransmission(false) != 0) return;
  w.requestFrom(addr, (uint8_t)14);
  if (w.available() < 14) return;
  int16_t ax=(w.read()<<8)|w.read(), ay=(w.read()<<8)|w.read(), az=(w.read()<<8)|w.read();
  w.read(); w.read();
  w.read(); w.read(); w.read(); w.read();

  float ax_g=ax/8192.0f, ay_g=ay/8192.0f, az_g=az/8192.0f;
  float rawP = atan2(ay_g, az_g) * 180.0f / PI;
  float rawR = atan2(-ax_g, sqrt(ay_g*ay_g + az_g*az_g)) * 180.0f / PI;

  if (calibrating) { runCalib(rawP, rawR, calibrating, calibrated, calibCount, calibSumP, calibSumR, offsetP, offsetR, useWire1?"R":"L"); return; }
  if (calibrated) { p = rawP - offsetP; r = rawR - offsetR; }
  else { p = rawP; r = rawR; }
  a = sqrt(ax_g*ax_g + ay_g*ay_g + az_g*az_g);
}

// ============ CALIBRATION ============
void startCalib(bool &calibrating, bool &calibrated, int &count, float &sumP, float &sumR, float &offP, float &offR, const char* label) {
  calibrating=true; calibrated=false; count=0; sumP=0; sumR=0;
  Serial.printf("MPU(%s): calibration started\n", label);
}

void runCalib(float rawP, float rawR, bool &calibrating, bool &calibrated, int &count, float &sumP, float &sumR, float &offP, float &offR, const char* label) {
  sumP+=rawP; sumR+=rawR; count++;
  if (count >= CALIB_SAMPLES) {
    offP=sumP/count; offR=sumR/count;
    calibrated=true; calibrating=false;
    Serial.printf("MPU(%s): calibrated P=%.2f R=%.2f\n", label, offP, offR);
  }
}

// ============ FALL DETECTION ============
void evaluateFall() {
  if (!lOk && !rOk) return;
  if (fallConfirmed) {
    if (millis() - fallTime > 300000) { fallConfirmed = false; Serial.println("Fall: auto-reset 30min"); }
    return;
  }
  float maxAccel = (lAccel > rAccel) ? lAccel : rAccel;
  float maxPitch = (fabs(lPitch) > fabs(rPitch)) ? fabs(lPitch) : fabs(rPitch);
  float maxRoll  = (fabs(lRoll) > fabs(rRoll)) ? fabs(lRoll) : fabs(rRoll);
  if (maxAccel > FALL_ACCEL && maxPitch > FALL_ANGLE && maxRoll > FALL_ANGLE) {
    fallConfirmed = true; fallTime = millis();
    buzzMotor(motorL, motorLEnd, MOTOR_L_CH, 3);
    buzzMotor(motorR, motorREnd, MOTOR_R_CH, 3);
    Serial.println("FALL DETECTED!");
  }
}

// ============ FEEDBACK ============
void compareWithRef() {
  devLPitch=0;devLRoll=0;devRPitch=0;devRRoll=0;
  if (!hasReference || userMode != "student" || studentRecording) return;
  // Time-based comparison for non-recording student mode: use elapsed time since last student run
  // Falls back to instantaneous comparison against first reference point
  float asym = fabs(lRoll - rRoll);
  float lean = (lPitch > rPitch) ? lPitch : rPitch;
  if (asym > devThreshold) {
    if (fabs(lRoll) > fabs(rRoll)) {
      devLRoll = asym;
      if (motorL == 0) buzzMotor(motorL, motorLEnd, MOTOR_L_CH, 2);
    } else {
      devRRoll = asym;
      if (motorR == 0) buzzMotor(motorR, motorREnd, MOTOR_R_CH, 2);
    }
  }
  if (lean > LEAN_BACK_THRESH) {
    devLPitch = lean; devRPitch = lean;
    if (motorL == 0) buzzMotor(motorL, motorLEnd, MOTOR_L_CH, 1);
    if (motorR == 0) buzzMotor(motorR, motorREnd, MOTOR_R_CH, 1);
  }
}

void updateFeedback() {
  if (userMode != "student") return;
  if (hasReference) compareWithRef();
  else {
    // No reference: just asymmetry + lean back detection
    float asym = fabs(lRoll - rRoll);
    if (asym > ASYMMETRY_THRESH) {
      if (fabs(lRoll) > fabs(rRoll)) {
        if (motorL == 0) buzzMotor(motorL, motorLEnd, MOTOR_L_CH, 2);
      } else {
        if (motorR == 0) buzzMotor(motorR, motorREnd, MOTOR_R_CH, 2);
      }
    }
    if (lPitch > LEAN_BACK_THRESH && rPitch > LEAN_BACK_THRESH) {
      if (motorL == 0) buzzMotor(motorL, motorLEnd, MOTOR_L_CH, 1);
      if (motorR == 0) buzzMotor(motorR, motorREnd, MOTOR_R_CH, 1);
    }
  }
}

// ============ MOTOR ============
int motorIntensity(int ch) { return ch == MOTOR_L_CH ? motorLIntensity : motorRIntensity; }

void buzzMotor(int &mode, unsigned long &end, int ch, int newMode) {
  if (newMode > 0 && motorIntensity(ch) == 0) return; // intensity=0 disables
  mode = newMode;
  int I = motorIntensity(ch);
  switch (mode) {
    case 0: ledcWrite(ch, 0); break;
    case 1: end=millis()+80; ledcWrite(ch, I*150/255); break;
    case 2: end=millis()+200; ledcWrite(ch, I*220/255); break;
    case 3: end=millis()+120; ledcWrite(ch, I*255/255); break;
    case 5: end=millis()+60; ledcWrite(ch, I*180/255); break;
    case 6: end=millis()+3000; ledcWrite(ch, I*200/255); break;
  }
}

void updateMotor(int &mode, unsigned long &end, int ch) {
  if (mode == 0) return;
  if (millis() >= end) { mode = 0; ledcWrite(ch, 0); }
}

// ============ JSON ============
String stateJson() {
  String s = "{";
  s += "\"lPitch\":" + String(lPitch,1) + ",\"lRoll\":" + String(lRoll,1) + ",\"lAccel\":" + String(lAccel,2) + ",";
  s += "\"rPitch\":" + String(rPitch,1) + ",\"rRoll\":" + String(rRoll,1) + ",\"rAccel\":" + String(rAccel,2) + ",";
  s += "\"lOk\":" + String(lOk?1:0) + ",\"rOk\":" + String(rOk?1:0) + ",";
  s += "\"lCalibrated\":" + String(lCalibrated?1:0) + ",\"rCalibrated\":" + String(rCalibrated?1:0) + ",";
  s += "\"lCalibrating\":" + String(lCalibrating?1:0) + ",\"rCalibrating\":" + String(rCalibrating?1:0) + ",";
  s += "\"motorL\":" + String(motorL) + ",\"motorR\":" + String(motorR) + ",";
  s += "\"motorLIntensity\":" + String(motorLIntensity) + ",\"motorRIntensity\":" + String(motorRIntensity) + ",";
  s += "\"fallConfirmed\":" + String(fallConfirmed?1:0) + ",";
  s += "\"mode\":\"" + userMode + "\",\"recording\":" + String(recording?1:0) + ",\"hasReference\":" + String(hasReference?1:0) + ",";
  s += "\"studentRecording\":" + String(studentRecording?1:0) + ",\"devThreshold\":" + String(devThreshold,0) + ",";
  s += "\"devLPitch\":" + String(devLPitch,1) + ",\"devLRoll\":" + String(devLRoll,1) + ",";
  s += "\"devRPitch\":" + String(devRPitch,1) + ",\"devRRoll\":" + String(devRRoll,1) + ",";
  s += "\"score\":" + String(score) + ",\"grade\":\"" + grade + "\",";
  s += "\"refPointCount\":" + String(refPointCount);
  if (hasReference) s += ",\"reference\":" + recordData;
  s += "}";
  return s;
}

// ============ HTTP ============
void handleRoot() { server.send_P(200, "text/html", INDEX_HTML); }
void handleAPIState() { server.send(200, "application/json", stateJson()); }
void handleAPIControl() {
  if (server.method() != HTTP_POST) { server.send(405, "text/plain", "Method Not Allowed"); return; }
  for (int i = 0; i < server.args(); i++) {
    String k = server.argName(i), v = server.arg(i);
    if (k == "mode") userMode = v;
    else if (k == "calibrateL" && v == "1") startCalib(lCalibrating, lCalibrated, lCalibCount, lCalibSumP, lCalibSumR, lOffsetP, lOffsetR, "L");
    else if (k == "calibrateR" && v == "1") startCalib(rCalibrating, rCalibrated, rCalibCount, rCalibSumP, rCalibSumR, rOffsetP, rOffsetR, "R");
    else if (k == "record" && v == "1") {
      recording = true; recordStart = millis(); recordData = "["; hasReference = false;
      refPointCount = 0; score = -1; grade = "";
      Serial.println("Coach recording started");
    }
    else if (k == "record" && v == "0") {
      recording = false;
      if (recordData.endsWith(",")) recordData = recordData.substring(0, recordData.length()-1);
      recordData += "]"; hasReference = true;
      Serial.printf("Coach recording saved: %d pts, %d chars\n", refPointCount, recordData.length());
    }
    else if (k == "studentRecord" && v == "1") {
      studentRecording = true; studentStart = millis(); studentData = "[";
      devLPitch = 0; devLRoll = 0; devRPitch = 0; devRRoll = 0;
      score = -1; grade = "";
      Serial.println("Student recording started");
    }
    else if (k == "studentRecord" && v == "0") {
      studentRecording = false;
      if (studentData.endsWith(",")) studentData = studentData.substring(0, studentData.length()-1);
      studentData += "]";
      // Compute score from deviation averages
      if (hasReference && refPointCount > 0) {
        float avgDev = (devLPitch + devLRoll + devRPitch + devRRoll) / 4.0f;
        score = (int)(100.0f - avgDev * 2.0f);
        if (score < 0) score = 0; if (score > 100) score = 100;
        if (score >= 95) grade = "S";
        else if (score >= 85) grade = "A";
        else if (score >= 70) grade = "B";
        else if (score >= 50) grade = "C";
        else grade = "D";
      }
      Serial.printf("Student recording saved, score=%d grade=%s\n", score, grade.c_str());
    }
    else if (k == "clearRef") { recordData = ""; hasReference = false; refPointCount = 0; score = -1; grade = ""; }
    else if (k == "resetFall") { fallConfirmed = false; }
    else if (k == "vibrateL") buzzMotor(motorL, motorLEnd, MOTOR_L_CH, v.toInt());
    else if (k == "vibrateR") buzzMotor(motorR, motorREnd, MOTOR_R_CH, v.toInt());
    else if (k == "intensityL") motorLIntensity = constrain(v.toInt(), 0, 255);
    else if (k == "intensityR") motorRIntensity = constrain(v.toInt(), 0, 255);
    else if (k == "threshold") devThreshold = constrain(v.toFloat(), 3.0f, 45.0f);
  }
  server.send(200, "application/json", "{\"ok\":1}");
}

// ============ EMBEDDED HTML ============
const char INDEX_HTML[] PROGMEM = R"=====(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1.0,user-scalable=no">
<title>双板滑雪智能教练</title>
<style>
*{margin:0;padding:0;box-sizing:border-box}
:root{--bg:#0b121c;--surface:#131f30;--elevated:#1a2d42;--border:#243d58;--text:#e4ecf4;--dim:#8da4ba;--muted:#4a6882;--accent:#f04a5a;--green:#22c55e;--amber:#f59e0b;--blue:#4d8fd9;--orange:#f08440;--cyan:#5bbcd6;--radius:12px;--radius-sm:8px}
body{font-family:system-ui,sans-serif;background:linear-gradient(180deg,#0b121c 0%,#0f1a28 40%,#111e30 100%);color:var(--text);min-height:100dvh;padding:8px;max-width:800px;margin:0 auto;user-select:none;-webkit-user-select:none}
body::before{content:'';position:fixed;top:0;left:0;width:100%;height:100%;background:radial-gradient(ellipse at 50% 0%,rgba(80,140,200,.04) 0%,transparent 60%),radial-gradient(ellipse at 80% 100%,rgba(60,100,160,.03) 0%,transparent 50%);pointer-events:none;z-index:0}
.topbar{display:flex;align-items:center;gap:8px;padding:10px 14px;background:var(--surface);border:1px solid var(--border);border-radius:var(--radius);margin-bottom:8px;flex-wrap:wrap;position:relative;z-index:1}
.topbar .brand{display:flex;align-items:center;gap:8px;flex:1}
.topbar .icon{width:34px;height:34px;border-radius:8px;background:linear-gradient(135deg,#4d8fd9,#5bbcd6);display:flex;align-items:center;justify-content:center;font-size:18px;flex-shrink:0;box-shadow:0 0 12px rgba(77,143,217,.25)}
.topbar h1{font-size:14px;font-weight:600}.topbar span{font-size:10px;color:var(--dim);display:block}
.status{display:flex;align-items:center;gap:4px;font-size:11px;padding:4px 10px;border-radius:14px;font-weight:500}
.status.on{background:rgba(34,197,94,.12);color:var(--green)}.status.off{background:rgba(244,63,94,.12);color:var(--accent)}
.status .dot{width:7px;height:7px;border-radius:50%}.status.on .dot{background:var(--green)}.status.off .dot{background:var(--accent)}
.timer{font-size:18px;font-weight:700;font-variant-numeric:tabular-nums;min-width:70px;text-align:right}
.panel{background:var(--surface);border:1px solid var(--border);border-radius:var(--radius);padding:14px;margin-bottom:8px;position:relative;z-index:1}
.panel h3{font-size:11px;font-weight:600;color:var(--dim);margin-bottom:10px;text-transform:uppercase;letter-spacing:.5px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:8px}@media(max-width:640px){.grid{grid-template-columns:1fr}}
.ski-canvas-wrap canvas{width:100%;display:block;border-radius:var(--radius-sm);background:linear-gradient(180deg,#0f1e30 0%,#162a40 50%,#1a3048 100%);cursor:grab}
.ski-hint{text-align:center;font-size:9px;color:var(--muted);margin-top:4px}
.sensor-row{display:flex;gap:8px;text-align:center;margin-top:4px}
.sensor-badge{flex:1;padding:6px;border-radius:6px;background:var(--elevated);font-size:10px}
.sensor-badge .status-dot{display:inline-block;width:6px;height:6px;border-radius:50%;margin-right:3px}
.sensor-badge .ok{background:var(--green)}.sensor-badge .none{background:var(--accent)}
.vital-row{display:flex;gap:8px;margin-top:10px}
.vital-box{flex:1;text-align:center;padding:8px;background:var(--elevated);border-radius:var(--radius-sm)}
.vital-box .val{font-size:18px;font-weight:700}.vital-box .lbl{font-size:9px;color:var(--dim)}
.btn{padding:6px 14px;border-radius:8px;border:1px solid var(--border);background:var(--elevated);color:var(--text);font-size:11px;font-weight:600;cursor:pointer;font-family:inherit;transition:all .2s}
.btn:hover{border-color:var(--accent)}.btn.accent{background:var(--accent);border-color:var(--accent);color:#fff}
.btn.accent2{background:var(--green);border-color:var(--green);color:#fff}
.btn.accent3{background:var(--cyan);border-color:var(--cyan);color:#fff}
.btn-row{display:flex;gap:6px;flex-wrap:wrap;margin-top:8px}
.voice-btn{width:34px;height:34px;border-radius:50%;border:1px solid var(--border);background:var(--elevated);font-size:14px;cursor:pointer;display:flex;align-items:center;justify-content:center;flex-shrink:0}
.voice-btn.on{background:rgba(34,197,94,.15);border-color:var(--green)}
.voice-btn.off{background:rgba(244,63,94,.08);border-color:var(--accent);opacity:.6}
.mode-tab{display:flex;gap:0;border-radius:8px;overflow:hidden;border:1px solid var(--border)}
.mode-tab button{padding:5px 14px;border:none;background:var(--elevated);color:var(--text);font-size:11px;cursor:pointer;font-family:inherit;transition:all .2s}
.mode-tab button.active{background:linear-gradient(135deg,#4d8fd9,#5bbcd6);color:#fff;box-shadow:0 0 10px rgba(77,143,217,.3)}
.evt-log{max-height:160px;overflow-y:auto;font-size:10px}
.evt-item{padding:6px 8px;border-bottom:1px solid var(--border);display:flex;justify-content:space-between;gap:8px}
.evt-item .evt-time{color:var(--dim);flex-shrink:0}
.fall-overlay{position:fixed;top:0;left:0;width:100%;height:100%;background:rgba(180,20,0,.95);z-index:200;display:none;flex-direction:column;align-items:center;justify-content:center;text-align:center;padding:20px}
.fall-overlay.show{display:flex;animation:fallFlash .8s infinite}
@keyframes fallFlash{0%,100%{background:rgba(180,20,0,.95)}50%{background:rgba(220,50,20,.95)}}
.fall-title{font-size:28px;font-weight:900;color:#fff;margin-bottom:8px}
.fall-sub{font-size:14px;color:rgba(255,255,255,.8);margin-bottom:20px}
.fall-dismiss{padding:10px 24px;border-radius:8px;border:2px solid rgba(255,255,255,.4);background:transparent;color:#fff;font-size:14px;cursor:pointer;font-family:inherit;font-weight:700}
.slider-row{display:flex;align-items:center;gap:8px;margin-top:6px}
.slider-row label{font-size:10px;color:var(--dim);min-width:50px;text-align:right}
.slider-row input[type=range]{flex:1;accent-color:var(--accent)}
.slider-row .slider-val{font-size:10px;color:var(--text);min-width:30px;text-align:left}
.dev-grid{display:grid;grid-template-columns:1fr 1fr;gap:4px;margin-top:6px}
.dev-item{text-align:center;padding:4px;background:var(--bg);border-radius:4px;font-size:10px}
.dev-item .dev-val{font-size:14px;font-weight:700}.dev-item .dev-lbl{color:var(--dim)}
.dev-item.warn .dev-val{color:var(--accent)}
.score-wrap{text-align:center;margin-top:10px;display:none}
.score-num{font-size:42px;font-weight:900;line-height:1}.score-grade{font-size:24px;font-weight:700;margin-left:8px}
.grade-S{color:#ffd700}.grade-A{color:var(--green)}.grade-B{color:var(--blue)}.grade-C{color:var(--orange)}.grade-D{color:var(--accent)}
.hidden{display:none!important}
</style>
</head>
<body>
<div class="topbar">
  <div class="brand"><div class="icon">⛷</div><div><h1>双板滑雪智能教练</h1><span>双脚姿态对比 · 实时震动反馈</span></div></div>
  <div class="mode-tab" id="modeTab">
    <button id="tabCoach" onclick="setMode('coach')">🎓 教练</button>
    <button id="tabStudent" class="active" onclick="setMode('student')">🎿 学生</button>
  </div>
  <button class="voice-btn on" id="voiceBtn" onclick="toggleVoice()">🔊</button>
  <div class="status on" id="connStatus"><span class="dot"></span><span id="connText">已连接</span></div>
  <div class="timer" id="timerDisplay">00:00</div>
</div>
<div class="grid">
  <div class="panel"><h3>⛷ 滑雪姿态 <span style="font-size:9px;font-weight:400;color:var(--muted)" id="mpuStatus">(检测中...)</span></h3>
    <div class="ski-canvas-wrap"><canvas id="skiCanvas" width="300" height="240"></canvas></div>
    <div class="ski-hint" id="skiHint">🖱 拖动旋转查看</div>
    <div class="sensor-row">
      <div class="sensor-badge"><span class="status-dot none" id="ldot"></span> 左脚 <span id="lPitchBadge">--</span></div>
      <div class="sensor-badge"><span class="status-dot none" id="rdot"></span> 右脚 <span id="rPitchBadge">--</span></div>
    </div>
    <div class="btn-row" style="margin-top:6px">
      <button class="btn" onclick="calibrate('L')">校准左脚</button>
      <button class="btn" onclick="calibrate('R')">校准右脚</button>
      <button class="btn" style="color:var(--accent)" onclick="simFall()">模拟摔倒</button>
    </div>
  </div>
  <div class="panel"><h3>📊 实时数据</h3>
    <div class="vital-row"><div class="vital-box"><div class="val" style="color:var(--cyan)" id="lRollVal">0°</div><div class="lbl">左脚立刃</div></div><div class="vital-box"><div class="val" style="color:var(--orange)" id="rRollVal">0°</div><div class="lbl">右脚立刃</div></div></div>
    <div class="vital-row"><div class="vital-box"><div class="val" id="asymVal">0°</div><div class="lbl">不对称度</div></div><div class="vital-box"><div class="val" id="leanVal">0°</div><div class="lbl">重心后仰</div></div></div>
    <!-- Coach controls -->
    <div id="coachCtrls" class="hidden" style="margin-top:10px">
      <span style="font-size:10px;color:var(--dim)">教练录制:</span>
      <button class="btn accent2" id="recBtn" onclick="toggleRecord()">开始录制</button>
      <button class="btn" onclick="clearRef()">清除</button>
      <span style="font-size:9px;color:var(--dim);margin-left:4px" id="recStatus">无参考数据</span>
    </div>
    <!-- Student controls -->
    <div id="studentCtrls" style="margin-top:10px">
      <div style="display:flex;align-items:center;gap:6px;flex-wrap:wrap">
        <span style="font-size:10px;color:var(--dim)">对比:</span>
        <button class="btn accent3" id="stuRecBtn" onclick="toggleStudentRecord()">开始对比</button>
        <span style="font-size:9px;color:var(--dim)" id="stuRecStatus">就绪</span>
      </div>
      <div class="slider-row" style="margin-top:6px">
        <label>偏差阈值</label>
        <input type="range" id="thresholdSlider" min="3" max="45" value="10" oninput="updateThreshold(this.value)">
        <span class="slider-val" id="thresholdVal">10°</span>
      </div>
      <!-- Deviation display -->
      <div class="dev-grid">
        <div class="dev-item" id="devLP"><div class="dev-val">0°</div><div class="dev-lbl">左脚俯仰偏差</div></div>
        <div class="dev-item" id="devLR"><div class="dev-val">0°</div><div class="dev-lbl">左脚立刃偏差</div></div>
        <div class="dev-item" id="devRP"><div class="dev-val">0°</div><div class="dev-lbl">右脚俯仰偏差</div></div>
        <div class="dev-item" id="devRR"><div class="dev-val">0°</div><div class="dev-lbl">右脚立刃偏差</div></div>
      </div>
      <!-- Score -->
      <div class="score-wrap" id="scoreWrap">
        <span class="score-num" id="scoreNum">--</span>
        <span class="score-grade" id="scoreGrade"></span>
        <div style="font-size:10px;color:var(--dim)">得分</div>
      </div>
    </div>
  </div>
</div>
<!-- Motor intensity -->
<div class="panel"><h3>🔧 马达强度调节</h3>
  <div style="display:grid;grid-template-columns:1fr 1fr;gap:10px">
    <div>
      <div class="slider-row"><label style="color:var(--cyan)">左脚马达</label><input type="range" id="intensityL" min="0" max="255" value="200" oninput="updateIntensity('L',this.value)"><span class="slider-val" id="intensityLVal">200</span></div>
      <div class="btn-row"><button class="btn" onclick="vibrate('L')">测试左脚</button></div>
    </div>
    <div>
      <div class="slider-row"><label style="color:var(--orange)">右脚马达</label><input type="range" id="intensityR" min="0" max="255" value="200" oninput="updateIntensity('R',this.value)"><span class="slider-val" id="intensityRVal">200</span></div>
      <div class="btn-row"><button class="btn" onclick="vibrate('R')">测试右脚</button></div>
    </div>
  </div>
</div>
<div class="panel"><h3>📋 事件记录</h3>
  <div class="evt-log" id="eventLog"><div style="color:var(--dim);font-size:10px;text-align:center;padding:10px">暂无事件</div></div>
  <div class="btn-row">
    <button class="btn" onclick="exportCSV()">📥 导出CSV</button>
    <button class="btn" onclick="clearAll()">🗑 清除</button>
  </div>
</div>
<div class="fall-overlay" id="fallOverlay">
  <div class="fall-title">⚠ 检测到摔倒！</div>
  <div class="fall-sub">双脚震动已触发</div>
  <button class="fall-dismiss" onclick="dismissFall()">我已安全 / 解除</button>
</div>
<script>
// ============ STATE ============
let lP=0,lR=0,rP=0,rR=0,lOk=false,rOk=false,lCal=false,rCal=false,lCaling=false,rCaling=false;
let motorL=0,motorR=0,fall=false,gMode='student',recording=false,hasRef=false,sRecording=false;
let voiceOn=true,evtLog=[],mlI=200,mrI=200,thresh=10;
let score=-1,grade='',devLP=0,devLR=0,devRP=0,devRR=0;
let dragLP=0,dragLR=0,dragRP=0,dragRR=0;

// ============ VOICE ============
function speak(t){if(!voiceOn)return;try{let u=new SpeechSynthesisUtterance(t);u.lang='zh-CN';u.rate=.9;speechSynthesis.cancel();speechSynthesis.speak(u)}catch(e){}}
function toggleVoice(){voiceOn=!voiceOn;let b=document.getElementById('voiceBtn');b.textContent=voiceOn?'🔊':'🔇';b.className='voice-btn '+(voiceOn?'on':'off');if(voiceOn)speak('语音已开启')}

// ============ SKI 3D ============
function drawSki(){
  let c=document.getElementById('skiCanvas'),W=c.width,H=c.height,ctx=c.getContext('2d');
  ctx.clearRect(0,0,W,H);
  let cx=W/2,cy=H/2+35,dist=180;
  let lp=(lOk&&lCal)?lP:dragLP, lr=(lOk&&lCal)?lR:dragLR;
  let rp=(rOk&&rCal)?rP:dragRP, rr=(rOk&&rCal)?rR:dragRR;
  const proj=(x,y,z)=>{let s=dist/(dist+z+30);return[cx+x*s,cy-y*s];};
  const rot=(x,y,z,pr,rr)=>{let y1=y*Math.cos(pr)-z*Math.sin(pr),z1=y*Math.sin(pr)+z*Math.cos(pr),x2=x*Math.cos(rr)+z1*Math.sin(rr),z2=-x*Math.sin(rr)+z1*Math.cos(rr);return[x2,y1,z2];};
  const drawPoly=(pts)=>{ctx.beginPath();for(let i=0;i<pts.length;i++){let[p]=proj(...pts[i]);i==0?ctx.moveTo(p[0],p[1]):ctx.lineTo(p[0],p[1])}ctx.closePath();ctx.fill();ctx.stroke()};
  const line=(a,b)=>{ctx.beginPath();let[p]=proj(...a);ctx.moveTo(p[0],p[1]);[p]=proj(...b);ctx.lineTo(p[0],p[1]);ctx.stroke()};

  // Ground grid
  ctx.strokeStyle='rgba(180,200,220,.06)';ctx.lineWidth=1;
  for(let i=-5;i<=5;i++){let z=i*8;ctx.beginPath();let[p]=proj(-30,-8,z,0,0);ctx.moveTo(p[0],p[1]);[p]=proj(30,-8,z,0,0);ctx.lineTo(p[0],p[1]);ctx.stroke()}

  let lpr=lp*Math.PI/180,lrr=lr*Math.PI/180;
  let rpr=rp*Math.PI/180,rrr=rr*Math.PI/180;
  const SNOW=-7.5, L=-9, R=9;

  function drawOneSki(skiX,pr,rr,topColor,edgeColor){
    // Ski top surface - narrower waist, wider tip/tail
    ctx.fillStyle=topColor;ctx.strokeStyle=edgeColor;ctx.lineWidth=1.8;
    drawPoly([
      rot(skiX-2.8,SNOW,-24,pr,rr),rot(skiX+2.8,SNOW,-24,pr,rr),
      rot(skiX+2.2,SNOW,-10,pr,rr),rot(skiX+1.8,SNOW,0,pr,rr),
      rot(skiX+2.2,SNOW,10,pr,rr),rot(skiX+3,SNOW,20,pr,rr),
      rot(skiX+1.5,SNOW+4,26,pr,rr),rot(skiX-1.5,SNOW+4,26,pr,rr),
      rot(skiX-3,SNOW,20,pr,rr),rot(skiX-2.2,SNOW,10,pr,rr),
      rot(skiX-1.8,SNOW,0,pr,rr),rot(skiX-2.2,SNOW,-10,pr,rr)
    ]);
    // Binding
    ctx.fillStyle='rgba(0,0,0,.4)';ctx.strokeStyle='rgba(255,255,255,.25)';ctx.lineWidth=1;
    drawPoly([rot(skiX-2.5,SNOW-0.1,-3,pr,rr),rot(skiX+2.5,SNOW-0.1,-3,pr,rr),rot(skiX+2.5,SNOW-0.1,3,pr,rr),rot(skiX-2.5,SNOW-0.1,3,pr,rr)]);
    // Center groove line
    ctx.strokeStyle='rgba(255,255,255,.12)';ctx.lineWidth=.6;
    line(rot(skiX,SNOW-0.15,-22,pr,rr),rot(skiX,SNOW-0.15,22,pr,rr));
  }
  drawOneSki(L,lpr,lrr,'#1e3a5c','#4d8fd9');
  drawOneSki(R,rpr,rrr,'#3d2818','#f08440');

  // === SKIER BODY ===
  let bpr=((lp+rp)/2)*Math.PI/180,brr=((lr+rr)/2)*Math.PI/180;
  // Head (helmet)
  ctx.fillStyle='#2a3a50';ctx.strokeStyle='#6a8ab0';ctx.lineWidth=1.5;
  ctx.beginPath();let[hp]=proj(...rot(0,2,-6,bpr,brr));ctx.arc(hp[0],hp[1],9,0,Math.PI*2);ctx.fill();ctx.stroke();
  // Goggles
  ctx.fillStyle='rgba(200,180,100,.7)';ctx.strokeStyle='rgba(255,255,255,.3)';ctx.lineWidth=1;
  ctx.beginPath();ctx.arc(hp[0],hp[1]-1,5.5,Math.PI*0.15,Math.PI*0.85);ctx.fill();ctx.stroke();

  // Neck
  ctx.strokeStyle='#c0a888';ctx.lineWidth=2;
  line(rot(0,-4,-6,bpr,brr),rot(0,-9,-7,bpr,brr));

  // Torso (jacket - wider at shoulders, narrow at waist)
  ctx.fillStyle='#c04040';ctx.strokeStyle='rgba(255,255,255,.25)';ctx.lineWidth=1.2;
  drawPoly([rot(-7,-9,-7,bpr,brr),rot(7,-9,-7,bpr,brr),rot(4.5,-20,-7,bpr,brr),rot(-4.5,-20,-7,bpr,brr)]);
  // Waist belt
  ctx.strokeStyle='rgba(255,255,255,.3)';ctx.lineWidth=1.8;
  line(rot(-4.5,-20,-7,bpr,brr),rot(4.5,-20,-7,bpr,brr));

  // Hips
  ctx.strokeStyle='#8899aa';ctx.lineWidth=2.5;
  line(rot(-5,-22,-7,bpr,brr),rot(5,-22,-7,bpr,brr));

  // Left leg (hip to binding)
  ctx.strokeStyle='#334455';ctx.lineWidth=3.5;ctx.lineCap='round';
  line(rot(-4,-22,-7,bpr,brr),rot(L-1,SNOW+0.5,0,((lpr+bpr)/2),((lrr+brr)/2)));
  // Right leg
  line(rot(4,-22,-7,bpr,brr),rot(R+1,SNOW+0.5,0,((rpr+bpr)/2),((rrr+brr)/2)));

  // Left arm + pole
  ctx.strokeStyle='#c04040';ctx.lineWidth=3;
  line(rot(-7,-12,-7,bpr,brr),rot(-14,-22,-4,bpr,brr));
  ctx.strokeStyle='#ccc';ctx.lineWidth=1.2;
  line(rot(-14,-22,-4,bpr,brr),rot(-16,SNOW,-10,bpr,brr));
  // Pole basket
  ctx.fillStyle='rgba(200,200,200,.3)';ctx.strokeStyle='rgba(255,255,255,.4)';ctx.lineWidth=.8;
  ctx.beginPath();let[bk]=proj(...rot(-16,SNOW+0.5,-10,bpr,brr));ctx.arc(bk[0],bk[1],3,0,Math.PI*2);ctx.fill();ctx.stroke();

  // Right arm + pole
  ctx.strokeStyle='#c04040';ctx.lineWidth=3;
  line(rot(7,-12,-7,bpr,brr),rot(14,-22,-4,bpr,brr));
  ctx.strokeStyle='#ccc';ctx.lineWidth=1.2;
  line(rot(14,-22,-4,bpr,brr),rot(16,SNOW,-10,bpr,brr));
  ctx.fillStyle='rgba(200,200,200,.3)';ctx.strokeStyle='rgba(255,255,255,.4)';ctx.lineWidth=.8;
  ctx.beginPath();[bk]=proj(...rot(16,SNOW+0.5,-10,bpr,brr));ctx.arc(bk[0],bk[1],3,0,Math.PI*2);ctx.fill();ctx.stroke();

  // Legend
  ctx.font='9px system-ui';ctx.fillStyle='#4d8fd9';ctx.fillText('左脚',8,H-16);
  ctx.fillStyle='#f08440';ctx.fillText('右脚',48,H-16);
  ctx.fillStyle='#8899aa';ctx.fillText('身体',88,H-16);
  ctx.fillStyle='rgba(180,200,220,.15)';ctx.fillText('雪面',128,H-16);
  document.getElementById('skiHint').textContent=(lOk&&lCal)||(rOk&&rCal)?'陀螺仪跟踪中':'拖动旋转视角';
}
// Mouse/touch drag
(function(){
  let c=document.getElementById('skiCanvas'),pressing=false,lx=0,ly=0;
  c.addEventListener('mousedown',e=>{pressing=true;lx=e.clientX;ly=e.clientY;e.preventDefault()});
  c.addEventListener('mousemove',e=>{if(!pressing)return;let dx=e.clientX-lx,dy=e.clientY-ly;lx=e.clientX;ly=e.clientY;dragRR+=dx*0.3;dragLP-=dy*0.3;dragLR+=dx*0.3;dragRP-=dy*0.3;dragLP=Math.max(-45,Math.min(45,dragLP));dragLR=Math.max(-45,Math.min(45,dragLR));dragRP=Math.max(-45,Math.min(45,dragRP));dragRR=Math.max(-45,Math.min(45,dragRR))});
  c.addEventListener('mouseup',()=>{pressing=false});c.addEventListener('mouseleave',()=>{pressing=false});
  c.addEventListener('touchstart',e=>{if(e.touches.length==1){pressing=true;lx=e.touches[0].clientX;ly=e.touches[0].clientY}e.preventDefault()},{passive:false});
  c.addEventListener('touchmove',e=>{if(!pressing||e.touches.length!=1)return;let dx=e.touches[0].clientX-lx,dy=e.touches[0].clientY-ly;lx=e.touches[0].clientX;ly=e.touches[0].clientY;dragRR+=dx*0.3;dragLP-=dy*0.3;dragLR+=dx*0.3;dragRP-=dy*0.3;dragLP=Math.max(-45,Math.min(45,dragLP));dragLR=Math.max(-45,Math.min(45,dragLR));dragRP=Math.max(-45,Math.min(45,dragRP));dragRR=Math.max(-45,Math.min(45,dragRR));e.preventDefault()},{passive:false});
  c.addEventListener('touchend',()=>{pressing=false});
})();

// ============ EVENTS ============
function log(desc){let ts=new Date().toTimeString().slice(0,8);evtLog.unshift({time:ts,desc});if(evtLog.length>50)evtLog.length=50;renderEvents()}
function renderEvents(){let h='';evtLog.forEach(e=>{h+='<div class="evt-item"><span class="evt-time">'+e.time+'</span><span>'+e.desc+'</span></div>'});document.getElementById('eventLog').innerHTML=h||'<div style="color:var(--dim);font-size:10px;text-align:center;padding:10px">暂无事件</div>'}

// ============ MODE ============
function setMode(m){
  gMode=m;document.getElementById('tabCoach').className=m==='coach'?'active':'';document.getElementById('tabStudent').className=m==='student'?'active':'';
  fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({mode:m})}).catch(()=>{});
  document.getElementById('coachCtrls').classList.toggle('hidden',m!=='coach');
  document.getElementById('studentCtrls').classList.toggle('hidden',m!=='student');
}
function calibrate(side){
  fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({['calibrate'+side]:'1'})}).catch(()=>{});
  speak('开始校准'+side+'脚传感器，请保持水平');log('校准'+side+'脚');
}
function toggleRecord(){
  let btn=document.getElementById('recBtn');
  if(recording){btn.textContent='开始录制';btn.className='btn accent2';recording=false;fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({record:'0'})}).catch(()=>{});log('停止教练录制')}
  else{btn.textContent='停止录制';btn.className='btn';recording=true;fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({record:'1'})}).catch(()=>{});log('开始教练录制')}
}
function clearRef(){fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({clearRef:'1'})}).catch(()=>{});hasRef=false;log('已清除参考数据')}
function vibrate(side){fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({['vibrate'+side]:'6'})}).catch(()=>{})}
function simFall(){document.getElementById('fallOverlay').classList.add('show');speak('检测到摔倒！');log('模拟摔倒')}
function dismissFall(){document.getElementById('fallOverlay').classList.remove('show');fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({resetFall:'1'})}).catch(()=>{})}
function exportCSV(){alert('CSV导出功能需连接ESP32后使用')}
function clearAll(){evtLog=[];renderEvents()}

// ============ STUDENT ============
function toggleStudentRecord(){
  let btn=document.getElementById('stuRecBtn');
  if(sRecording){btn.textContent='开始对比';btn.className='btn accent3';sRecording=false;fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({studentRecord:'0'})}).catch(()=>{});log('停止对比')}
  else{btn.textContent='停止对比';btn.className='btn';sRecording=true;fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({studentRecord:'1'})}).catch(()=>{});log('开始对比练习');speak('开始对比练习')}
}
function updateThreshold(v){thresh=parseInt(v);document.getElementById('thresholdVal').textContent=v+'°';fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({threshold:v})}).catch(()=>{})}
function updateIntensity(side,v){let val=parseInt(v);if(side==='L'){mlI=val;document.getElementById('intensityLVal').textContent=val}else{mrI=val;document.getElementById('intensityRVal').textContent=val}fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({['intensity'+side]:v})}).catch(()=>{})}

// ============ FEEDBACK VOICE ============
let lastAsymWarn=0,lastLeanWarn=0;
function checkFeedback(){
  if(sRecording)return;
  let asym=Math.abs(lR-rR);
  if(asym>15&&Date.now()-lastAsymWarn>5000){lastAsymWarn=Date.now();speak('左右不对称，注意均衡发力')}
  if(lP>25&&rP>25&&Date.now()-lastLeanWarn>5000){lastLeanWarn=Date.now();speak('重心后坐，身体前移')}
}

// ============ POLL ============
function pollState(){
  fetch('/api/state').then(r=>r.json()).then(d=>{
    lP=d.lPitch;lR=d.lRoll;rP=d.rPitch;rR=d.rRoll;
    lOk=d.lOk;rOk=d.rOk;lCal=d.lCalibrated;rCal=d.rCalibrated;
    lCaling=d.lCalibrating;rCaling=d.rCalibrating;
    motorL=d.motorL;motorR=d.motorR;fall=d.fallConfirmed;
    gMode=d.mode;recording=d.recording;hasRef=d.hasReference;
    sRecording=d.studentRecording;score=d.score;grade=d.grade;
    devLP=d.devLPitch;devLR=d.devLRoll;devRP=d.devRPitch;devRR=d.devRRoll;
    if(d.motorLIntensity!==undefined)mlI=d.motorLIntensity;
    if(d.motorRIntensity!==undefined)mrI=d.motorRIntensity;
    if(d.devThreshold!==undefined)thresh=d.devThreshold;

    document.getElementById('connStatus').className='status on';document.getElementById('connText').textContent='已连接';
    document.getElementById('ldot').className='status-dot '+(lOk?'ok':'none');
    document.getElementById('rdot').className='status-dot '+(rOk?'ok':'none');
    let ms=document.getElementById('mpuStatus');
    if(lOk&&rOk){if(lCaling||rCaling)ms.textContent='(校准中...)';else if(lCal&&rCal)ms.textContent='(已校准)';else ms.textContent='(未校准)'}
    else if(lOk||rOk)ms.textContent='(单脚在线)';else ms.textContent='(无传感器)';
    document.getElementById('lPitchBadge').textContent=lP.toFixed(1)+'°';
    document.getElementById('rPitchBadge').textContent=rP.toFixed(1)+'°';
    document.getElementById('lRollVal').textContent=lR.toFixed(1)+'°';
    document.getElementById('rRollVal').textContent=rR.toFixed(1)+'°';
    document.getElementById('asymVal').textContent=Math.abs(lR-rR).toFixed(1)+'°';
    document.getElementById('leanVal').textContent=Math.max(lP,rP).toFixed(1)+'°';
    // Coach status
    let rs=document.getElementById('recStatus');
    if(recording)rs.textContent='录制中...';
    else if(hasRef)rs.textContent='已录制 ('+(d.refPointCount||0)+' 点)';
    else rs.textContent='无参考数据';
    // Student status
    let ss=document.getElementById('stuRecStatus');
    if(sRecording)ss.textContent='对比中...';
    else if(score>=0)ss.textContent='得分: '+score+' ('+grade+')';
    else if(hasRef)ss.textContent='可开始对比';
    else ss.textContent='等待教练数据';
    // Deviation display
    document.getElementById('devLP').className='dev-item'+(devLP>thresh?' warn':'');
    document.getElementById('devLP').querySelector('.dev-val').textContent=devLP.toFixed(1)+'°';
    document.getElementById('devLR').className='dev-item'+(devLR>thresh?' warn':'');
    document.getElementById('devLR').querySelector('.dev-val').textContent=devLR.toFixed(1)+'°';
    document.getElementById('devRP').className='dev-item'+(devRP>thresh?' warn':'');
    document.getElementById('devRP').querySelector('.dev-val').textContent=devRP.toFixed(1)+'°';
    document.getElementById('devRR').className='dev-item'+(devRR>thresh?' warn':'');
    document.getElementById('devRR').querySelector('.dev-val').textContent=devRR.toFixed(1)+'°';
    // Score
    let sw=document.getElementById('scoreWrap');
    if(score>=0){sw.style.display='block';document.getElementById('scoreNum').textContent=score;let ge=document.getElementById('scoreGrade');ge.textContent=grade;ge.className='score-grade grade-'+grade}
    else sw.style.display='none';
    // Synced slider values
    document.getElementById('intensityLVal').textContent=mlI;document.getElementById('intensityL').value=mlI;
    document.getElementById('intensityRVal').textContent=mrI;document.getElementById('intensityR').value=mrI;
    document.getElementById('thresholdVal').textContent=thresh+'°';document.getElementById('thresholdSlider').value=thresh;
    // Fall
    if(fall)document.getElementById('fallOverlay').classList.add('show');
    if(gMode==='student'&&!sRecording)checkFeedback();
    drawSki();
  }).catch(()=>{document.getElementById('connStatus').className='status off';document.getElementById('connText').textContent='离线'});
}

let startTime=Date.now();
setInterval(()=>{let s=Math.floor((Date.now()-startTime)/1000),m=Math.floor(s/60);document.getElementById('timerDisplay').textContent=String(m).padStart(2,'0')+':'+String(s%60).padStart(2,'0')},1000);
document.addEventListener('keydown',e=>{if(e.key==='f')simFall();if(e.key==='m')toggleVoice();if(e.key==='1')calibrate('L');if(e.key==='2')calibrate('R')});
function init(){drawSki();setInterval(pollState,200);}init();
</script>
</body>
</html>
)=====";

// ============ SETUP ============
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== SkiCoach ESP32-S3 ===");

  // Safety: motors off
  ledcSetup(MOTOR_L_CH, MOTOR_FREQ, MOTOR_RES);
  ledcAttachPin(MOTOR_L_PIN, MOTOR_L_CH);
  ledcSetup(MOTOR_R_CH, MOTOR_FREQ, MOTOR_RES);
  ledcAttachPin(MOTOR_R_PIN, MOTOR_R_CH);
  ledcWrite(MOTOR_L_CH, 0); ledcWrite(MOTOR_R_CH, 0);
  delay(100);
  Serial.println("Motors: OFF");

  // I2C
  Wire.begin(I2C0_SDA, I2C0_SCL);
  Wire1.begin(I2C1_SDA, I2C1_SCL);
  Serial.println("I2C0 (L-MPU): GPIO 41/42");
  Serial.println("I2C1 (R-MPU): GPIO 4/5");

  // MPU6050
  lOk = initMPU(I2C0_SDA, I2C0_SCL, MPU_L_ADDR, false);
  rOk = initMPU(I2C1_SDA, I2C1_SCL, MPU_R_ADDR, true);
  Serial.println(lOk ? "Left MPU: OK" : "Left MPU: NOT FOUND");
  Serial.println(rOk ? "Right MPU: OK" : "Right MPU: NOT FOUND");

  // WiFi
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP: "); Serial.println(AP_SSID);
  Serial.print("IP: "); Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/api/state", handleAPIState);
  server.on("/api/control", handleAPIControl);
  server.begin();
  Serial.println("HTTP :80 ready");
}

void loop() {
  server.handleClient();
  unsigned long now = millis();
  if (now - lastMPU20 >= 20) {
    lastMPU20 = now;
    readMPU(I2C0_SDA, I2C0_SCL, MPU_L_ADDR, false, lPitch, lRoll, lAccel, lOk, lCalibrating, lCalibrated, lOffsetP, lOffsetR, lCalibCount, lCalibSumP, lCalibSumR);
    readMPU(I2C1_SDA, I2C1_SCL, MPU_R_ADDR, true, rPitch, rRoll, rAccel, rOk, rCalibrating, rCalibrated, rOffsetP, rOffsetR, rCalibCount, rCalibSumP, rCalibSumR);
    evaluateFall();
    if (userMode == "student" && hasReference && !studentRecording) updateFeedback();
    // Coach recording: save data point every 200ms
    static unsigned long lastRecordSave = 0;
    if (recording && now - lastRecordSave >= 200) {
      lastRecordSave = now;
      unsigned long t = now - recordStart;
      recordData += "{\"t\":" + String(t) + ",\"lP\":" + String(lPitch,1) + ",\"lR\":" + String(lRoll,1) + ",\"rP\":" + String(rPitch,1) + ",\"rR\":" + String(rRoll,1) + "},";
      if (refPointCount < 300) {
        refPoints[refPointCount].lP = lPitch;
        refPoints[refPointCount].lR = lRoll;
        refPoints[refPointCount].rP = rPitch;
        refPoints[refPointCount].rR = rRoll;
        refPointCount++;
      }
    }
    // Student recording: capture + time-based comparison with coach reference
    static unsigned long lastStudentSave = 0;
    if (studentRecording && now - lastStudentSave >= 200) {
      lastStudentSave = now;
      unsigned long t = now - studentStart;
      studentData += "{\"t\":" + String(t) + ",\"lP\":" + String(lPitch,1) + ",\"lR\":" + String(lRoll,1) + ",\"rP\":" + String(rPitch,1) + ",\"rR\":" + String(rRoll,1) + "},";
      if (hasReference && refPointCount > 0) {
        int idx = (int)(t / 200);
        if (idx >= refPointCount) idx = refPointCount - 1;
        devLPitch = fabs(lPitch - refPoints[idx].lP);
        devLRoll = fabs(lRoll - refPoints[idx].lR);
        devRPitch = fabs(rPitch - refPoints[idx].rP);
        devRRoll = fabs(rRoll - refPoints[idx].rR);
        // Motor feedback per foot based on deviation threshold
        if ((devLPitch > devThreshold || devLRoll > devThreshold) && motorL == 0)
          buzzMotor(motorL, motorLEnd, MOTOR_L_CH, 1);
        if ((devRPitch > devThreshold || devRRoll > devThreshold) && motorR == 0)
          buzzMotor(motorR, motorREnd, MOTOR_R_CH, 1);
      }
    }
  }
  if (now - lastMotor10 >= 10) {
    lastMotor10 = now;
    updateMotor(motorL, motorLEnd, MOTOR_L_CH);
    updateMotor(motorR, motorREnd, MOTOR_R_CH);
  }
}
