#include <Arduino.h>

// ================================================================
// 1. CẤU HÌNH CHÂN PHẦN CỨNG (Theo file config.h của bạn)
// ================================================================
// TB6612FNG
#define PWMA_PIN 39
#define AIN2_PIN 40
#define AIN1_PIN 41
#define BIN1_PIN 42
#define BIN2_PIN 2
#define PWMB_PIN 1

// Cảm biến QTR-5RC (Từ Trái -> Phải)
const uint8_t SENSOR_PINS[5] = {4, 5, 6, 7, 8};
#define QTR_TIMEOUT_US 1100

// Nút nhấn & LED báo trạng thái trên ESP32-S3
#define BTN_MODE_PIN 14
volatile int g_obstacleCm = 18; // mutable copy for remote tuning (Core 0 <-> Core 1)
volatile int g_obsTurnPwm   = 155;
volatile int g_obsTurn90LMs = 320;
volatile int g_obsTurn90RMs = 300;
volatile int g_obsDrivePwm  = 150;
volatile int g_obsOutMs     = 320;
volatile int g_obsPassMs    = 500;
volatile int g_uCreepMs     = 80;
volatile int g_uSpinSpeed   = 135;
volatile int g_uAlignMs     = 30;
volatile int g_juncCreepMs  = 180;
volatile int g_obsRetMaxMs  = 2000;
volatile int g_obsCrossMs   = 0;     // 0 = tự tính 33000/DrivePWM
volatile int g_juncTurnSpd  = 130;
volatile int g_juncTurnMinMs= 200;
volatile int g_juncTurnMaxMs= 750;
volatile int g_juncCooldownMs = 350;
volatile int g_gapStraightMs = 130;
volatile int g_obsOutPwm     = 150;
volatile int g_obsPassPwm    = 150;
volatile int g_obsRetPwm     = 150;
volatile int g_obsTurnParMs  = 0;
volatile int g_obsTurnInMs   = 0;
volatile int g_obsAlignMaxMs = 0;
char g_obsRoute[24] = "A";
uint8_t g_obsAvoidIdx = 0;
volatile int g_manPwmL = 0;
volatile int g_manPwmR = 0;
volatile uint32_t g_manUntil = 0;
volatile bool g_manualCalActive = false;
volatile bool g_nvsSavePending = false;
volatile bool g_calSavePending = false;
#define WALL_SPEED      105
#define RGB_PIN 48 // Đổi thành 38 nếu board của bạn dùng LED ở chân 38

// ================================================================
// 2. CẤU HÌNH TỐC ĐỘ & THÔNG SỐ PID
// ================================================================
// Tinh chỉnh chiều quay & thứ tự cảm biến (Đổi true/false nếu xe chạy ngược)
bool INVERT_MOTOR_A = false;
bool INVERT_MOTOR_B = true;
bool SWAP_MOTORS = true;     // Đổi kênh Trái <-> Phải nếu đấu chéo dây
bool REVERSE_SENSORS = true; // Đảo thứ tự mắt 1..5 <-> 5..1

// Tốc độ (Thang PWM 0 - 255)
volatile int BASE_SPEED = 165; // Tốc độ chạy thẳng cơ bản (Core 0 <-> Core 1)
int MAX_SPEED = 255;  // Tốc độ tối đa cho bánh ngoài khi cua
int TURN_SPEED = 160; // Tốc độ xoay tìm line khi bị mất dấu hoàn toàn

// Hệ số PID (Cần tinh chỉnh thực tế theo độ nặng khung xe & điện áp pin)
volatile float Kp = 0.130; // Độ nhạy bẻ lái theo mức độ lệch (Core 0 <-> Core 1)
volatile float Kd = 0.800; // Lực hãm chống văng đuôi khi vào cua gắt (Core 0 <-> Core 1)
volatile float Ki = 0.000; // Thường để 0 với xe dò line tốc độ trung bình (Core 0 <-> Core 1)

// Ngưỡng nhận diện vạch đen (0 - 1000 sau hiệu chuẩn)
volatile uint16_t LINE_THRESHOLD = 300; // mutable for remote tuning (Core 0 <-> Core 1)
volatile bool LINE_IS_BLACK = true; // true: vạch đen nền trắng | false: vạch trắng nền đen

// ================================================================
// 3. BIẾN TOÀN CỤC
// ================================================================
uint16_t sensorMin[5] = {1100, 1100, 1100, 1100, 1100};
uint16_t sensorMax[5] = {0, 0, 0, 0, 0};
uint16_t sensorValues[5];
extern float speedScale;
extern uint32_t noAvoidUntil;
uint8_t g_obsHits = 0;

float lastError = 0;
float integral = 0;
int lastLineDirection = 0; // -1: lệch trái lần cuối, 1: lệch phải lần cuối
bool wasLost = false;

// ================================================================
// Shared telemetry & state (defined in include/shared_data.h)
// ================================================================
#include "shared_data.h"
#include "event_logger.h"
#include "wifi_debug.h"
#include <Preferences.h>

// Last PWM values captured from followLine() for telemetry (observation only, no logic change)
int g_lastPwmL = 0;
int g_lastPwmR = 0;
float g_lastDistCm = 999.0f;

volatile RobotState currentState = ROBOT_CALIBRATING; // khởi đầu từ hiệu chuẩn

// ================================================================
// NVS / Preferences (remote parameter persistence)
// ================================================================
Preferences g_prefs;

static const char* kPrefsNamespace = "linebot";
static const char* kKeyKp = "kp";
static const char* kKeyKi = "ki";
static const char* kKeyKd = "kd";
static const char* kKeyBaseSpeed = "basespeed";
static const char* kKeyObstacleCm = "obstaclecm";
static const char* kKeyLineThreshold = "linethreshold";

// Load tunable parameters from NVS (call once in setup)
static const char* kKeyCalOk = "cal_ok";
bool g_hasSavedCal = false;
uint32_t g_btnIgnoreUntil = 0;
uint32_t g_recoverSlowUntil = 0;

void nvsSaveCalibration() {
  Preferences prefs;
  if (!prefs.begin(kPrefsNamespace, false)) {
    Serial.println("[NVS] LOI mo namespace de luu hieu chuan");
    return;
  }
  char kMin[10], kMax[10];
  for (int i = 0; i < 5; i++) {
    snprintf(kMin, sizeof(kMin), "cmin%d", i);
    snprintf(kMax, sizeof(kMax), "cmax%d", i);
    prefs.putUShort(kMin, sensorMin[i]);
    prefs.putUShort(kMax, sensorMax[i]);
  }
  prefs.putBool(kKeyCalOk, true);
  prefs.end();
  g_hasSavedCal = true;
  Serial.println("[NVS] Da luu du lieu hieu chuan QTR-5RC");
}

void setRouteCStr(const char* str);
void setObsRouteCStr(const char* str);

void nvsLoadParams() {
  Preferences prefs;
  if (!prefs.begin(kPrefsNamespace, true)) {
    Serial.println("[NVS] Chua co du lieu da luu, dung mac dinh");
    return;
  }
  Kp   = prefs.getFloat(kKeyKp, Kp);
  Ki   = prefs.getFloat(kKeyKi, Ki);
  Kd   = prefs.getFloat(kKeyKd, Kd);
  BASE_SPEED = prefs.getInt(kKeyBaseSpeed, BASE_SPEED);
  g_obstacleCm = prefs.getInt(kKeyObstacleCm, g_obstacleCm);
  LINE_THRESHOLD = prefs.getUShort(kKeyLineThreshold, LINE_THRESHOLD);
  g_obsTurnPwm   = prefs.getInt("ob_tpwm", g_obsTurnPwm);
  g_obsTurn90LMs = prefs.getInt("ob_t90l", g_obsTurn90LMs);
  g_obsTurn90RMs = prefs.getInt("ob_t90r", g_obsTurn90RMs);
  g_obsDrivePwm  = prefs.getInt("ob_dpwm", g_obsDrivePwm);
  g_obsOutMs     = prefs.getInt("ob_out",  g_obsOutMs);
  g_obsPassMs    = prefs.getInt("ob_pass", g_obsPassMs);
  g_uCreepMs     = prefs.getInt("u_creep", g_uCreepMs);
  g_uSpinSpeed   = prefs.getInt("u_spin",  g_uSpinSpeed);
  g_uAlignMs     = prefs.getInt("u_align", g_uAlignMs);
  g_juncCreepMs  = prefs.getInt("j_creep", g_juncCreepMs);
  LINE_IS_BLACK  = prefs.getBool("line_blk", LINE_IS_BLACK);
  g_obsRetMaxMs  = prefs.getInt("ob_ret",  g_obsRetMaxMs);
  g_obsCrossMs   = prefs.getInt("ob_crs",  g_obsCrossMs);
  g_juncTurnSpd  = prefs.getInt("j_tspd",  g_juncTurnSpd);
  g_juncTurnMinMs= prefs.getInt("j_tmin",  g_juncTurnMinMs);
  g_juncTurnMaxMs= prefs.getInt("j_tmax",  g_juncTurnMaxMs);
  g_juncCooldownMs = prefs.getInt("j_cd",  g_juncCooldownMs);
  g_gapStraightMs = prefs.getInt("g_str",  g_gapStraightMs);
  g_obsOutPwm    = prefs.getInt("ob_opwm", g_obsOutPwm);
  g_obsPassPwm   = prefs.getInt("ob_ppwm", g_obsPassPwm);
  g_obsRetPwm    = prefs.getInt("ob_rpwm", g_obsRetPwm);
  g_obsTurnParMs = prefs.getInt("ob_tpar", g_obsTurnParMs);
  g_obsTurnInMs  = prefs.getInt("ob_tin",  g_obsTurnInMs);
  g_obsAlignMaxMs= prefs.getInt("ob_amax", g_obsAlignMaxMs);
  char rBuf[40] = {0};
  if (prefs.getString("route", rBuf, sizeof(rBuf)) > 0) setRouteCStr(rBuf);
  char oBuf[24] = {0};
  if (prefs.getString("obs_rt", oBuf, sizeof(oBuf)) > 0) setObsRouteCStr(oBuf);

  if (prefs.getBool(kKeyCalOk, false)) {
    bool valid = true;
    char kMin[10], kMax[10];
    for (int i = 0; i < 5; i++) {
      snprintf(kMin, sizeof(kMin), "cmin%d", i);
      snprintf(kMax, sizeof(kMax), "cmax%d", i);
      uint16_t mn = prefs.getUShort(kMin, QTR_TIMEOUT_US);
      uint16_t mx = prefs.getUShort(kMax, 0);
      if (mx > QTR_TIMEOUT_US) mx = QTR_TIMEOUT_US;
      if (mx <= mn) valid = false;
      sensorMin[i] = mn;
      sensorMax[i] = mx;
    }
    g_hasSavedCal = valid;
  }
  prefs.end();
  Serial.println("[NVS] Da nap thong so tu NVS");
}

void setMotors(int leftSpeed, int rightSpeed);

// Kiem tra nut dung khan cap (GPIO 14 = LOW >= 20ms) khi xe dang chay
bool emergencyStopPressed() {
  if (currentState == ROBOT_STANDBY || currentState == ROBOT_CALIBRATING) return false;
  if (millis() < g_btnIgnoreUntil) return false;
  if (digitalRead(BTN_MODE_PIN) == LOW) {
    delay(20);
    if (digitalRead(BTN_MODE_PIN) == LOW) {
      setMotors(0, 0);
      neopixelWrite(RGB_PIN, 40, 30, 0);
      Serial.println(">>> DUNG KHAN CAP (GPIO 14) -> STANDBY");
      while (digitalRead(BTN_MODE_PIN) == LOW) delay(10);
      delay(150);
      g_btnIgnoreUntil = millis() + 300;
      currentState = ROBOT_STANDBY;
      return true;
    }
  }
  return false;
}

// Save tunable parameters to NVS
void getRouteCStr(char* out, size_t maxLen);
void getObsRouteCStr(char* out, size_t maxLen);

void nvsSaveParams() {
  Preferences prefs;
  if (!prefs.begin(kPrefsNamespace, false)) {
    Serial.println("[NVS] LOI mo namespace de luu thong so");
    return;
  }
  prefs.putFloat(kKeyKp, Kp);
  prefs.putFloat(kKeyKi, Ki);
  prefs.putFloat(kKeyKd, Kd);
  prefs.putInt(kKeyBaseSpeed, BASE_SPEED);
  prefs.putInt(kKeyObstacleCm, g_obstacleCm);
  prefs.putUShort(kKeyLineThreshold, LINE_THRESHOLD);
  prefs.putInt("ob_tpwm", g_obsTurnPwm);
  prefs.putInt("ob_t90l", g_obsTurn90LMs);
  prefs.putInt("ob_t90r", g_obsTurn90RMs);
  prefs.putInt("ob_dpwm", g_obsDrivePwm);
  prefs.putInt("ob_out",  g_obsOutMs);
  prefs.putInt("ob_pass", g_obsPassMs);
  prefs.putInt("u_creep", g_uCreepMs);
  prefs.putInt("u_spin",  g_uSpinSpeed);
  prefs.putInt("u_align", g_uAlignMs);
  prefs.putInt("j_creep", g_juncCreepMs);
  prefs.putBool("line_blk", LINE_IS_BLACK);
  prefs.putInt("ob_ret",  g_obsRetMaxMs);
  prefs.putInt("ob_crs",  g_obsCrossMs);
  prefs.putInt("j_tspd",  g_juncTurnSpd);
  prefs.putInt("j_tmin",  g_juncTurnMinMs);
  prefs.putInt("j_tmax",  g_juncTurnMaxMs);
  prefs.putInt("j_cd",    g_juncCooldownMs);
  prefs.putInt("g_str",   g_gapStraightMs);
  prefs.putInt("ob_opwm", g_obsOutPwm);
  prefs.putInt("ob_ppwm", g_obsPassPwm);
  prefs.putInt("ob_rpwm", g_obsRetPwm);
  prefs.putInt("ob_tpar", g_obsTurnParMs);
  prefs.putInt("ob_tin",  g_obsTurnInMs);
  prefs.putInt("ob_amax", g_obsAlignMaxMs);
  char routeBuf[40];
  getRouteCStr(routeBuf, sizeof(routeBuf));
  prefs.putString("route", routeBuf);
  char obsBuf[24];
  getObsRouteCStr(obsBuf, sizeof(obsBuf));
  prefs.putString("obs_rt", obsBuf);
  prefs.end();
  Serial.println("[NVS] Da luu toan bo thong so + route vao NVS");
}

void requestNvsSave() { g_nvsSavePending = true; }
void requestCalSave() { g_calSavePending = true; }
void processPendingNvsSave() {
  if (g_nvsSavePending) {
    g_nvsSavePending = false;
    nvsSaveParams();
  }
  if (g_calSavePending) {
    g_calSavePending = false;
    nvsSaveCalibration();
  }
}

// Recalculate any derived parameters after tuning (placeholder — existing values used directly)
void recalcDerivedParams() {
  // All derived values (speedScale, correction, etc.) are computed live
  // in followLine() from the current Kp/Ki/Kd/BASE_SPEED. No precomputed
  // derived state exists; this function is called after Apply/Save for
  // future extensibility.
}

// ================================================================
// Remote state-change mechanism (Core 0 -> Core 1, thread-safe)
// ================================================================
portMUX_TYPE g_stateMux = portMUX_INITIALIZER_UNLOCKED;
static RobotState g_pendingState = ROBOT_LINE_FOLLOW; // sentinel: no pending change
static bool g_stateChangePending = false;

void routeStart();   // định nghĩa trong junction_route.h

// Called from Core 0 (web UI) to request a state change
void requestStateChange(RobotState newState) {
  portENTER_CRITICAL(&g_stateMux);
  g_pendingState = newState;
  g_stateChangePending = true;
  portEXIT_CRITICAL(&g_stateMux);
}

// Called from Core 1 (start of loop) to apply pending state change
// Updates currentState + RGB LED synchronously
void applyPendingStateChange() {
  bool changed = false;
  RobotState nextState = ROBOT_STANDBY;
  portENTER_CRITICAL(&g_stateMux);
  if (g_stateChangePending) {
    nextState = g_pendingState;
    g_stateChangePending = false;
    changed = true;
  }
  portEXIT_CRITICAL(&g_stateMux);

  if (!changed) return;

  if (nextState == ROBOT_LINE_FOLLOW && currentState != ROBOT_LINE_FOLLOW &&
      currentState != ROBOT_OBSTACLE_AVOID) {
    lastLineDirection = 0;
    lastError = 0;
    integral = 0;
    wasLost = false;
    speedScale = 1.0f;
    g_obsHits = 0;
    g_recoverSlowUntil = 0;
    noAvoidUntil = 0;
    g_obsAvoidIdx = 0;
    routeStart();   // bắt đầu lượt chạy mới
  }
  if (nextState != ROBOT_MANUAL) {
    setMotors(0, 0);
    g_manUntil = 0; g_manPwmL = 0; g_manPwmR = 0;
  }
  currentState = nextState;
  switch (currentState) {
    case ROBOT_STANDBY:        neopixelWrite(RGB_PIN, 40, 30, 0); break;
    case ROBOT_CALIBRATING:    neopixelWrite(RGB_PIN, 0, 0, 40); break;
    case ROBOT_LINE_FOLLOW:    neopixelWrite(RGB_PIN, 0, 40, 0); break;
    case ROBOT_OBSTACLE_AVOID: neopixelWrite(RGB_PIN, 40, 0, 40); break;
    case ROBOT_MANUAL:         neopixelWrite(RGB_PIN, 0, 40, 40); break;
  }
}

// ================================================================
// 4. HÀM ĐỌC & HIỆU CHUẨN CẢM BIẾN QTR-5RC
// ================================================================
void readRawSensors(uint16_t *raw) {
  for (uint8_t i = 0; i < 5; i++) {
    raw[i] = QTR_TIMEOUT_US;
    pinMode(SENSOR_PINS[i], OUTPUT);
    digitalWrite(SENSOR_PINS[i], HIGH); // Nạp đầy tụ trên cảm biến
  }
  delayMicroseconds(12); // Chờ nạp đủ 10-12us

  // Chuyển sang INPUT để đo thời gian xả tụ
  for (uint8_t i = 0; i < 5; i++) {
    pinMode(SENSOR_PINS[i], INPUT);
  }

  uint32_t startTime = micros();
  while (micros() - startTime < QTR_TIMEOUT_US) {
    uint16_t elapsed = micros() - startTime;
    bool allDone = true;
    for (uint8_t i = 0; i < 5; i++) {
      if (raw[i] == QTR_TIMEOUT_US) {
        if (digitalRead(SENSOR_PINS[i]) == LOW) {
          raw[i] = elapsed;
        } else {
          allDone = false;
        }
      }
    }
    if (allDone) break;
  }
}

// Quét qua lại vạch đen để ghi nhận mức trắng nhất và đen nhất
void calibrateSensors() {
  uint16_t raw[5];
  for (int step = 0; step < 250; step++) { // Chạy khoảng 3-4 giây
    readRawSensors(raw);
    for (uint8_t i = 0; i < 5; i++) {
      if (raw[i] < sensorMin[i]) sensorMin[i] = raw[i];
      if (raw[i] > sensorMax[i]) sensorMax[i] = raw[i];
    }
    delay(10);
  }
}

// Đọc giá trị đã chuẩn hóa về thang 0 (nền) -> 1000 (vạch line)
// Trả về vị trí từ -2000 (trái ngoài cùng) đến +2000 (phải ngoài cùng)
int readLinePosition(bool &hasLine) {
  uint16_t raw[5];
  readRawSensors(raw);

  long weightedSum = 0;
  long sum = 0;
  hasLine = false;

  for (uint8_t i = 0; i < 5; i++) {
    uint8_t idx = REVERSE_SENSORS ? (4 - i) : i;
    uint16_t val = raw[idx];

    // Ánh xạ về thang 0..1000
    long norm = 0;
    if (sensorMax[idx] > sensorMin[idx]) {
      norm = map(val, sensorMin[idx], sensorMax[idx], 0, 1000);
      norm = constrain(norm, 0, 1000);
    }

    if (!LINE_IS_BLACK) norm = 1000 - norm;

    // --- Lọc trung vị 5 mẫu (median-of-5) chống gai nhiễu 1-2 chu kỳ ---
    static uint16_t medBuf[5][5] = {{0}};
    static uint8_t  medIdx[5]    = {0};
    static bool     medInit[5]   = {false};
    if (!medInit[i]) {
      for (uint8_t k = 0; k < 5; k++) medBuf[i][k] = (uint16_t)norm;
      medInit[i] = true;
    } else {
      medBuf[i][medIdx[i]] = (uint16_t)norm;
      medIdx[i] = (medIdx[i] + 1) % 5;
    }
    uint16_t tmp[5];
    for (uint8_t k = 0; k < 5; k++) tmp[k] = medBuf[i][k];
    for (uint8_t a = 0; a < 4; a++) {
      for (uint8_t b = a + 1; b < 5; b++) {
        if (tmp[b] < tmp[a]) { uint16_t t = tmp[a]; tmp[a] = tmp[b]; tmp[b] = t; }
      }
    }
    norm = tmp[2];
    // ------------------------------------------------------------------

    sensorValues[i] = norm;

    if (norm > LINE_THRESHOLD) {
      hasLine = true;
    }

    // Lọc nhiễu nền (nâng lên 220 theo mức nền trắng thực tế của sân)
    if (norm > 220) {
      // Trọng số các mắt từ trái sang phải: -2000, -1000, 0, +1000, +2000
      int weight = (i - 2) * 1000;
      weightedSum += (long)norm * weight;
      sum += norm;
    }
  }

  if (!hasLine || sum == 0) {
    return (lastLineDirection < 0) ? -2000 : 2000;
  }

  int pos = weightedSum / sum;
  if (pos < -300) lastLineDirection = -1;
  else if (pos > 300) lastLineDirection = 1;

  return pos;
}

// ================================================================
// 5. ĐIỀU KHIỂN ĐỘNG CƠ TB6612FNG
// ================================================================
void setSingleMotor(uint8_t in1, uint8_t in2, uint8_t pwmPin, int speed, bool invert) {
  if (invert) speed = -speed;
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, speed);
  } else if (speed < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, -speed);
  } else {
    // Phanh chủ động (Short Brake) giúp xe dừng dứt khoát khi cua
    digitalWrite(in1, HIGH);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, 0);
  }
}

void setMotors(int leftSpeed, int rightSpeed) {
  if (SWAP_MOTORS) {
    setSingleMotor(AIN1_PIN, AIN2_PIN, PWMA_PIN, rightSpeed, INVERT_MOTOR_A);
    setSingleMotor(BIN1_PIN, BIN2_PIN, PWMB_PIN, leftSpeed, INVERT_MOTOR_B); 
  } else {
    setSingleMotor(AIN1_PIN, AIN2_PIN, PWMA_PIN, leftSpeed, INVERT_MOTOR_A);
    setSingleMotor(BIN1_PIN, BIN2_PIN, PWMB_PIN, rightSpeed, INVERT_MOTOR_B);
  }
}
#include "obstacle_avoid.h"
#include "junction_route.h"   // ngã rẽ + lộ trình + khôi phục mất line

void getRouteCStr(char* out, size_t maxLen) {
  if (!out || maxLen == 0) return;
  size_t n = (routeLen < maxLen - 1) ? routeLen : (maxLen - 1);
  for (size_t i = 0; i < n; i++) {
    switch (route[i]) {
      case J_STRAIGHT: out[i] = 'S'; break;
      case J_LEFT:     out[i] = 'L'; break;
      case J_RIGHT:    out[i] = 'R'; break;
      case J_STOP:     out[i] = 'X'; break;
      default:         out[i] = '?'; break;
    }
  }
  out[n] = '\0';
}

void setRouteCStr(const char* str) {
  if (str) loadRoute(str);
}

void getObsRouteCStr(char* out, size_t maxLen) {
  if (!out || maxLen == 0) return;
  strncpy(out, g_obsRoute, maxLen - 1);
  out[maxLen - 1] = '\0';
}

void setObsRouteCStr(const char* str) {
  if (!str) return;
  size_t j = 0;
  for (size_t i = 0; str[i] && j < sizeof(g_obsRoute) - 1; i++) {
    char c = toupper((unsigned char)str[i]);
    if (c == 'A' || c == 'L' || c == 'R' || c == 'N') g_obsRoute[j++] = c;
  }
  if (j == 0) g_obsRoute[j++] = 'A';
  g_obsRoute[j] = '\0';
  g_obsAvoidIdx = 0;
}

static void fillTelemetrySnap(TelemetrySnapshot& snap, uint32_t ts, int32_t pL, int32_t pR, float distCm) {
  snap.timestampMs = ts;
  for (int i = 0; i < 5; i++) snap.sensors[i] = sensorValues[i];
  snap.error = (int32_t)lastError;
  snap.pwmL = pL;
  snap.pwmR = pR;
  snap.distanceCm = distCm;
  snap.currentState = currentState;
  snap.sideL = readSide(false);
  snap.sideR = readSide(true);
  snap.juncCount = juncCount;
  snap.routeIdx = routeIdx;
  snap.routeLen = routeLen;
  snap.obsHits = g_obsHits;
  snap.speedScale = speedScale;
}

// ================================================================
// 6. CHƯƠNG TRÌNH CHÍNH
// ================================================================
void setup() {

  Serial.begin(115200);

  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);
  pinMode(PWMA_PIN, OUTPUT);
  pinMode(BIN1_PIN, OUTPUT);
  pinMode(BIN2_PIN, OUTPUT);
  pinMode(PWMB_PIN, OUTPUT);

  pinMode(BTN_MODE_PIN, INPUT_PULLUP);
  analogWriteFrequency(PWMA_PIN, 20000);
  analogWriteFrequency(PWMB_PIN, 20000);
  obstacleInit();
  sideInit();
  userStopCheck = emergencyStopPressed;                      // mắt dò line bên trái/phải (GPIO 9, 10)
  setMotors(0, 0);

  // --- Tải thông số & dữ liệu hiệu chuẩn từ NVS ---
  nvsLoadParams();
  if (g_hasSavedCal) {
    Serial.println("[NVS] Da nap hieu chuan cu -> vao thang STANDBY");
    currentState = ROBOT_STANDBY;
  } else {
    currentState = ROBOT_CALIBRATING;
  }

  // --- Khởi động Event Logger (Core 0 flash writer + LittleFS) ---
  eventLoggerInit();

  // --- Khởi động WiFi AP & Web Dashboard (Core 0) ---
  wifi_debugInit();
}
void followLine() {
  bool hasLine = false;
  int position = readLinePosition(hasLine);

  // Xe văng hẳn khỏi line ở góc cua gắt
  if (!hasLine) {
    integral = 0;
    if (!wasLost) {
      neopixelWrite(RGB_PIN, 40, 0, 0);
      wasLost = true;
      if (recoverLine()) {                   // vượt đoạn đứt / quét tìm line, chọn hướng theo mắt bên
        position = readLinePosition(hasLine);
        lastError = position;                // tránh cú giật D khi tìm lại được line
      }
      if (currentState == ROBOT_STANDBY) return;   // đã dừng vì mất line quá lâu
    }
  }
  if (!hasLine) {
    int spinSpd = (TURN_SPEED > 150) ? 150 : TURN_SPEED;
    lastError = (lastLineDirection < 0) ? -2000 : 2000;
    if (lastLineDirection < 0) {
      setMotors(-spinSpd, spinSpd);
    } else {
      setMotors(spinSpd, -spinSpd);
    }
    return;
  }

  if (wasLost) { neopixelWrite(RGB_PIN, 0, 40, 0); wasLost = false; lastError = (float)position; g_recoverSlowUntil = millis() + 350; }

  // PID (mục tiêu position = 0)
  float error = (float)position;
  integral += error;
  integral = constrain(integral, -5000, 5000);
  float derivative = constrain(error - lastError, -250.0f, 250.0f); // chống cú giật D đánh lái ngược chiều
  lastError = error;

  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);

  int dynamicBase = BASE_SPEED - (abs(position) / 5);
  dynamicBase = constrain(dynamicBase, 35, BASE_SPEED);
  if (millis() < g_recoverSlowUntil) {
    if (dynamicBase > 90) dynamicBase = 90;
    correction *= 0.65f; // giảm bớt lực bẻ lái để hết lắc sau khi vừa bắt lại line
  }
  dynamicBase = (int)(dynamicBase * speedScale);

  int leftSpeed = dynamicBase + (int)correction;
  int rightSpeed = dynamicBase - (int)correction;

  int over = max(leftSpeed, rightSpeed) - MAX_SPEED;
  if (over > 0) { leftSpeed -= over; rightSpeed -= over; }
  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  // Capture PWM for telemetry (observation only, no logic change)
  g_lastPwmL = leftSpeed;
  g_lastPwmR = rightSpeed;

  setMotors(leftSpeed, rightSpeed);
}

// ================================================================
// State Machine Handlers (Core 1 — 100% original logic preserved)
// ================================================================

void handleCalibrate() {
  // LED XANH DƯƠNG: hiệu chuẩn cảm biến và lưu NVS
  neopixelWrite(RGB_PIN, 0, 0, 40);
  for (int i = 0; i < 5; i++) { sensorMin[i] = QTR_TIMEOUT_US; sensorMax[i] = 0; }
  Serial.println("Dang hieu chuan QTR-5RC... Hay dua cam bien quet qua vach den!");
  calibrateSensors();
  nvsSaveCalibration();

  // Gửi telemetry sau khi hiệu chuẩn xong (cảm biến đã có giá trị)
  TelemetrySnapshot snap;
  g_lastDistCm = readDistanceCm(5800);
  fillTelemetrySnap(snap, millis(), 0, 0, g_lastDistCm);
  telemetryWriteSnapshot(snap);
  eventLoggerObserve(snap);
  wifi_debugBroadcast(snap);

  currentState = ROBOT_STANDBY;
}

void handleStandby() {
  // LED VÀNG: chờ nhấn nút GPIO 14 (giữ nguyên logic từ setup gốc)
  neopixelWrite(RGB_PIN, 40, 30, 0);
  Serial.println("Hieu chuan xong! Nhan nut (GPIO 14) de bat dau chay.");

  static uint32_t lastTelemetryMs = 0;
  static bool standbyMsgPrinted = false;

  // In thông báo chỉ 1 lần (tránh spam Serial)
  if (!standbyMsgPrinted) {
    standbyMsgPrinted = true;
  }

  // Vòng chờ không chặn: đọc cảm biến + cập nhật telemetry ~20Hz trong khi chờ nút
  while (true) {
    processPendingNvsSave();
    applyPendingStateChange();
  emergencyStopPressed();
    if (currentState != ROBOT_STANDBY) {
      standbyMsgPrinted = false;
      return;
    }
    if (millis() >= g_btnIgnoreUntil && digitalRead(BTN_MODE_PIN) == LOW) {
      delay(25); // chống dội
      if (digitalRead(BTN_MODE_PIN) == LOW) {
        uint32_t pressStart = millis();
        bool longPress = false;
        while (digitalRead(BTN_MODE_PIN) == LOW) {
          if (!longPress && millis() - pressStart >= 1200) {
            longPress = true;
            neopixelWrite(RGB_PIN, 0, 0, 40); // báo LED xanh dương: vào hiệu chuẩn lại
          }
          delay(10);
        }
        if (longPress) {
          standbyMsgPrinted = false;
          currentState = ROBOT_CALIBRATING;
          return;
        }
        break; // nhấn ngắn -> bắt đầu chạy
      }
    }
    uint32_t now = millis();
    if (now - lastTelemetryMs >= 50) {          // ~20 Hz
      lastTelemetryMs = now;
      setMotors(0, 0);

      bool hasLine = false;
      readLinePosition(hasLine);
      float d = readDistanceCm(5800);

      TelemetrySnapshot snap;
      g_lastDistCm = d;
      fillTelemetrySnap(snap, now, 0, 0, d);
      telemetryWriteSnapshot(snap);
      eventLoggerObserve(snap);
      wifi_debugBroadcast(snap);
    }
    delay(10);
  }
  delay(250); // Kịp rút tay ra trước khi chạy
  g_btnIgnoreUntil = millis() + 400; // tránh dội phím khi nhả nút gây dừng khẩn cấp ngay

  // LED XANH LÁ: bắt đầu bám line
  neopixelWrite(RGB_PIN, 0, 40, 0);
  lastLineDirection = 0;
  lastError = 0;
  integral = 0;
  wasLost = false;
  speedScale = 1.0f;
  g_obsHits = 0;
      g_recoverSlowUntil = 0;
  noAvoidUntil = 0;
  g_obsAvoidIdx = 0;
  routeStart();                              // reset route/đếm ngã rẽ/đồng hồ chạy
  currentState = ROBOT_LINE_FOLLOW;
  standbyMsgPrinted = false; // reset cho lần sau nếu quay lại STANDBY
}

void handleLineFollow() {
  if (obstacleCheck()) return;

  if (runStopCheck()) return;                           // điều kiện dừng tùy chỉnh
  if (junctionDetect()) { handleJunction(); if (lastLineDirection != 0) g_recoverSlowUntil = millis() + 400; return; }   // ngã rẽ / góc cua gắt (blocking như né vật cản)

  followLine();
  if (!wasLost) errHistPush(lastError);
}

void handleObstacleAvoid() {
  avoidObstacle();
  if (currentState == ROBOT_OBSTACLE_AVOID) {
    currentState = ROBOT_LINE_FOLLOW;
  }
}

void handleManual() {
  if (emergencyStopPressed()) {
    setMotors(0, 0);
    return;
  }
  if (millis() < g_manUntil) {
    setMotors(g_manPwmL, g_manPwmR);
    g_lastPwmL = g_manPwmL; g_lastPwmR = g_manPwmR;
  } else {
    setMotors(0, 0);
    g_lastPwmL = 0; g_lastPwmR = 0;
  }
  if (g_manualCalActive) {
    uint16_t raw[5];
    readRawSensors(raw);
    for (uint8_t i = 0; i < 5; i++) {
      if (raw[i] < sensorMin[i]) sensorMin[i] = raw[i];
      if (raw[i] > sensorMax[i]) sensorMax[i] = raw[i];
    }
  }
  bool h = false;
  readLinePosition(h);
  delay(10);
}

// ================================================================
// 7. VÒNG LẬP CHÍNH (State Machine, Core 1)
// ================================================================
void loop() {
  // Apply any pending state change requested from Core 0 (web UI)
  processPendingNvsSave();
  applyPendingStateChange();

  switch (currentState) {
    case ROBOT_MANUAL:
      handleManual();
      break;
    case ROBOT_CALIBRATING:
      handleCalibrate();
      break;
    case ROBOT_STANDBY:
      handleStandby();
      break;
    case ROBOT_LINE_FOLLOW:
      handleLineFollow();
      break;
    case ROBOT_OBSTACLE_AVOID:
      handleObstacleAvoid();
      break;
  }

  // --- Non-intrusive observer (end of Core 1 control cycle) ---
  // Reads telemetry, detects maneuvers, pushes to RAM ring buffer.
  // Does NOT mutate any control variables.
  TelemetrySnapshot snap;
  fillTelemetrySnap(snap, millis(), g_lastPwmL, g_lastPwmR, g_lastDistCm);
  telemetryWriteSnapshot(snap);
  eventLoggerObserve(snap);
  wifi_debugBroadcast(snap);
}