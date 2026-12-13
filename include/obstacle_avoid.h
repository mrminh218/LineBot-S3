#pragma once
#include <Arduino.h>

// ================================================================
// NÉ VẬT CẢN (dung hợp vào State Machine + Web UI tuning)
// ================================================================

// ---------------- Chân & thông số ----------------
#define SERVO_PIN       13
#define TRIG_PIN        18
#define ECHO_PIN        17
#ifndef RGB_PIN
#define RGB_PIN         48   // đổi thành 38 nếu board dùng LED ở chân 38
#endif

#define SERVO_CENTER    90
#define SERVO_LEFT      150  // nếu servo gắn ngược thì đổi 2 số này cho nhau
#define SERVO_RIGHT     20

#define OBSTACLE_CM     18   // giá trị mặc định ban đầu cho g_obstacleCm

// Thông số né vật cản vuông góc (chữ nhật) — dễ tinh chỉnh góc 90 độ & quãng đường
#define OBS_TURN_PWM      155   // tốc độ xoay tại chỗ (0-255)
#define OBS_TURN90_L_MS   320   // thời gian xoay 90 độ sang TRÁI (tăng nếu thiếu góc, giảm nếu lố)
#define OBS_TURN90_R_MS   320   // thời gian xoay 90 độ sang PHẢI (tăng nếu thiếu góc, giảm nếu lố)
#define OBS_DRIVE_PWM     150   // tốc độ chạy thẳng các đoạn né vật cản
#define OBS_OUT_MS        450   // thời gian chạy thẳng ra khỏi line (độ rộng né)
#define OBS_PASS_MS       850   // thời gian chạy thẳng song song vật cản (chiều dài né)
#define OBS_RETURN_MAX_MS 2000  // thời gian tối đa chạy thẳng quay về tìm lại line

// ---------------- Phụ thuộc từ file chính ----------------
void setMotors(int leftSpeed, int rightSpeed);
int  readLinePosition(bool &hasLine);

extern int   TURN_SPEED;
extern float lastError;
extern float integral;
extern int   lastLineDirection;
extern bool  wasLost;
extern volatile int g_obstacleCm;
extern volatile int g_obsTurnPwm;
extern volatile int g_obsTurn90LMs;
extern volatile int g_obsTurn90RMs;
extern volatile int g_obsDrivePwm;
extern volatile int g_obsOutMs;
extern volatile int g_obsPassMs;
extern volatile int g_obsRetMaxMs;
extern volatile int g_obsCrossMs;
extern volatile int g_obsOutPwm;
extern volatile int g_obsPassPwm;
extern volatile int g_obsRetPwm;
extern volatile int g_obsTurnParMs;
extern volatile int g_obsTurnInMs;
extern volatile int g_obsAlignMaxMs;
extern char g_obsRoute[24];
extern uint8_t g_obsAvoidIdx;
extern volatile int g_obsRetMaxMs;
extern volatile int g_obsCrossMs;
extern volatile RobotState currentState;
extern float g_lastDistCm;
extern uint8_t g_obsHits;
bool emergencyStopPressed();

// ---------------- Biến của phần né vật cản ----------------
float    speedScale = 1.0f;   // 1.0 = full tốc, giảm dần khi gần vật cản
uint32_t noAvoidUntil = 0;

// ================================================================
void obstacleInit() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  ledcAttach(SERVO_PIN, 50, 14);   // ESP32 Arduino core 3.x
  ledcWrite(SERVO_PIN, (uint32_t)((uint64_t)map(SERVO_CENTER, 0, 180, 500, 2400) * 16383 / 20000));
}

void servoWrite(int angle) {
  angle = constrain(angle, 0, 180);
  uint32_t us = map(angle, 0, 180, 500, 2400);
  ledcWrite(SERVO_PIN, (uint32_t)((uint64_t)us * 16383 / 20000));
}

// Trả về cm, 999 nếu không thấy gì trong tầm timeout
float readDistanceCm(uint32_t timeoutUs = 5800) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  uint32_t d = pulseIn(ECHO_PIN, HIGH, timeoutUs);
  if (d == 0) return 999;
  return d * 0.0343f / 2.0f;
}

float readMedian3() {
  float a = readDistanceCm(); delay(15);
  float b = readDistanceCm(); delay(15);
  float c = readDistanceCm();
  return max(min(a, b), min(max(a, b), c));
}

// Quét servo vùng thoát từ 'from' đến 'to' rồi quay lại, trả về độ thoáng trung bình [0..100]
// (tránh lỗi 1 điểm dính mép vật trước mặt kéo tụt toàn bộ hướng thoáng)
float sweepClearScore(int from, int to) {
  float sum = 0;
  int n = 0;
  int dir = (to > from) ? 1 : -1;

  servoWrite(from);
  delay(250);

  int cnt = 0;
  for (int a = from; (dir > 0) ? (a <= to) : (a >= to); a += dir * 3) {
    servoWrite(a);
    delay(12);
    if (++cnt % 2 == 0) {
      float d = readDistanceCm(9000);
      sum += (d > 100.0f) ? 100.0f : d;
      n++;
    }
  }
  for (int a = to; (dir > 0) ? (a >= from) : (a <= from); a -= dir * 3) {
    servoWrite(a);
    delay(12);
    if (++cnt % 2 == 0) {
      float d = readDistanceCm(9000);
      sum += (d > 100.0f) ? 100.0f : d;
      n++;
    }
  }
  return (n > 0) ? (sum / n) : 0.0f;
}

void brakeHard() {
  setMotors(-200, -200);
  delay(50);
  setMotors(0, 0);
  delay(40);
}

bool obsDelayCheck(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (emergencyStopPressed()) return false;
    delay(10);
  }
  return true;
}

bool obsTurnStage(bool toLeft, int overrideMs = 0) {
  uint32_t dur = (overrideMs > 0) ? (uint32_t)overrideMs : (uint32_t)(toLeft ? g_obsTurn90LMs : g_obsTurn90RMs);
  int tPwm = constrain((int)g_obsTurnPwm, 60, 255);
  setMotors(toLeft ? -tPwm : tPwm, toLeft ? tPwm : -tPwm);
  if (!obsDelayCheck(dur)) return false;
  setMotors(0, 0);
  return obsDelayCheck(60);
}
bool obsTurn90(bool toLeft) { return obsTurnStage(toLeft, 0); }

char getCurrentObsAction() {
  size_t len = strlen(g_obsRoute);
  if (len == 0) return 'A';
  size_t idx = (g_obsAvoidIdx < len) ? g_obsAvoidIdx : (len - 1);
  char c = toupper((unsigned char)g_obsRoute[idx]);
  if (c == 'L' || c == 'R' || c == 'N' || c == 'A') return c;
  return 'A';
}

bool obsDriveMs(int pwm, uint32_t ms) {
  setMotors(pwm, pwm);
  if (!obsDelayCheck(ms)) return false;
  setMotors(0, 0);
  return obsDelayCheck(50);
}

void avoidObstacle() {
  brakeHard();
  neopixelWrite(RGB_PIN, 40, 0, 40);

  char obsAct = getCurrentObsAction();
  g_obsAvoidIdx++;
  bool goLeft = true;
  if (obsAct == 'L') {
    goLeft = true;
    Serial.println(">>> NE VAT CAN theo lo trinh: TRAI (L)");
  } else if (obsAct == 'R') {
    goLeft = false;
    Serial.println(">>> NE VAT CAN theo lo trinh: PHAI (R)");
  } else {
    float dl = sweepClearScore(115, SERVO_LEFT);
    float dr = sweepClearScore(65,  SERVO_RIGHT);
    Serial.printf("do thoang: trai=%.1f phai=%.1f -> chon %s\n",
                  dl, dr, (dl >= dr) ? "TRAI" : "PHAI");
    goLeft = (dl >= dr);
  }

  servoWrite(SERVO_CENTER);
  if (!obsDelayCheck(120)) return;

  // 1. Quay 90 độ ra khỏi line
  if (!obsTurnStage(goLeft, 0)) return;

  // 2. Chạy thẳng ra khỏi line
  int outPwm = constrain((int)g_obsOutPwm, 60, 255);
  if (!obsDriveMs(outPwm, (uint32_t)g_obsOutMs)) return;

  // 3. Quay 90 độ song song với vật cản
  if (!obsTurnStage(!goLeft, g_obsTurnParMs)) return;

  // 4. Chạy thẳng song song qua vật cản
  int passPwm = constrain((int)g_obsPassPwm, 60, 255);
  if (!obsDriveMs(passPwm, (uint32_t)g_obsPassMs)) return;

  // 5. Quay 90 độ hướng vuông góc về lại line
  if (!obsTurnStage(!goLeft, g_obsTurnInMs)) return;

  // 6. Chạy thẳng về phía line cho đến khi chạm line
  int retPwm = constrain((int)g_obsRetPwm, 60, 255);
  bool h = false;
  uint32_t ts = millis();
  setMotors(retPwm, retPwm);
  while (millis() - ts < (uint32_t)g_obsRetMaxMs) {
    if (emergencyStopPressed()) return;
    readLinePosition(h);
    if (h) break;
  }
  setMotors(0, 0);
  if (h) {
    int crossMs = (g_obsCrossMs > 0) ? (int)g_obsCrossMs : constrain(33000 / max(retPwm, 80), 90, 350);
    if (!obsDriveMs(retPwm, (uint32_t)crossMs)) return;
  }
  if (!obsDelayCheck(50)) return;

  // 7. Xoay 90 độ về lại hướng đi tiếp trên line (dừng sớm nếu mắt giữa bắt trúng line)
  uint32_t alignMax = (g_obsAlignMaxMs > 0) ? (uint32_t)g_obsAlignMaxMs : ((uint32_t)(goLeft ? g_obsTurn90LMs : g_obsTurn90RMs) + 250);
  int aPwm = constrain((int)g_obsTurnPwm, 60, 255);
  setMotors(goLeft ? -aPwm : aPwm, goLeft ? aPwm : -aPwm);
  ts = millis();
  uint8_t ok = 0;
  while (millis() - ts < (h ? alignMax : 1200)) {
    if (emergencyStopPressed()) return;
    bool lineNow = false;
    readLinePosition(lineNow);
    if (h) {
      if (millis() - ts >= 100) {
        extern uint16_t sensorValues[5];
        ok = (sensorValues[2] >= 600) ? (ok + 1) : 0;
        if (ok >= 2) break;
      }
    } else if (lineNow) {
      h = true;
      break;
    }
  }
  setMotors(0, 0);
  if (!obsDelayCheck(35)) return;

  integral = 0;
  lastError = 0;
  lastLineDirection = goLeft ? 1 : -1;
  wasLost = false;
  speedScale = 1.0f;
  noAvoidUntil = millis() + 1500;
  neopixelWrite(RGB_PIN, 0, 40, 0);
}

// Kiểm tra vật cản trong handleLineFollow().
// Trả về true nếu phát hiện vật cản và đã chuyển sang ROBOT_OBSTACLE_AVOID.
bool obstacleCheck() {
  static uint32_t lastPing = 0;

  // Tắt hoàn toàn né vật cản khi g_obstacleCm <= 0
  if (g_obstacleCm <= 0) {
    speedScale = 1.0f;
    g_obsHits = 0;
    return false;
  }

  // Đang cua gắt thì bỏ qua pulseIn(5800) để không làm khựng vòng lặp PID (~900Hz mượt)
  if (fabs(lastError) > 450) return false;

  if (millis() - lastPing < 25) return false;
  lastPing = millis();

  float d = readDistanceCm(5800);
  g_lastDistCm = d;

  // Giảm tốc dần từ 60cm xuống g_obstacleCm (còn 50% tốc độ)
  if (d < 60 && d < 900) {
    speedScale = 0.5f + 0.5f * (d - g_obstacleCm) / max(60.0f - g_obstacleCm, 1.0f);
    speedScale = constrain(speedScale, 0.5f, 1.0f);
  } else {
    speedScale = 1.0f;
  }

  if (millis() < noAvoidUntil) {
    g_obsHits = 0;
    return false;
  }

  if (d < g_obstacleCm) g_obsHits++;
  else if (g_obsHits > 0) g_obsHits--;

  bool sharpTurn = fabs(lastError) > 1800;
  int hardDist = min(12, (int)g_obstacleCm);
  if ((g_obsHits >= 2 && !sharpTurn) || (d < hardDist && !sharpTurn)) {
    g_obsHits = 0;
    if (getCurrentObsAction() == 'N') {
      g_obsAvoidIdx++;
      noAvoidUntil = millis() + 2000;
      Serial.printf(">>> BO QUA VAT CAN (N) d=%.1f\n", d);
      return false;
    }
    Serial.printf(">>> NE VAT CAN d=%.1f\n", d);
    currentState = ROBOT_OBSTACLE_AVOID;
    return true;
  }
  return false;
}
