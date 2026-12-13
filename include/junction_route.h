// ================================================================
// junction_route.h  -  Ngã rẽ + lộ trình cho xe dò line (ESP32-S3)
// 2 mắt dò line digital ở hai bên: chân 9 (trái), 10 (phải)
//
// #include file này SAU khi đã khai báo: enum state,
// sensorValues, lastError, integral, lastLineDirection, wasLost, speedScale,
// currentState, WALL_SPEED, TURN_SPEED, RGB_PIN, và các hàm
// setMotors(), readLinePosition(bool&), brakeHard().
// ================================================================
#pragma once

// ---------------- 1. PHẦN CỨNG ----------------
#define SIDE_L_PIN 9
#define SIDE_R_PIN 10
bool USE_SIDE_SENSORS  = false;   // false: chỉ dùng 5 mắt QTR-5RC (chống nhiễu nền bạt in)
bool SIDE_ACTIVE_HIGH  = true;    // true: thấy vạch đen -> chân = HIGH
bool SWAP_SIDE_SENSORS = false;   // đổi nếu gắn nhầm trái/phải

// ---------------- 2. THÔNG SỐ ----------------
#define JUNC_HI            600    // mắt chính "chắc chắn là vạch" (nền trắng thật < 120)
#define PAT_HI             700    // ngưỡng đen đặc của biểu đồ ngã rẽ (s0/s4 hoặc s2,s3,s4)
#define PAT_CENTER_HI      750    // ngưỡng mắt giữa s2 khi gặp ngã rẽ trái/phải
#define PAT_LO             400    // ngưỡng khe trắng ở giữa chữ T (tam giác trắng)
#define JUNC_CONFIRM_MS     8    // giữ điều kiện ngã rẽ liên tục ngần này ms
#define JUNC_REARM_MS       30    // thoát hẳn ngã rẽ ngần này ms mới bắt ngã rẽ tiếp
#define JUNC_COOLDOWN_MS   350    // khóa đủ lâu để vượt hết 2 cánh bo tròn + tam giác trắng ở ngã ba
#define JUNC_MAX_ERR      700    // cho phép bắt ngã rẽ khi s2,s3,s4 cùng đen kéo err lên ~840
#define JUNC_CREEP_MS      180    // nhích từ lúc phanh đến khi trục bánh trùng tâm ngã rẽ (PHẢI CHỈNH)
#define JUNC_CLEAR_MAX_MS  400    // đi thẳng qua ngã rẽ tối đa
#define JUNC_TURN_SPEED    130    // tốc độ xoay khi rẽ ngã ba/ngã tư (êm hơn TURN_SPEED, tránh quay lố)
#define JUNC_TURN_MIN_MS    200    // thời gian xoay tối thiểu để rời line cũ (tránh lố nhánh bo 45-60 độ)
#define JUNC_TURN_MAX_MS   750    // xoay tối đa (~120 độ), tránh quay thành 180 độ về đường cũ
#define GAP_STRAIGHT_MS    130    // mất line: đi thẳng vượt đoạn đứt trước khi quay tìm
#define SEARCH_MAX_MS     1800    // tổng thời gian tìm line trước khi bỏ cuộc
#define U_CREEP_MS         120    // cua chữ U: tiến vào giữa đáy chữ U trước khi xoay
#define U_CREEP_SPEED      130    // tốc độ tiến vào giữa đáy chữ U
#define U_SPIN_SPEED       155    // tốc độ xoay nhảy sang nhánh đối diện
#define U_SPIN_MIN_MS       80    // đủ thoát mép cũ nhưng không quay lố qua góc cua 90 độ
#define U_SPIN_MAX_MS     1000    // thời gian xoay tối đa một chiều tìm nhánh bên cạnh
#define U_ALIGN_MS          55    // xoay thêm ngắn sau khi mắt giữa chạm vạch để thân xe song song nhánh ra

extern volatile int g_uCreepMs;
extern volatile int g_uSpinSpeed;
extern volatile int g_uAlignMs;
extern volatile int g_juncCreepMs;
extern volatile int g_juncTurnSpd;
extern volatile int g_juncTurnMinMs;
extern volatile int g_juncTurnMaxMs;
extern volatile int g_juncCooldownMs;
extern volatile int g_gapStraightMs;

// ---------------- 3. ĐIỀU KIỆN DỪNG (tùy chỉnh) ----------------
bool     JUNCTION_ENABLED      = true;   // false: tắt hẳn xử lý ngã rẽ
bool     STOP_AT_ROUTE_END     = true;   // hết route mà gặp ngã rẽ: true dừng, false đi thẳng nếu có thể
bool     ROUTE_MISMATCH_STOP   = true;   // route không khớp thực tế: true dừng, false đi theo hình dạng thực
uint32_t STOP_AFTER_MS         = 0;      // 0 = tắt; tổng thời gian chạy (ms)
uint8_t  STOP_AFTER_JUNCTIONS  = 0;      // 0 = tắt; dừng sau N ngã rẽ đã xử lý
uint32_t STOP_ON_LOST_MS       = 0;      // 0 = không dừng (sau SEARCH_MAX_MS quay về kiểu xoay cũ); >0 = dừng sau ngần này ms
bool   (*userStopCheck)()      = nullptr; // hàm riêng: trả true thì dừng

// ---------------- 4. LỘ TRÌNH ----------------
enum JuncAction : uint8_t { J_STRAIGHT, J_LEFT, J_RIGHT, J_STOP };
#define ROUTE_MAX 32
JuncAction route[ROUTE_MAX] = { J_STRAIGHT, J_STRAIGHT, J_RIGHT, J_LEFT, J_RIGHT, J_LEFT, J_STOP };
uint8_t  routeLen = 7;
uint8_t  routeIdx = 0;
uint8_t  juncCount = 0;
uint32_t runStartMs = 0;
uint32_t juncCooldownUntil = 0;
bool     juncArmed = true;

// Trạng thái nội bộ của junctionDetect() (tách ra ngoài để reset sạch mỗi lượt chạy)
uint32_t juncSince = 0;
uint32_t juncClearSince = 0;
bool     juncSinceActive = false;
bool     juncClearActive = false;

// Lịch sử error để đoán hướng khi mất line
float errHist[8] = {0};
uint8_t errHistIdx = 0;
void errHistPush(float e) { errHist[errHistIdx++ & 7] = e; }
float errTrend() { float s = 0; for (int i = 0; i < 8; i++) s += errHist[i]; return s; }

// Nạp route từ chuỗi: S thẳng, L trái, R phải, X dừng. Ví dụ loadRoute("SLRX");
void loadRoute(const char* s) {
  routeLen = 0;
  for (; *s && routeLen < ROUTE_MAX; s++) {
    switch (toupper(*s)) {
      case 'S': route[routeLen++] = J_STRAIGHT; break;
      case 'L': route[routeLen++] = J_LEFT;     break;
      case 'R': route[routeLen++] = J_RIGHT;    break;
      case 'X': route[routeLen++] = J_STOP;     break;
      default: break;
    }
  }
  routeIdx = 0;
}

// GỌI khi bắt đầu một lượt chạy (lúc chuyển STANDBY -> LINE_FOLLOW)
void routeStart() {
  routeIdx = 0;
  juncCount = 0;
  runStartMs = millis();
  juncCooldownUntil = 0;
  juncArmed = true;
  juncSince = 0;
  juncClearSince = 0;
  juncSinceActive = false;
  juncClearActive = false;
  for (int i = 0; i < 8; i++) errHist[i] = 0;
  errHistIdx = 0;
}

// ---------------- 5. HÀM PHỤ ----------------
void sideInit() {
  pinMode(SIDE_L_PIN, INPUT);
  pinMode(SIDE_R_PIN, INPUT);
}

// Phân loại hình dạng biểu đồ 5 mắt QTR-5RC:
// 1. Chữ T tách đôi (tam giác trắng): s0>=700, s4>=700, s2<=400 -> outL=true, outR=true, outSplitT=true
// 2. Ngã tư / vạch ngang đặc: s0>=700, s4>=700, s2>=700 -> outL=true, outR=true, outSplitT=false
// 3. Ngã rẽ PHẢI: s2>=750, s3>=700, s4>=700, s0<500 -> outR=true
// 4. Ngã rẽ TRÁI (đối xứng): s0>=700, s1>=700, s2>=750, s4<500 -> outL=true
// 5. Khúc cua bình thường -> cả outL, outR đều false (chạy PID bình thường)
bool lastPatternSplitT = false;

void classifyQtrPattern(bool &outL, bool &outR, bool &outSplitT) {
  outL = false;
  outR = false;
  outSplitT = false;

  bool s0Hi = sensorValues[0] >= 650;
  bool s4Hi = sensorValues[4] >= 650;

  if (s0Hi && s4Hi && sensorValues[2] <= 420) {
    outL = true;
    outR = true;
    outSplitT = true;
    return;
  }
  if (s0Hi && s4Hi && sensorValues[2] >= 600) {
    outL = true;
    outR = true;
    return;
  }
  // Ngã rẽ phải: s2 >= 600 & s4 >= 600 (chống hụt khi xe lệch nhẹ), cho phép nền đối diện s0 < 520 (logs 9 nền tới 485)
  if (sensorValues[2] >= 500 && sensorValues[4] >= 600 && sensorValues[3] >= 400 && sensorValues[0] < 520) {
    outR = true;
    return;
  }
  // Ngã rẽ trái đối xứng
  if (sensorValues[0] >= 600 && sensorValues[2] >= 500 && sensorValues[1] >= 400 && sensorValues[4] < 520) {
    outL = true;
    return;
  }
}

bool readSide(bool right) {
  if (!USE_SIDE_SENSORS) {
    bool pL = false, pR = false, pSplitT = false;
    classifyQtrPattern(pL, pR, pSplitT);
    return right ? pR : pL;
  }
  if (SWAP_SIDE_SENSORS) right = !right;
  int v = digitalRead(right ? SIDE_R_PIN : SIDE_L_PIN);
  return SIDE_ACTIVE_HIGH ? (v == HIGH) : (v == LOW);
}

bool straightSeen() {
  return sensorValues[1] >= JUNC_HI || sensorValues[2] >= JUNC_HI || sensorValues[3] >= JUNC_HI;
}

bool anyMainLine() {
  for (int i = 0; i < 5; i++) if (sensorValues[i] >= JUNC_HI) return true;
  return false;
}

void finishRun(const char* why) {
  setMotors(0, 0);
  Serial.printf(">>> DUNG: %s (so nga re=%u, routeIdx=%u)\n", why, juncCount, routeIdx);
  neopixelWrite(RGB_PIN, 40, 0, 0);
  currentState = ROBOT_STANDBY;
}

// Gọi mỗi vòng trong handleLineFollow(). true = đã dừng xe.
bool runStopCheck() {
  if (STOP_AFTER_MS && millis() - runStartMs >= STOP_AFTER_MS) { finishRun("het gio"); return true; }
  if (STOP_AFTER_JUNCTIONS && juncCount >= STOP_AFTER_JUNCTIONS) { finishRun("du so nga re"); return true; }
  if (userStopCheck && userStopCheck()) { finishRun("dieu kien nguoi dung"); return true; }
  return false;
}

// ---------------- 6. PHÁT HIỆN NGÃ RẼ ----------------
// Gọi mỗi vòng trong handleLineFollow(), SAU khối né vật cản, TRƯỚC followLine()
bool junctionDetect() {
  if (!JUNCTION_ENABLED) return false;
  bool l = readSide(false), r = readSide(true);

  if (!l && !r) {                                   // cả hai bên trống
    juncSinceActive = false;
    if (!juncClearActive) { juncClearSince = millis(); juncClearActive = true; }
    else if (millis() - juncClearSince >= JUNC_REARM_MS) juncArmed = true;
    return false;
  }
  juncClearActive = false;
  if (!juncArmed || millis() < juncCooldownUntil || fabs(lastError) > JUNC_MAX_ERR) {
    juncSinceActive = false;
    return false;
  }
  if (!juncSinceActive) { juncSince = millis(); juncSinceActive = true; }
  if (millis() - juncSince >= JUNC_CONFIRM_MS) {
    bool pL = false, pR = false, pSplitT = false;
    classifyQtrPattern(pL, pR, pSplitT);
    lastPatternSplitT = (!USE_SIDE_SENSORS) && pSplitT;
    juncSinceActive = false;
    juncArmed = false;                              // khóa đến khi cả 2 bên trống
    return true;
  }
  return false;
}

// ---------------- 7. XOAY TẠI CHỖ ĐẾN KHI BẮT LẠI LINE ----------------
bool spinToLine(bool left) {
  bool h = false;
  int jtSpd = constrain((int)g_juncTurnSpd, 60, 255);
  setMotors(left ? -jtSpd : jtSpd, left ? jtSpd : -jtSpd);
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)g_juncTurnMaxMs) { // pha 1: rời khỏi line cũ
    if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
    readLinePosition(h);
    if (millis() - t0 >= (uint32_t)g_juncTurnMinMs && sensorValues[2] < JUNC_HI) break;
  }
  uint8_t ok = 0;
  while (millis() - t0 < (uint32_t)g_juncTurnMaxMs) { // pha 2: bắt lại nhánh mới
    if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
    readLinePosition(h);
    ok = (sensorValues[2] >= JUNC_HI) ? ok + 1 : 0;
    if (ok >= 2) {
      // Căn nhẹ tối đa 25ms nếu s1, s3 chưa cân; thoát ngay nếu s2 tụt dưới ngưỡng để chống quay lố
      uint32_t ta = millis();
      while (millis() - ta < 25) {
        if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
        readLinePosition(h);
        if (sensorValues[2] < JUNC_HI || abs((int)sensorValues[1] - (int)sensorValues[3]) < 150) break;
      }
      // Phanh ngược ngắn 25ms triệt tiêu quán tính quay trớn để không lố sang s0/s4
      setMotors(left ? 120 : -120, left ? -120 : 120);
      delay(25);
      setMotors(0, 0);
      delay(30);
      return true;
    }
  }
  setMotors(0, 0);
  return false;
}

// ---------------- 8. XỬ LÝ NGÃ RẼ (state ROBOT_JUNCTION) ----------------
void handleJunction() {
  bool h = false;
  bool seenL = readSide(false), seenR = readSide(true);

  brakeHard();
  setMotors(WALL_SPEED, WALL_SPEED);                // nhích thẳng, KHÔNG dùng PID (tránh bị kéo vào nhánh)
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)g_juncCreepMs) {
    readLinePosition(h);
    bool l = readSide(false), r = readSide(true);
    seenL |= l;
    seenR |= r;
  }
  if ((seenL != seenR) && straightSeen()) {
    delay(60); // bù ~2cm cho nhánh rẽ đơn (trái/phải) vì bắt mép sớm hơn chữ T
  }
  setMotors(0, 0);
  delay(40);
  readLinePosition(h);
  bool seenS = lastPatternSplitT ? false : straightSeen();
  lastPatternSplitT = false;
  bool hasAnyLine = anyMainLine();

  if (!seenL && !seenR) {                           // nhiễu thoáng qua
    juncCooldownUntil = millis() + (uint32_t)g_juncCooldownMs;
    currentState = ROBOT_LINE_FOLLOW;
    return;
  }

  juncCount++;
  bool corner = !hasAnyLine && (seenL != seenR);    // chỉ coi là cua gắt nếu cả 5 mắt chính đều rời line thẳng
  JuncAction act;
  if (corner)                    act = seenL ? J_LEFT : J_RIGHT;
  else if (routeIdx < routeLen)  act = route[routeIdx++];
  else                           act = STOP_AT_ROUTE_END ? J_STOP : (seenS ? J_STRAIGHT : J_STOP);

  bool ok = (act == J_STOP) || (act == J_STRAIGHT && (seenS || hasAnyLine)) ||
          (act == J_LEFT) || (act == J_RIGHT);

  Serial.printf("JUNC #%u L=%d R=%d S=%d corner=%d -> act=%d (routeIdx=%u)\n",
                juncCount, seenL, seenR, seenS, corner, (int)act, routeIdx);

  if (act == J_STOP) { finishRun("route STOP / khong khop"); return; }

  if (act == J_STRAIGHT) {                          // đi thẳng qua vạch ngang
    setMotors(WALL_SPEED, WALL_SPEED);
    t0 = millis();
    while (millis() - t0 < JUNC_CLEAR_MAX_MS && (readSide(false) || readSide(true))) readLinePosition(h);
    lastLineDirection = 0;
  } else {
    bool left = (act == J_LEFT);
    if (!spinToLine(left)) { if (currentState != ROBOT_STANDBY) finishRun("khong bat lai duoc line sau khi re"); return; }
    lastLineDirection = left ? -1 : 1;
  }

  integral = 0;
  lastError = 0;
  wasLost = false;
  speedScale = 1.0f;
  juncCooldownUntil = millis() + (uint32_t)g_juncCooldownMs;
  currentState = ROBOT_LINE_FOLLOW;
}

// ---------------- 9. MẤT LINE (tùy chọn, gọi từ nhánh mất line của followLine) ----------------
// true = tìm lại được line; false = không tìm thấy (đã dừng xe nếu STOP_ON_LOST_MS > 0)
bool recoverLine() {
  bool h = false;
  uint32_t tLost = millis();
  uint32_t limit = STOP_ON_LOST_MS ? STOP_ON_LOST_MS : SEARCH_MAX_MS;
  // Nếu bước tiếp theo của route là 'X' (J_STOP): đi thẳng kiểm tra 150ms, hết vạch thật thì dừng luôn
  if (routeIdx < routeLen && route[routeIdx] == J_STOP) {
    setMotors(WALL_SPEED, WALL_SPEED);
    uint32_t tg = millis();
    while (millis() - tg < 150) {
      if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
      readLinePosition(h);
      if (h) return true; // chỉ là nhiễu/đứt vạch ngắn -> chạy tiếp
    }
    finishRun("het line cuoi route (X)");
    return false;
  }

  int dir;                                          // chọn hướng: mắt bên > xu hướng error > lần cuối
  if (readSide(false) && !readSide(true))      dir = -1;
  else if (readSide(true) && !readSide(false)) dir = 1;
  else if (fabs(errTrend()) > 100)             dir = (errTrend() > 0) ? 1 : -1;
  else                                         dir = (lastLineDirection != 0) ? lastLineDirection : 1;

  uint32_t t0 = millis();
  // A. Vào cua gắt / chữ U: chạy thẳng đưa tâm xe vào giữa góc cua rồi xoay dứt khoát nhảy sang nhánh bên cạnh
  if (fabs(errTrend()) > 600.0f) {
    setMotors(U_CREEP_SPEED, U_CREEP_SPEED);
    t0 = millis();
    while (millis() - t0 < (uint32_t)g_uCreepMs) {
      if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
      delay(5);
    }

    int uSpd = constrain((int)g_uSpinSpeed, 60, 255);
    setMotors(dir * uSpd, -dir * uSpd);
    t0 = millis();
    uint8_t ok = 0;
    while (millis() - t0 < U_SPIN_MAX_MS && millis() - tLost < limit) {
      if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
      readLinePosition(h);
      if (millis() - t0 >= U_SPIN_MIN_MS) {
        ok = (sensorValues[2] >= JUNC_HI) ? (ok + 1) : 0;
        if (ok >= 2) {
          delay((uint32_t)g_uAlignMs);                        // xoay thêm để thân xe quay đủ góc trước khi bật PID
          setMotors(0, 0);
          delay(40);
          juncCooldownUntil = millis() + 220;       // tránh mắt bên kích hoạt nhầm ngã rẽ ngay khi vừa nhảy nhánh
          return true;
        }
      }
    }
    dir = -dir;                                     // dự phòng nếu quá U_SPIN_MAX_MS vẫn chưa thấy line
  } else {
    // B. Đang chạy thẳng mà mất line (đứt vạch): đi thẳng vượt qua trước
    setMotors(WALL_SPEED + 20, WALL_SPEED + 20);
    while (millis() - t0 < (uint32_t)g_gapStraightMs) {
      if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
      readLinePosition(h);
      if (h) return true;
    }
  }

  int recSpeed = (TURN_SPEED > 140) ? 140 : TURN_SPEED;
  uint32_t span = 450;
  while (millis() - tLost < limit) {
    setMotors(dir * recSpeed, -dir * recSpeed);
    t0 = millis();
    while (millis() - t0 < span && millis() - tLost < limit) {
      if (userStopCheck && userStopCheck()) { setMotors(0, 0); return false; }
      readLinePosition(h);
      if (h) { setMotors(0, 0); delay(35); return true; }
    }
    dir = -dir;
    span *= 2;
  }
  if (STOP_ON_LOST_MS) finishRun("mat line");
  return false;                                     // caller tự xoay theo cách cũ
}

// Kiểm tra mắt bên khi lắp xong: gọi trong loop() hoặc nút nhấn, xem Serial
void sideSelfTest() {
  Serial.printf("SIDE L=%d R=%d | main %u %u %u %u %u\n", readSide(false), readSide(true),
                sensorValues[0], sensorValues[1], sensorValues[2], sensorValues[3], sensorValues[4]);
}