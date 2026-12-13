# LineBot-S3 — Xe Dò Line & Né Vật Cản ESP32-S3

> **[English version](/readme.md)**

Firmware điều khiển xe tự hành dò line và né vật cản trên vi điều khiển **ESP32-S3**, thiết kế theo kiến trúc **2 nhân (Dual-Core)** thời gian thực kết hợp giao diện **Web Debug không dây** qua Wi-Fi Access Point (`192.168.4.1`), lưu cấu hình vào bộ nhớ flash **NVS** và xuất **Event Log CSV** để phân tích.

---

## 1. Tính năng nổi bật

- **Bám line PID mượt & chống nhiễu mặt sân:**
  - Đọc mảng cảm biến 5 mắt **QTR-5RC** theo thời gian xả tụ (`1100 µs`), chuẩn hóa thang `0–1000` (hỗ trợ cả **line đen nền trắng** lẫn **line trắng nền đen**).
  - Bộ lọc **trung vị 5 mẫu (median-of-5)** loại bỏ gai nhiễu tức thời, kết hợp ngưỡng cắt nhiễu nền (`norm > 220`).
  - Tự động giảm tốc theo độ lệch góc cua (`dynamicBase`), chặn vọt D (`derivative` clamped `±250`) và hãm ổn định sau cua (`g_recoverSlowUntil`).
- **Xử lý ngã rẽ theo lộ trình (`S / L / R / X`) & Cua chữ U:**
  - Hỗ trợ lộ trình lên tới 32 bước (`S`: đi thẳng, `L`: rẽ trái, `R`: rẽ phải, `X`: dừng cuối tuyến) ngay bằng 5 mắt QTR-5RC (`USE_SIDE_SENSORS = false`) hoặc mở rộng mắt phụ.
  - Pha nhích vào tâm ngã rẽ (`JuncCreep`), xoay có **phanh ngược 25 ms** triệt tiêu quán tính quay trớn, và cơ chế **U-Turn Jump** chuyên trị cua chữ U đường kính nhỏ (`d = 10 cm`).
- **Né vật cản vuông góc 7 pha & Lộ trình né (`ObsRoute`):**
  - Đo khoảng cách bằng **HC-SR04** gắn trên servo quét trái/phải.
  - Hỗ trợ chuỗi điều hướng vật cản **`ObsRoute`**: `A` (tự quét servo chọn hướng thoáng), `L` (ép né trái), `R` (ép né phải), `N` (bỏ qua không né). Đặt `Obs(cm) = 0` để tắt hoàn toàn tính năng né vật cản.
  - Tách riêng PWM và thời gian cho từng giai đoạn: quay ra, chạy ra, quay song song, chạy vượt, quay vào, chạy về tìm line, chạy quá tâm (`Cross`) và căn thẳng trục.
- **Web Debug thời gian thực & Điều khiển thủ công:**
  - Phát Wi-Fi AP trực tiếp từ ESP32-S3 (`LineBot-S3` / `12345678`), giao diện tối ưu cho cả điện thoại và máy tính qua **WebSocket (~15 Hz)**.
  - Chế độ **Manual Control & Quick Calibrate**: lái xe tiến/lùi/trái/phải từ trình duyệt để hiệu chuẩn nhanh `Min/Max` 5 mắt sau khi thay pin mới.
  - Toàn bộ thông số, lộ trình `Route`, `ObsRoute` và dữ liệu hiệu chuẩn được lưu bền vững vào **NVS (Preferences)** trên Core 1.
- **Ghi log hành trình (Ring Buffer 512 mẫu):**
  - Tự động ghi nhận sự kiện (`TURN_LEFT`, `TURN_RIGHT`, `JUNCTION_T`, `CROSSROAD`, `LINE_LOST`, `AVOID_START/END`, `ROUTE_STOP`) và cho phép tải trực tiếp file `logs.csv` từ Web Debug.

---

## 2. Sơ đồ chân phần cứng (Pinout)

| Cụm thiết bị | Chân / Tín hiệu | GPIO (ESP32-S3) | Ghi chú |
| :--- | :--- | :--- | :--- |
| **Driver động cơ TB6612FNG** | `PWMA`, `AIN1`, `AIN2` | `39`, `41`, `40` | Kênh A (tần số PWM `20 kHz`) |
| | `PWMB`, `BIN1`, `BIN2` | `1`, `42`, `2` | Kênh B (có cờ `SWAP_MOTORS`, `INVERT_MOTOR_A/B`) |
| **Cảm biến line QTR-5RC** | `S0 .. S4` (Trái $\rightarrow$ Phải) | `4, 5, 6, 7, 8` | Đọc RC discharge (`QTR_TIMEOUT_US = 1100`), hỗ trợ `REVERSE_SENSORS` |
| **Mắt phụ ngã rẽ (tùy chọn)** | `SIDE_L`, `SIDE_R` | `9`, `10` | Mặc định `USE_SIDE_SENSORS = false` (dùng 5 mắt chính) |
| **Siêu âm HC-SR04** | `TRIG`, `ECHO` | `18`, `17` | Timeout `5800 µs` (~1 m) |
| **Servo quét** | `PWM` (`50 Hz`, `14-bit`) | `13` | `CENTER = 90°`, `LEFT = 150°`, `RIGHT = 20°` |
| **Nút nhấn & LED** | `BTN_MODE` | `14` | `INPUT_PULLUP` — nhấn ngắn: chạy; giữ $\ge 1.2\text{ s}$: hiệu chuẩn; nhấn khi chạy: dừng khẩn cấp |
| | `RGB_PIN` (NeoPixel) | `48` | Đổi sang `38` nếu dùng board ESP32-S3 RGB ở chân 38 |

---

## 3. Cấu trúc mã nguồn

```text
├── src/
│   ├── main.cpp            # State machine (Core 1), đọc QTR-5RC, PID, NVS, Manual handler
│   ├── wifi_debug.cpp      # Wi-Fi AP, AsyncWebServer, WebSocket telemetry & REST API (Core 0)
│   ├── wifi_debug.h
│   ├── event_logger.cpp    # RAM Ring Buffer 512 mẫu + phát hiện sự kiện chạy
│   └── event_logger.h
└── include/
    ├── junction_route.h    # Nhận diện ngã rẽ, xoay có phanh ngược, lộ trình S/L/R/X, U-Turn Jump
    ├── obstacle_avoid.h    # Đọc HC-SR04, quét servo, chu trình né 7 pha & ObsRoute (A/L/R/N)
    ├── web_ui.h            # Giao diện Web Debug HTML/CSS/JS nhúng PROGMEM
    └── shared_data.h       # Struct TelemetrySnapshot, LogEntry và enum RobotState
```

---

## 4. Kiến trúc 2 nhân & Trạng thái hoạt động

- **Core 1 (Control Loop):** Thực thi máy trạng thái, đọc cảm biến, tính PID, xử lý ngã rẽ/né vật cản và ghi NVS an toàn qua cờ đồng bộ.
- **Core 0 (Wi-Fi & Telemetry):** Chạy `AsyncWebServer` và task `WiFiDebugTask` phát WebSocket ~15 Hz, hoàn toàn không làm khựng vòng lặp PID.

| Trạng thái (`RobotState`) | Màu LED RGB | Mô tả |
| :--- | :--- | :--- |
| `ROBOT_STANDBY` (`0`) | Vàng | Chờ lệnh nút nhấn GPIO 14 hoặc từ Web Debug |
| `ROBOT_CALIBRATING` (`1`) | Xanh dương | Tự quét QTR-5RC ~2.5 s (250 mẫu) rồi lưu NVS |
| `ROBOT_LINE_FOLLOW` (`2`) | Xanh lá | Chạy dò line PID + kiểm tra ngã rẽ & vật cản |
| `ROBOT_OBSTACLE_AVOID` (`3`) | Tím (Magenta) | Đang thực hiện chu trình né vật cản 7 pha |
| `ROBOT_MANUAL` (`4`) | Xanh ngọc (Cyan) | Điều khiển thủ công từ Web & hiệu chuẩn nhanh khi thay pin |
| *Dừng lỗi / Hết route* | Đỏ | Dừng động cơ qua `finishRun()` rồi chuyển về `STANDBY` |

---

## 5. Hướng dẫn sử dụng nhanh

1. **Nạp firmware:** Mở dự án PlatformIO (framework Arduino ESP32 core 3.x), đặt toàn bộ thư mục `src/` và `include/` vào project, nạp xuống ESP32-S3.
2. **Kết nối Web Debug:**
   - Kết nối Wi-Fi: **`LineBot-S3`** (mật khẩu: **`12345678`**).
   - Truy cập trình duyệt: **`http://192.168.4.1`**.
3. **Hiệu chuẩn cảm biến (khi đổi sân hoặc mới thay pin):**
   - *Cách 1 (Tự động):* Bấm **`CALIBRATE`** trên Web (hoặc giữ nút GPIO 14 $\ge 1.2\text{ s}$), đưa đầu xe quét qua lại giữa vạch và nền trong 3 giây.
   - *Cách 2 (Thủ công chính xác):* Trong mục **3. Manual Control & Quick Calibrate**, bấm **`1. Start Read Cal`**, dùng các nút **Tiến / Lùi / Trái / Phải** lái xe quét hết 5 mắt qua vạch rồi bấm **`2. Save Cal (NVS)`**.
4. **Cấu hình lộ trình & chạy:**
   - Nhập `Route` (ví dụ `SSRLRLX`) và `ObsRoute` (`A`, `L`, `R`, `N`), chỉnh thông số PID/tốc độ, bấm **`Save NVS`** để lưu vĩnh viễn vào flash.
   - Bấm **`LINE FOLLOW`** (hoặc nhấn ngắn nút GPIO 14) để bắt đầu chạy. Nhấn nút GPIO 14 hoặc **`STANDBY`** bất kỳ lúc nào để dừng khẩn cấp.

---

## 6. Bảng tham chiếu thông số Web Debug

### PID, Tốc độ & Cảm biến
| Thông số | Mặc định | Ý nghĩa |
| :--- | :--- | :--- |
| `Kp`, `Ki`, `Kd` | `0.13`, `0`, `0.8` | Hệ số PID điều khiển bám line (`Ki` thường giữ `0`). |
| `Base` | `165` | Tốc độ PWM nền chạy thẳng (`0–255`). |
| `Obs(cm)` | `18` | Ngưỡng kích hoạt né vật cản (`0` = tắt hoàn toàn né vật cản). |
| `Thresh` | `300` | Ngưỡng phát hiện có vạch trên thang chuẩn hóa `0–1000`. |
| `Line` | `Đen (Black)` | Chọn vạch đen nền trắng (`1`) hoặc vạch trắng nền đen (`0`). |

### Né vật cản (`Obstacle 90° Bypass`)
| Thông số | Mặc định | Ý nghĩa |
| :--- | :--- | :--- |
| `ObsRoute` | `A` | Chuỗi hướng né từng lần gặp: `A` (tự quét), `L` (trái), `R` (phải), `N` (bỏ qua). |
| `TurnPWM` | `155` | Tốc độ xoay tại chỗ trong các pha né. |
| `90°L(ms)`, `90°R(ms)` | `320`, `300` | Thời gian xoay 90° sang trái / sang phải. |
| `TurnPar(ms)`, `TurnIn(ms)` | `0`, `0` | Thời gian xoay pha song song / pha quay vào (`0` = dùng `90°L/R`). |
| `OutPWM`, `Out(ms)` | `150`, `320` | Tốc độ và thời gian chạy ra khỏi line. |
| `PassPWM`, `Pass(ms)` | `150`, `500` | Tốc độ và thời gian chạy song song vượt vật cản. |
| `RetPWM`, `RetMax(ms)` | `150`, `2000` | Tốc độ và thời gian tối đa chạy về tìm lại line. |
| `Cross(ms)`, `AlignMax(ms)` | `0`, `0` | Thời gian chạy lố qua tâm line (`0` = tự tính `33000/RetPWM`) và giới hạn xoay căn thẳng. |

### Ngã rẽ & Cua chữ U (`U-Turn Jump` & `Junction & Turn`)
| Thông số | Mặc định | Ý nghĩa |
| :--- | :--- | :--- |
| `Creep(ms)` | `80` | Thời gian tiến vào giữa đáy cua chữ U trước khi xoay. |
| `SpinPWM`, `Align(ms)` | `135`, `30` | Tốc độ xoay nhảy nhánh chữ U và thời gian xoay bù thẳng trục. |
| `JuncCreep(ms)` | `180` | Độ vọt lố tiến tới tâm ngã rẽ trước khi thực hiện lệnh rẽ. |
| `TurnPWM` (Junction) | `130` | Tốc độ xoay tại chỗ khi rẽ `L / R` ở ngã ba, ngã tư. |
| `TurnMin(ms)`, `TurnMax(ms)` | `200`, `750` | Thời gian xoay tối thiểu rời line cũ và tối đa tìm line mới. |
| `Cooldown(ms)`, `Gap(ms)` | `350`, `130` | Thời gian khóa chống đếm trùng ngã rẽ và thời gian vượt đoạn vạch đứt. |

---

## 7. API HTTP & WebSocket nội bộ

| Endpoint | Method | Chức năng |
| :--- | :--- | :--- |
| `/` | `GET` | Trả về giao diện Web Debug (`INDEX_HTML`) |
| `/ws` | `WS` | Phát telemetry JSON ~15 Hz (`st`, `err`, `pL`, `pR`, `dist`, `s[0..4]`, `jc`, `ri/rl`, `ev`) |
| `/api/params` | `GET` / `POST` | Đọc hoặc cập nhật toàn bộ thông số vào RAM |
| `/api/route` | `POST` | Cập nhật chuỗi lộ trình `route` |
| `/api/params/save` | `POST` | Lên lịch ghi toàn bộ thông số + `Route` + `ObsRoute` vào NVS trên Core 1 |
| `/api/state` | `POST` | Chuyển trạng thái robot (`0..4`) |
| `/api/manual` | `POST` | Điều khiển tốc độ 2 bánh (`l`, `r`, `dur` ms) ở chế độ `MANUAL` |
| `/api/manual/cal` | `POST` | `cmd=start` (bắt đầu đọc Min/Max), `save` (lưu NVS), `cancel` (thoát) |
| `/api/logs/download` | `GET` | Tải file `logs.csv` từ RAM Ring Buffer |
| `/api/logs/clear` | `POST` | Xóa bộ đệm log hiện tại |

---

## 8. Quyền sử dụng (License)

Dự án được phát hành theo giấy phép **MIT License** — bạn được tự do sử dụng, sao chép, chỉnh sửa, tích hợp và phân phối lại cho mục đích học tập, nghiên cứu hoặc thương mại, miễn là giữ nguyên thông báo bản quyền gốc.

---

## 9. Từ khóa liên quan (Keywords)

`ESP32-S3`, `Line Follower Robot`, `Xe dò line`, `Xe dò đường`, `Obstacle Avoidance`, `Né vật cản`, `PID Line Follower`, `QTR-5RC`, `TB6612FNG`, `HC-SR04`, `Dual-Core ESP32`, `AsyncWebServer`, `WebSocket Telemetry`, `NVS Preferences`, `PlatformIO`, `Arduino ESP32`, `U-Turn Line Follower`, `Junction Routing`, `Robotics`, `Mechatronics`
