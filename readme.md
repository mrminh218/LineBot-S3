# LineBot-S3 — ESP32-S3 Line-Following & Obstacle-Avoidance Robot

> **[Phiên bản tiếng Việt](/readme_vi.md)**

Dual-core **ESP32-S3** firmware for an autonomous line-following and obstacle-avoidance robot car, featuring real-time **WebSocket telemetry**, a browser-based **Web Debug & Manual Control** dashboard (`192.168.4.1`), **NVS** parameter persistence, and downloadable **CSV event logs**.

---

## 1. Key Features

- **Noise-Hardened PID Line Following:**
  - Reads a 5-channel **QTR-5RC** reflectance array via RC discharge timing (`1100 µs`), normalized to `0–1000` (supports both **black line on white** and **white line on black**).
  - Per-channel **median-of-5 filter** eliminates single-cycle spikes, paired with a background noise cutoff (`norm > 220`).
  - Speed-adaptive base throttle (`dynamicBase`), clamped derivative (`±250`) to prevent D-kick, and post-recovery damping (`g_recoverSlowUntil`).
- **Route-Driven Junctions (`S / L / R / X`) & Tight U-Turn Jump:**
  - Supports up to 32 route actions (`S`: straight, `L`: left, `R`: right, `X`: stop at route end) using either the 5-channel QTR-5RC (`USE_SIDE_SENSORS = false`) or optional side sensors.
  - Tunable junction center overshoot (`JuncCreep`), active **25 ms reverse braking** at the end of `spinToLine()` to eliminate rotational overshoot, and a dedicated **U-Turn Jump** maneuver for tight `d = 10 cm` hairpins.
- **7-Stage Rectangular Obstacle Avoidance & `ObsRoute`:**
  - Ultrasonic **HC-SR04** mounted on a scanning servo.
  - Per-encounter obstacle routing via **`ObsRoute`**: `A` (auto servo sweep), `L` (force left), `R` (force right), `N` (skip/ignore). Setting `Obs(cm) = 0` completely disables obstacle avoidance.
  - Independent PWM and duration tuning for each stage: turn out, drive out, turn parallel, drive pass, turn in, return-to-line, center overshoot (`Cross`), and final alignment.
- **Web Debug Dashboard & Quick Battery-Swap Calibration:**
  - Built-in Wi-Fi Access Point (`LineBot-S3` / `12345678`) serving a responsive Web UI with ~15 Hz **WebSocket** live sensor bars and event feed.
  - **Manual Control & Quick Calibrate (`ROBOT_MANUAL`):** drive forward/backward/left/right from the browser to sweep all 5 sensors across the track and save updated `Min/Max` values to NVS after a battery swap.
  - Thread-safe **NVS (Preferences)** storage executed on Core 1, persisting all tuning parameters, `Route`, `ObsRoute`, and sensor calibration across reboots.
- **RAM Ring-Buffer Event Logger (512 entries):**
  - Captures maneuver events (`TURN_LEFT`, `TURN_RIGHT`, `JUNCTION_T`, `CROSSROAD`, `LINE_LOST`, `AVOID_START/END`, `ROUTE_STOP`) and exports them as `logs.csv`.

---

## 2. Hardware Pinout

| Subsystem | Signal / Pin | ESP32-S3 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **TB6612FNG Motor Driver** | `PWMA`, `AIN1`, `AIN2` | `39`, `41`, `40` | Channel A (`20 kHz` PWM) |
| | `PWMB`, `BIN1`, `BIN2` | `1`, `42`, `2` | Channel B (supports `SWAP_MOTORS`, `INVERT_MOTOR_A/B`) |
| **QTR-5RC Array** | `S0 .. S4` (Left $\rightarrow$ Right) | `4, 5, 6, 7, 8` | RC discharge (`QTR_TIMEOUT_US = 1100`), supports `REVERSE_SENSORS` |
| **Side Sensors (Optional)** | `SIDE_L`, `SIDE_R` | `9`, `10` | `USE_SIDE_SENSORS = false` by default (5-sensor mode) |
| **HC-SR04 Ultrasonic** | `TRIG`, `ECHO` | `18`, `17` | `5800 µs` timeout (~1 m range) |
| **Scanning Servo** | `PWM` (`50 Hz`, `14-bit`) | `13` | `CENTER = 90°`, `LEFT = 150°`, `RIGHT = 20°` |
| **Button & Status LED** | `BTN_MODE` | `14` | `INPUT_PULLUP` — short press: run; hold $\ge 1.2\text{ s}$: calibrate; press while running: emergency stop |
| | `RGB_PIN` (NeoPixel) | `48` | Change to `38` for boards with onboard RGB LED on GPIO 38 |

---

## 3. Repository Structure

```text
├── src/
│   ├── main.cpp            # Core 1 state machine, QTR-5RC reader, PID, NVS, Manual mode
│   ├── wifi_debug.cpp      # Core 0 Wi-Fi AP, AsyncWebServer, WebSocket & REST endpoints
│   ├── wifi_debug.h
│   ├── event_logger.cpp    # 512-entry RAM ring buffer & maneuver event observer
│   └── event_logger.h
└── include/
    ├── junction_route.h    # Junction detection, active-braked turns, S/L/R/X route, U-Turn
    ├── obstacle_avoid.h    # HC-SR04 filtering, servo sweep, 7-stage bypass & ObsRoute
    ├── web_ui.h            # PROGMEM HTML/CSS/JS Web Debug dashboard
    └── shared_data.h       # TelemetrySnapshot, LogEntry, and RobotState definitions
```

---

## 4. Dual-Core & State Machine Architecture

- **Core 1 (Control Loop):** Runs the deterministic state machine, sensor sampling, PID control, junction/obstacle maneuvers, and NVS writes.
- **Core 0 (Wi-Fi & Telemetry):** Hosts `AsyncWebServer` and `WiFiDebugTask` (~15 Hz WebSocket broadcast) without blocking the PID loop.

| State (`RobotState`) | NeoPixel Color | Description |
| :--- | :--- | :--- |
| `ROBOT_STANDBY` (`0`) | Yellow | Idle, waiting for GPIO 14 button or Web command |
| `ROBOT_CALIBRATING` (`1`) | Blue | Auto-scans QTR-5RC for ~2.5 s (250 samples) and saves to NVS |
| `ROBOT_LINE_FOLLOW` (`2`) | Green | Active PID line tracking, junction detection, and obstacle checks |
| `ROBOT_OBSTACLE_AVOID` (`3`) | Magenta | Executing 7-stage rectangular obstacle bypass |
| `ROBOT_MANUAL` (`4`) | Cyan | Browser manual drive & quick battery-swap sensor calibration |
| *Run Stopped / Error* | Red | Motors halted via `finishRun()`, then transitions to `STANDBY` |

---

## 5. Quick Start

1. **Flash Firmware:** Place `src/` and `include/` into your PlatformIO project (Arduino ESP32 core 3.x) and upload to the ESP32-S3.
2. **Connect to Web Debug:**
   - Join Wi-Fi AP **`LineBot-S3`** (password: **`12345678`**).
   - Open **`http://192.168.4.1`** in your browser.
3. **Calibrate Sensors (New Track or Fresh Battery):**
   - *Auto:* Click **`CALIBRATE`** (or hold GPIO 14 $\ge 1.2\text{ s}$) and sweep the sensor bar across the line and background for ~3 s.
   - *Manual Quick-Cal:* Under **3. Manual Control & Quick Calibrate**, click **`1. Start Read Cal`**, drive across the line using **Forward / Back / Left / Right**, then click **`2. Save Cal (NVS)`**.
4. **Configure & Run:**
   - Set `Route` (e.g., `SSRLRLX`), `ObsRoute` (`A`, `L`, `R`, `N`), and PID/timing parameters, then click **`Save NVS`** to persist across power cycles.
   - Click **`LINE FOLLOW`** (or short-press GPIO 14) to start. Press GPIO 14 or click **`STANDBY`** anytime for an immediate stop.

---

## 6. Web Debug Parameter Reference

### PID, Speed & Sensors
| Parameter | Default | Description |
| :--- | :--- | :--- |
| `Kp`, `Ki`, `Kd` | `0.13`, `0`, `0.8` | PID gains (`Ki` typically kept at `0`). |
| `Base` | `165` | Base straight-line PWM (`0–255`). |
| `Obs(cm)` | `18` | Obstacle trigger distance in cm (`0` disables avoidance). |
| `Thresh` | `300` | Line detection threshold on the normalized `0–1000` scale. |
| `Line` | `Đen (Black)` | Line polarity: black-on-white (`1`) or white-on-black (`0`). |

### Obstacle 90° Bypass
| Parameter | Default | Description |
| :--- | :--- | :--- |
| `ObsRoute` | `A` | Per-obstacle direction sequence: `A` (auto), `L` (left), `R` (right), `N` (skip). |
| `TurnPWM` | `155` | In-place spin PWM during bypass turns. |
| `90°L(ms)`, `90°R(ms)` | `320`, `300` | 90° spin durations for left and right turns. |
| `TurnPar(ms)`, `TurnIn(ms)` | `0`, `0` | Overrides for parallel turn and return turn (`0` uses `90°L/R`). |
| `OutPWM`, `Out(ms)` | `150`, `320` | Speed and duration driving out perpendicular to the line. |
| `PassPWM`, `Pass(ms)` | `150`, `500` | Speed and duration driving parallel past the obstacle. |
| `RetPWM`, `RetMax(ms)` | `150`, `2000` | Speed and max timeout driving back toward the line. |
| `Cross(ms)`, `AlignMax(ms)` | `0`, `0` | Center overshoot (`0` = auto `33000/RetPWM`) and final alignment timeout. |

### U-Turn Jump & Junctions
| Parameter | Default | Description |
| :--- | :--- | :--- |
| `Creep(ms)` | `80` | Forward creep into the U-turn apex before spinning. |
| `SpinPWM`, `Align(ms)` | `135`, `30` | U-turn spin PWM and post-catch alignment pulse. |
| `JuncCreep(ms)` | `180` | Forward creep to align axle center with junction before turning. |
| `TurnPWM` (Junction) | `130` | Spin PWM for `L / R` turns at junctions. |
| `TurnMin(ms)`, `TurnMax(ms)` | `200`, `750` | Minimum clear time off old line and max search timeout. |
| `Cooldown(ms)`, `Gap(ms)` | `350`, `130` | Post-junction re-arm lockout and straight-gap bridge time. |

---

## 7. HTTP & WebSocket API

| Endpoint | Method | Purpose |
| :--- | :--- | :--- |
| `/` | `GET` | Serves the embedded Web Debug dashboard (`INDEX_HTML`) |
| `/ws` | `WS` | Streams ~15 Hz JSON telemetry (`st`, `err`, `pL`, `pR`, `dist`, `s[0..4]`, `jc`, `ri/rl`, `ev`) |
| `/api/params` | `GET` / `POST` | Reads or applies all tuning parameters in RAM |
| `/api/route` | `POST` | Updates the junction `route` string |
| `/api/params/save` | `POST` | Schedules Core 1 NVS save for all parameters, `Route`, and `ObsRoute` |
| `/api/state` | `POST` | Requests a `RobotState` transition (`0..4`) |
| `/api/manual` | `POST` | Sets manual motor PWMs (`l`, `r`, `dur` ms) in `ROBOT_MANUAL` |
| `/api/manual/cal` | `POST` | `cmd=start` (begin Min/Max capture), `save` (write NVS), `cancel` (exit) |
| `/api/logs/download` | `GET` | Downloads `logs.csv` from the RAM ring buffer |
| `/api/logs/clear` | `POST` | Clears the ring buffer |

## 8. License

This project is released under the **MIT License** — you are free to use, copy, modify, integrate, and redistribute it for educational, research, or commercial purposes, provided you retain the original copyright notice.

---

## 9. Related keywords

`ESP32-S3`, `Line Follower Robot`, `Line Tracing Vehicle`, `Line Tracing Vehicle`, `Obstacle Avoidance`, `Obstacle Avoidance`, `PID Line Follower`, `QTR-5RC`, `TB6612FNG`, `HC-SR04`, `Dual-Core ESP32`, `AsyncWebServer`, `WebSocket Telemetry`, `NVS Preferences`, `PlatformIO`, `Arduino ESP32`, `U-Turn Line Follower`, `Junction Routing`, `Robotics`, `Mechatronics`