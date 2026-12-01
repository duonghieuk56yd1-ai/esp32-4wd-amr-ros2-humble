# Phụ lục C — Đọc hiểu mã nguồn

Giải thích **từng file** trong dự án: nó làm gì, các phần chính, và buổi nào dùng tới. Cách đọc tốt
nhất: mở phụ lục này và file code **song song**, đọc từng đoạn.

Không cần đọc hết một lần. Mỗi buổi chỉ cần đọc các file buổi đó nhắc tới.

## C.0. Toàn cảnh

| Nơi chạy | Thư mục | Ngôn ngữ | Vai trò |
|---|---|---|---|
| ESP32 | `firmware_esp32/` | C++ (Arduino + FreeRTOS + micro-ROS) | điều khiển motor, đọc encoder, odometry, an toàn, gửi LiDAR |
| Laptop | `ros2_ws/src/` | Python, XML (URDF), YAML (tham số) | mô hình 3D, nhận LiDAR, khởi động SLAM/Nav2 |
| GitHub | `.github/workflows/ci.yml` | YAML | tự build và chạy test mỗi lần đẩy code |

Phần **tính toán thuần** (PID, động học, giải mã encoder, đóng gói LiDAR) được tách vào
`firmware_esp32/lib/amr_core/`, không phụ thuộc phần cứng, nên **test được ngay trên laptop**.

## C.1. Một lệnh lái đi qua những file nào

Bạn nhấn phím `i` trong teleop. Lần theo từng bước:

| # | Ở đâu | File / thành phần | Chuyện gì xảy ra |
|---|---|---|---|
| 1 | Laptop | `teleop_twist_keyboard` | Phát phiếu `Twist` (`linear.x = 0.15`) lên `/cmd_vel` |
| 2 | Laptop | micro-ROS Agent (`bringup.launch.py` khởi động) | Nhận phiếu qua ROS 2, gửi tiếp cho ESP32 bằng gói UDP gọn nhẹ |
| 3 | ESP32 lõi 1 | `src/microros_task.cpp` → `transportRead()` | Nhận gói UDP; **mọi gói nhận được đều đánh dấu "laptop còn sống"** (`shared::markLinkAlive()`) |
| 4 | ESP32 lõi 1 | `microros_task.cpp` → `onCmdVel()` | Kiểm tra số hợp lệ, lưu lệnh: `shared::setCmdVel(v, w)` (kèm số thứ tự và thời điểm nhận) |
| 5 | ESP32 lõi 1 | `src/control_task.cpp` (≤ 20 ms sau) | Đọc lệnh; máy trạng thái an toàn cho phép chạy; đổi `(v, w)` thành tốc độ 2 bánh (`toWheelSpeeds`) |
| 6 | ESP32 lõi 1 | `control_task.cpp` + `lib/amr_core/src/amr_pid.cpp` | PID mỗi bánh so tốc độ **đặt** với tốc độ **đo**, ra duty −1…+1 |
| 7 | ESP32 → driver | `src/motor_driver.cpp` → `setDuty()` | Đặt chân IN1/IN2 theo chiều, xuất PWM 20 kHz → TB6612 → motor quay |
| 8 | ESP32 (ngắt) | `src/encoders.cpp` → `isr()` | Mỗi cạnh tín hiệu A/B: tra bảng, cộng/trừ bộ đếm tick |
| 9 | ESP32 lõi 1 | `control_task.cpp` (chu kỳ sau) | Tick → góc và tốc độ bánh → `Odometry2D::update()` → vị trí (x, y, góc) → `shared::setRobotState()` |
| 10 | ESP32 lõi 1 | `microros_task.cpp` → `publishState()` (30 lần/giây) | Gửi `/odom`, `/joint_states`, `/tf` (odom → base_footprint), đóng dấu giờ ROS |
| 11 | Laptop | Agent → `robot_state_publisher` → RViz | Tính TF cho bánh xe từ URDF + `/joint_states`; RViz vẽ xe di chuyển |

Đường đi của **LiDAR**:

| # | Ở đâu | File | Chuyện gì xảy ra |
|---|---|---|---|
| 1 | ESP32 lõi 0 | `src/lidar_task.cpp` | Đọc UART2. **LDS-006:** `Lds006Parser` (`amr_lds006.cpp`) ghép 22 byte thành gói, kiểm tra tổng kiểm, mỗi gói 4 điểm → `lds006HandleFrame()`. X2/Camsense: thư viện LDS giải mã từng điểm → `onScanPoint()` |
| 2 | ESP32 lõi 0 | `lib/amr_core/src/amr_scan_packet.cpp` → `ScanAssembler` | Đổi góc sang quy ước ROS, xếp vào 360 ô, mỗi ô giữ điểm **gần nhất** |
| 3 | ESP32 lõi 0 | `lidar_task.cpp` → `finishScan()` | Hết một vòng: đóng gói "AMRL", gửi **1 gói UDP** tới laptop cổng 8889 |
| 4 | Laptop | `amr_lidar_bridge/bridge_node.py` | Luồng nhận UDP → `packet.decode()` → chọn dấu thời gian → `LaserScan` → `/scan` |
| 5 | Laptop | slam_toolbox / AMCL / costmap / RViz | Dùng `/scan` + TF `laser_frame` (từ URDF) |

## C.2. `firmware_esp32/` — chương trình ESP32

### `platformio.ini` — cấu hình build

| Mục | Ý nghĩa |
|---|---|
| `[env:esp32dev]` | Build cho ESP32 thật |
| `platform = espressif32 @ 6.13.0` | Bộ công cụ ESP32, ghim phiên bản (Arduino-ESP32 2.0.17) để build lần nào cũng giống nhau |
| `board_microros_distro = humble` | Thư viện micro-ROS build cho ROS 2 **Humble** (phải trùng laptop) |
| `board_microros_transport = wifi` | micro-ROS nói chuyện qua Wi-Fi UDP |
| `lib_deps` | 2 thư viện tải từ GitHub, ghim đúng phiên bản: `micro_ros_platformio`, `kaiaai/LDS` (đọc LiDAR) |
| `build_flags = -std=gnu++17 ...` | Chuẩn C++17; mức log nội bộ của Arduino |
| `[env:native]` | Build **trên laptop** để chạy unit test của `lib/amr_core` (`pio test -e native`) |

### `extra_packages/tf2_msgs/`

Bản build micro-ROS mặc định **không có** kiểu phiếu `tf2_msgs/TFMessage` (dùng cho `/tf`). Thư mục
này là gói gốc của ROS 2 Humble, đặt ở đây để micro-ROS build kèm. Đổi gì trong đây thì phải build
lại micro-ROS: `pio run -t clean_microros`.

### `include/secrets.h` — Wi-Fi và IP laptop

Nếu có `secrets_local.h` (Git bỏ qua) thì lấy giá trị trong đó; không thì dùng giá trị mẫu
`YOUR_WIFI_SSID`. Firmware in cảnh báo nếu bạn quên khai báo. `AGENT_PORT` mặc định 8888.

### `include/pinout.h` — chân nào nối với gì

Motor (GPIO 16, 17, 25, 26, 27, 32, 33), encoder (18, 19, 23, 4), LiDAR (RX 13, TX 14, PWM 15), LED
(2). Có cả thông số PWM: motor 20 kHz độ phân giải 10 bit (0–1023), kênh 0 và 1; LiDAR 10 kHz kênh 2.
Đầu file giải thích vì sao **tránh** các chân 0, 1, 3, 6–12, 36, 39.

### `include/robot_config.h` — mọi thông số

8 nhóm: (1) chọn LiDAR, (2) cơ khí và encoder, (3) giới hạn tốc độ, (4) PID, (5) vòng điều khiển và an
toàn, (6) tên ROS 2 (node, topic, frame, joint, phương sai odometry, chu kỳ đồng bộ giờ), (7) LiDAR → UDP,
(8) FreeRTOS (lõi và độ ưu tiên từng task, chu kỳ in log). Mỗi dòng có chú thích. Giải thích chi tiết
theo nhóm: [Buổi 02, mục 3.2](buoi02_firmware_nap_va_doc_log.md#32-ba-file-cấu-hình-trong-firmware_esp32include).

### `src/main.cpp` — điểm khởi đầu

`setup()` chạy theo thứ tự có chủ đích:

1. `control::init()` **trước tiên**: đưa motor về trạng thái an toàn (STBY thấp, PWM 0) và gắn ngắt
   encoder. Motor không bao giờ "giật" lúc vừa cấp điện.
2. Mở Serial (có bộ đệm 2 KB để việc in log không làm chậm các task khác), in cấu hình
   (`r=..., L=..., 1496 tick/vong, PID ...`).
3. Kiểm tra `AGENT_IP` hợp lệ.
4. Bật Wi-Fi: chế độ trạm (STA), **tắt tiết kiệm điện** (`setSleep(false)`), tự kết nối lại.
5. Khởi động 3 task: điều khiển, micro-ROS, LiDAR.

`loop()` (chạy 50 lần/giây trên lõi 1): cập nhật **LED** (`updateStatusLed`: nháy nhanh / chậm / sáng /
nháy kép), in **2 dòng `[STAT]`** mỗi giây (`printStatus`), và nếu mất Wi-Fi quá 15 giây thì chủ động
gọi `WiFi.reconnect()` (dự phòng cho vài trường hợp tự kết nối lại của thư viện không xử lý).

### `src/shared_state.h` / `.cpp` — "bảng tin" giữa các task

Các task chạy song song trên 2 lõi, nên không được đọc/ghi cùng một biến tuỳ tiện. File này định nghĩa
3 "phiếu" dùng chung và các hàm đọc/ghi có **khoá** (spinlock `portMUX`):

| Phiếu | Ai ghi | Ai đọc | Nội dung |
|---|---|---|---|
| `CmdVelSample` | micro-ROS | điều khiển | lệnh `v`, `w`, thời điểm nhận, số thứ tự |
| `RobotStateSample` | điều khiển | micro-ROS, `loop()` | vị trí, tốc độ, góc bánh, tick, duty, trạng thái |
| `LidarStats` | LiDAR | `loop()` | đang nhận không, tần số, số tia hợp lệ, số gói đã gửi/lỗi |

Thêm 2 cơ chế:

* **Nhịp tim** (`markLinkAlive`, `msSinceLinkAlive`): bao lâu rồi chưa nhận gói nào từ laptop. Task
  điều khiển dùng nó cho FAILSAFE (500 ms).
* **Giờ ROS** (`setRosTimeOffsetNs`, `toRosTimeNs`): độ lệch giữa đồng hồ ESP32 và đồng hồ laptop, để
  mọi dữ liệu gửi đi mang **giờ của laptop**.

### `src/control_task.cpp` — vòng điều khiển 50 Hz (quan trọng nhất)

Hàm `controlTask()` lặp mãi, mỗi 20 ms (dùng `vTaskDelayUntil` để chu kỳ đều, không trôi). Mỗi vòng có
**6 bước**, đánh số ngay trong code:

1. **Encoder → tốc độ bánh:** đọc tick, tính chênh lệch (`tickDelta`, đúng cả khi bộ đếm tràn), đổi ra
   radian, chia thời gian → tốc độ; lọc nhiễu bằng trung bình trượt (`WHEEL_VEL_FILTER_ALPHA`).
2. **Odometry:** `odom.update(quãng đường trái, quãng đường phải, L)`.
3. **Lệnh và máy trạng thái an toàn:** lệnh còn mới không (`CMD_VEL_TIMEOUT_MS`); laptop còn liên lạc
   không (`FAILSAFE_TIMEOUT_MS`); chuyển trạng thái FAILSAFE / IDLE / RUN / FAULT (sơ đồ:
   [Buổi 03, mục 3.3](buoi03_esp32_vao_ros2.md#33-máy-trạng-thái-an-toàn-control_taskcpp)).
4. **Tốc độ đặt từng bánh:** kẹp `v`, `w` theo giới hạn → `toWheelSpeeds` → `limitWheelSpeeds` (giữ đúng
   độ cong) → tốc độ quá nhỏ (< 0,1 rad/s) coi như 0 để motor không ù.
5. **PID → PWM**, kèm **phát hiện lỗi**: công suất ≥ 90% mà bánh gần như không quay quá 1 s (kẹt, mất
   encoder), hoặc quay **ngược** chiều lệnh quá 0,3 s (sai chiều motor/encoder) → FAULT, ngắt motor.
   Khi lệnh là 0 và bánh đã đứng: xoá PID, duty 0 (TB6612 tự phanh).
6. **Chia sẻ trạng thái** cho task micro-ROS và `loop()`.

`init()` khởi tạo motor và encoder; `start()` tạo task trên lõi `CONTROL_TASK_CORE` với ưu tiên cao
nhất.

### `src/encoders.cpp` / `.h` — đếm xung bằng ngắt

* `begin()`: bật điện trở kéo lên, ghi trạng thái A/B ban đầu, gắn **ngắt CHANGE** vào **cả 2 chân**.
* `isr()`: hàm ngắt, chạy mỗi khi A hoặc B đổi mức. Đọc **thẳng thanh ghi GPIO** (nhanh hơn
  `digitalRead`), tra bảng 2 bit cũ + 2 bit mới → +1 / −1 / lỗi.
* `count()`: số tick, đã áp dụng `ENCODER_*_INVERTED`. `errorCount()`: số lần mất cạnh (nên bằng 0).

Bài tập tự viết lại từ đầu: [hoc/bai09](../hoc/bai09_encoder/).

### `src/motor_driver.cpp` / `.h` — điều khiển TB6612

* `begin()`: STBY = 0 trước tiên (motor nghỉ), cấu hình PWM phần cứng LEDC.
* `setDuty(bên, duty)`: kẹp theo `MOTOR_MAX_DUTY`, áp dụng `MOTOR_*_INVERTED`, đặt IN1/IN2 theo dấu,
  PWM = |duty| × 1023, bật STBY.
* `brake()`: IN1 = IN2 = 1 → **phanh ngắn mạch** (dừng nhanh). `standby()`: STBY = 0 → **thả trôi**.
  FAILSAFE dùng cách nào tuỳ `FAILSAFE_BRAKE`.

Đầu file `.h` có **bảng chân lý** của TB6612.

### `src/microros_task.cpp` — kết nối ROS 2

Task chạy theo **máy trạng thái kết nối**:

```
 CHỜ WI-FI ──có Wi-Fi──► CHỜ AGENT ──ping trả lời──► TẠO ──ok──► ĐÃ KẾT NỐI
     ▲                    (ping 2 lần/giây)          │                │
     │                         ▲                     │ lỗi            │ im lặng > 1,5 s, hoặc
     │                         └───── HUỶ ◄──────────┘◄───────────────┘ đồng bộ giờ lỗi 3 lần
     └── mất Wi-Fi (từ bất kỳ trạng thái nào)
```

| Phần | Làm gì |
|---|---|
| `transportRead()` | Bọc hàm đọc UDP có sẵn của `micro_ros_platformio`: **mọi** gói nhận được (xác nhận, trả lời ping, dữ liệu) đều làm mới nhịp tim. Nhờ vậy Wi-Fi chỉ **trễ** không bị nhầm thành **mất** |
| `createEntities()` | Đặt `ROS_DOMAIN_ID`; **client key lấy từ địa chỉ MAC** (kết nối lại thì Agent thay phiên cũ, không sinh node trùng tên); tạo node `esp32_base`; `/odom` và `/tf` kiểu **reliable** (Nav2, tf2 yêu cầu), `/joint_states` kiểu **best effort** (robot_state_publisher dùng); nghe `/cmd_vel` kiểu **best effort** (Wi-Fi chập chờn thì không nhận bù lệnh cũ); giới hạn chờ xác nhận gói reliable 30 ms |
| `destroyEntities()` | Huỷ mọi thứ, không chờ Agent trả lời (Agent có thể đã mất) |
| `syncTime()` | Đồng bộ đồng hồ với Agent; mỗi 10 s khi ổn định, mỗi 1 s khi đang lỗi. Đồng thời là **phép thử phiên**: Agent khởi động lại vẫn trả lời ping nhưng không trả lời đồng bộ của phiên cũ |
| `publishState()` | Điền và gửi `/odom`, `/joint_states`, `/tf`; góc quay đổi sang quaternion (`qz = sin(yaw/2)`, `qw = cos(yaw/2)`) |
| `onCmdVel()` | Callback `/cmd_vel`: chỉ lưu lệnh, **không tính toán gì** (callback phải nhanh) |
| `initMessages()` | Chuẩn bị sẵn mọi phiếu một lần (cấp phát tĩnh, không xin bộ nhớ lúc chạy) |

Trạng thái ĐÃ KẾT NỐI lặp: (a) đồng bộ giờ khi tới hạn → (b) chờ nhận `/cmd_vel` tới lúc gửi kế tiếp
(1–20 ms) → (c) gửi trạng thái 30 lần/giây (chỉ khi đã có giờ ROS và có mẫu mới) → (d) ping Agent nếu
im lặng quá 100 ms → (e) im lặng quá 1,5 s thì huỷ và tạo lại.

Bài tập nền: [hoc/bai07](../hoc/bai07_microros_gui/) (publisher) và [hoc/bai08](../hoc/bai08_microros_nhan/)
(subscriber).

### `src/lidar_task.cpp` — LiDAR → UDP (lõi 0)

* Chọn driver theo `robot_config.h`: `LIDAR_LDS006` dùng driver riêng của dự án; `LIDAR_YDLIDAR_X2` /
  `LIDAR_CAMSENSE_X1` dùng thư viện kaiaai/LDS. Báo lỗi biên dịch nếu chọn 0 hoặc nhiều hơn 1 loại.
* Mỗi driver có 2 hàm: `driverInit()` (mở UART2, khởi động LiDAR) và `driverPoll()` (đọc dữ liệu đang
  có). `lidarTask()` gọi `driverInit()`, mở socket UDP **không chặn** (không bao giờ làm đứng task),
  rồi lặp `driverPoll()`.
* **LDS-006:** `driverInit()` gắn PWM 20 kHz vào GPIO 15 (gate MOSFET), đặt duty khởi động, gửi
  `startlds$`. `driverPoll()` đưa từng byte vào `Lds006Parser`; tốc độ chỉ lấy từ gói `A6..F3` và
  `FB` (`lds006SpeedSampleTrusted()`, theo driver STM32 của Aluminum-z: vài gói đầu/cuối vòng báo tốc độ
  kém tin cậy); gói `FB` (sai tốc độ) không có điểm đo; gói thường thì số thứ tự gói giảm (89 → 0) nghĩa là hết vòng → `finishScan()`, rồi thêm
  4 điểm vào `ScanAssembler`. Mỗi 50 ms đưa tốc độ mới nhất vào `Lds006SpeedController` để chỉnh duty;
  chưa có gói nào trong 2 s thì gửi lại `startlds$`.
* `serialRead()` (X2/Camsense): đọc UART theo khối 256 byte (nhanh hơn từng byte).

### `src/tools/lds006_test.cpp` — thử riêng LiDAR LDS-006

* Chương trình **riêng**, không thuộc firmware chính: `platformio.ini` cho env `esp32dev` bỏ qua thư mục
  `src/tools/`, còn env `lds006_test` chỉ build file này. Nạp: `pio run -e lds006_test -t upload`.
* Chuyển từ driver STM32F407 của Aluminum-z: UART2 có ngắt → `Serial2` đọc trong `loop()`; PWM TIM9
  10 kHz → LEDC 20 kHz GPIO 15; `pid.c` → `Lds006SpeedController`; vẽ LCD → in Serial mỗi giây.
  Dùng lại `Lds006Parser` (có kiểm tra checksum, bản STM32 thì không) và thêm `Lds006StillParser` cho gói
  "đứng yên" `5A A5 <mm big-endian>` mà LiDAR gửi khi chưa quay.
* Phím trong Serial monitor: `+`/`-` đặt duty tay, `a` bật/tắt tự điều tốc, `0` dừng, `s`/`$`/`x` gửi
  lệnh, `d` in 360 tia, `h` in byte thô. Hướng dẫn: Buổi 05 cuối mục 4.5.
* `onScanPoint()`: mỗi điểm thêm vào `ScanAssembler`; điểm đầu tiên của vòng mới → `finishScan()`.
* `finishScan()`: bỏ vòng đầu (bắt đầu giữa chừng) và vòng có thời gian bất thường (< 0,05 s hoặc
  > 1 s); đóng gói kèm giờ ROS lúc bắt đầu vòng; `sendto` 1 gói UDP.
* Mỗi 200 ms cập nhật `LidarStats`; báo `Chua nhan duoc du lieu` sau 3 s nếu chưa có điểm nào.
* `motorPin()` (X2/Camsense): điều khiển chân tốc độ motor của LiDAR (nếu có nối).

### `src/app_log.h`

Macro `APP_LOG(tag, ...)` in một dòng `[millis][TAG] nội dung`. Các tag: `MAIN`, `UROS`, `CTRL`,
`LIDAR`, `STAT`.

### `lib/amr_core/src/` — toán thuần, có unit test

| File | Nội dung |
|---|---|
| `amr_pid.h/.cpp` | `PidController::update(đặt, đo, dt)`. P theo sai số; I cộng dồn có **chống tích luỹ quá đà** (kẹp, và khi đầu ra đã bão hoà thì I chỉ tăng tới đúng mức chạm biên); D tính trên **giá trị đo** (không giật khi đổi lệnh) và lọc thông thấp. Đầu vào hỏng (NaN, dt ≤ 0) thì giữ đầu ra cũ |
| `amr_diff_drive.h/.cpp` | `DiffDriveKinematics` (`toWheelSpeeds`, `toBodyTwist`); `limitWheelSpeeds` (co 2 bánh cùng tỉ lệ); `normalizeAngle`; `Odometry2D::update`: tích phân **cung tròn chính xác**, gần đi thẳng thì dùng Runge-Kutta bậc 2 |
| `amr_quadrature.h` | Bảng giải mã 16 ô nén trong một số 32 bit; `tickDelta` (chịu tràn số); `ticksToRadians` |
| `amr_lds006.h/.cpp` | LDS-006: `lds006DecodeFrame` (gói 22 byte, tổng kiểm), `Lds006Parser` (ghép byte, bắt lại đầu gói khi lệch), `Lds006RevolutionDetector` (phát hiện hết vòng), `Lds006SpeedController` (PI giữ tốc độ motor quét, chống bão hoà). Đầu file `.h` có **bảng định dạng gói** |
| `amr_scan_packet.h/.cpp` | `ScanAssembler` (gom điểm vào N ô, đổi chiều quay, bù góc lắp, lọc tầm đo, giữ điểm gần nhất); `encodeScanPacket` / `decodeScanPacket`. Đầu file `.h` có **bảng định dạng gói** từng byte |

### `test/` — 56 unit test chạy trên laptop

| Bộ | Số test | Kiểm tra |
|---|---|---|
| `test_kinematics` | 15 | động học thuận/nghịch, giới hạn tốc độ, odometry (đi thẳng, quay tại chỗ, cung tròn, vòng khép kín), chuỗi tick → odometry so với lời giải toán học |
| `test_pid` | 15 | từng thành phần P/I/D, kẹp, chống tích luỹ, đổi tham số không giật, vòng kín với mô hình motor JGA25 |
| `test_quadrature` | 6 | bảng giải mã, nảy cạnh, mất cạnh, 1 vòng = 1496 tick, tràn bộ đếm |
| `test_scan_packet` | 10 | gom tia, bố cục header từng byte, đóng gói/giải mã, gói hỏng, gói do bộ mã hoá Python tạo |
| `test_lds006` | 10 | giải mã gói LDS-006, tổng kiểm, bắt lại đầu gói, 1 vòng = 360 tia, bộ PI điều tốc motor quét, cửa sổ gói lấy speed, gói "đứng yên" `5A A5` |

Chạy: `cd firmware_esp32 && pio test -e native`. Chạy một bộ: `pio test -e native -f test_pid`.

### `tools/lidar_udp_monitor.py`

Nghe UDP 8889 và in các vòng quét **không cần ROS**. Dùng khi nghi ngờ phần ROS: nếu công cụ này nhận
được gói thì ESP32 và mạng đều ổn.

```bash
python3 ~/esp32-4wd-amr-ros2-humble/firmware_esp32/tools/lidar_udp_monitor.py --count 5
```

(Tắt `bringup.launch.py` trước, vì cổng 8889 chỉ một chương trình nghe được.)

## C.3. `ros2_ws/` — phần laptop

### `micro_ros_agent.repos`

Danh sách mã nguồn cần tải bằng `vcs import` để build micro-ROS Agent (Humble không có gói cài sẵn):
`micro-ROS-Agent` và `micro_ros_msgs`, nhánh `humble`.

### Gói `amr_description` — mô hình robot

| File | Nội dung |
|---|---|
| `package.xml`, `CMakeLists.txt` | Khai báo gói, phụ thuộc; cài các thư mục `launch`, `meshes`, `rviz`, `urdf` |
| `urdf/amr_3wd.urdf.xacro` | Mô hình: tham số `xacro:arg` (bánh, LiDAR, `use_meshes`), `property` (thân, bánh mắt trâu), macro tính quán tính (hộp, trụ, cầu), macro `drive_wheel` dùng chung cho 2 bánh, các link và joint. Tự báo lỗi nếu LiDAR thấp hơn nóc xe. Giải thích: [Buổi 04](buoi04_mo_hinh_xe.md) |
| `launch/display.launch.py` | Chạy `xacro` → `robot_state_publisher`; `preview:=true` thêm thanh trượt và TF `odom` tĩnh; mở RViz |
| `rviz/robot_view.rviz` | Cấu hình RViz: Grid, RobotModel, TF, LaserScan (`/scan`), Odometry (`/odom`); Fixed Frame `odom` |
| `meshes/*.stl`, `scripts/stl_tool.py` | Hình 3D (mẫu hoặc từ FreeCAD) và công cụ kiểm tra STL. Xem [ros2_ws/docs/FREECAD_URDF.md](../ros2_ws/docs/FREECAD_URDF.md) |
| `test/test_urdf.py` | 13 test: cây TF, kích thước, quán tính hợp lệ, mỗi link một màu, chế độ mesh |

### Gói `amr_lidar_bridge` — LiDAR UDP → `/scan`

| File | Nội dung |
|---|---|
| `setup.py`, `setup.cfg`, `resource/` | Gói Python; tạo lệnh `ros2 run amr_lidar_bridge lidar_bridge` |
| `amr_lidar_bridge/packet.py` | `decode()` kiểm tra từng trường (magic `AMRL`, phiên bản, độ dài khớp số tia, góc hợp lệ), trả về `ScanPacket`; `encode()` đóng gói giống firmware (dùng cho test). **Không phụ thuộc ROS** |
| `amr_lidar_bridge/bridge_node.py` | Node `lidar_bridge`: đọc tham số; tạo publisher `/scan` (reliable); mở socket UDP; **luồng riêng** nhận gói (không chặn ROS); `select_stamp_ns()` chọn giờ ESP32 (nếu đã đồng bộ và lệch < 1 s) hoặc giờ nhận gói; `scan_to_msg()` đổi sang `LaserScan` (tia không phản hồi = vô cực); đếm gói mất theo số thứ tự; mỗi giây kiểm tra sức khoẻ và cảnh báo |
| `config/lidar_bridge.yaml` | Tham số: cổng, `frame_id`, dùng giờ ESP32 hay không, lọc IP nguồn... (bảng đầy đủ trong `ros2_ws/README.md`) |
| `launch/lidar_bridge.launch.py` | Chạy riêng bridge (bình thường không cần, `bringup.launch.py` đã chạy) |
| `test/` | Giải mã gói (cả gói mẫu `fixtures/scan_ydlidar_x2_v1.bin` do **chính code C++ của firmware** tạo, gói "vàng" dùng chung với firmware, gói ngẫu nhiên, mọi kiểu gói hỏng); đổi sang `LaserScan`; node nhận UDP thật; kiểm tra định dạng code (flake8, pep257) |

### Gói `amr_bringup` — khởi động hệ thống

| File | Nội dung |
|---|---|
| `launch/bringup.launch.py` | Agent (`agent:=auto` dùng gói ROS nếu có, không thì Docker; `ros`, `docker`, `none`); với Docker, tự dừng container khi tắt; node `lidar_bridge`; gọi `display.launch.py` (RViz, URDF). Tham số: `agent_port`, `lidar_port`, `rviz`, `use_meshes`... |
| `launch/slam.launch.py` | `bringup` (tắt RViz của nó) + `async_slam_toolbox_node` + RViz `slam.rviz` |
| `launch/slam_handheld.launch.py` | Vẽ bản đồ **cầm tay** ([Buổi 06](buoi06_slam_cam_tay.md)): LiDAR bridge + URDF + `joint_state_publisher` + TF `odom → base_footprint` đứng yên + slam_toolbox (`mapper_params_handheld.yaml`) + RViz `slam_handheld.rviz`. **Không** chạy Agent |
| `launch/navigation.launch.py` | `bringup` + định vị (`map_server` + AMCL từ bản đồ; báo lỗi rõ và dừng nếu không thấy file bản đồ; hoặc `slam:=true` dùng slam_toolbox) + Nav2 (`navigation_launch.py` của gói `nav2_bringup`) + RViz `navigation.rviz` |
| `config/mapper_params_online_async.yaml` | Tham số slam_toolbox ([Buổi 13](buoi13_slam_ve_ban_do.md#33-file-của-dự-án-dùng-trong-buổi-này)) |
| `config/mapper_params_handheld.yaml` | Như trên, khác 4 dòng cho chế độ cầm tay ([Buổi 06](buoi06_slam_cam_tay.md#34-file-của-dự-án-dùng-trong-buổi-này)) |
| `config/nav2_params.yaml` | Tham số Nav2, các khối: `amcl`, `bt_navigator`, `controller_server` (Regulated Pure Pursuit), `local_costmap`, `global_costmap`, `map_server`, `map_saver`, `planner_server` (NavFn), `smoother_server`, `behavior_server`, `waypoint_follower`, `velocity_smoother`. Đầu file tóm tắt các lựa chọn cho Wi-Fi ([Buổi 14](buoi14_nav2_tu_dan_duong.md#33-file-của-dự-án-dùng-trong-buổi-này)) |
| `rviz/slam.rviz`, `rviz/navigation.rviz` | Cấu hình RViz (Fixed Frame `map`; bản đồ, costmap, đường đi, nút đặt vị trí và đích) |
| `scripts/calibrate_odom.py` | Công cụ hiệu chỉnh odometry: `OdomTracker` cộng dồn quãng đường và góc (tính cả nhiều vòng); `corrected_wheel_radius`, `corrected_wheel_separation`; đọc giá trị mặc định từ URDF ([Buổi 11](buoi11_hieu_chinh_odometry.md)) |
| `test/test_bringup_config.py` | Các launch file nạp được, không rò tham số; tham số Nav2 hợp với Wi-Fi; `robot_radius` phủ thân xe; tham số SLAM; **thông số khớp firmware** |
| `test/test_naming_consistency.py` | **Tên topic và frame thống nhất** giữa firmware ↔ URDF ↔ bridge ↔ slam_toolbox ↔ Nav2 ↔ RViz |
| `test/test_calibrate_odom.py` | Toán của công cụ hiệu chỉnh, mô phỏng sai số thật |

## C.4. Kiểm thử tự động và CI

* **Trên laptop:** `pio test -e native` (56 test firmware) và `colcon test` (87 test ROS).
* **Trên GitHub** (`.github/workflows/ci.yml`), mỗi lần đẩy code:
  * job `firmware`: cài PlatformIO, chạy 56 test, **build firmware ESP32** thật (cả chương trình thử `lds006_test`);
  * job `ros2`: trong môi trường Ubuntu 22.04 + ROS 2 Humble, chạy đúng các bước của Buổi 01 (`vcs
    import`, `rosdep`, `colcon build`, `colcon test`).

Dấu tích xanh trên GitHub nghĩa là cả hai đều qua.

## C.5. Muốn sửa X thì mở file nào

| Muốn | File | Tham số |
|---|---|---|
| Đổi Wi-Fi, IP laptop | `firmware_esp32/include/secrets_local.h` | `WIFI_SSID`, `WIFI_PASSWORD`, `AGENT_IP` |
| Đổi chân nối | `firmware_esp32/include/pinout.h` | `PIN_*` |
| Kích thước bánh | `robot_config.h` **và** xacro | `WHEEL_RADIUS_M`, `WHEEL_SEPARATION_M` / `wheel_radius`, `wheel_separation` |
| Motor khác loại | `robot_config.h` | `ENCODER_PPR`, `MAX_WHEEL_SPEED_RAD_S`, `MOTOR_MAX_DUTY` |
| Chiều motor, encoder | `robot_config.h` | `MOTOR_*_INVERTED`, `ENCODER_*_INVERTED` |
| Tốc độ tối đa (mọi chế độ) | `robot_config.h` | `MAX_LINEAR_VEL_MPS`, `MAX_ANGULAR_VEL_RAD_S` |
| Tốc độ khi Nav2 tự đi | `nav2_params.yaml` | `desired_linear_vel`; `velocity_smoother` → `max_velocity` |
| PID | `robot_config.h` | `PID_KP`, `PID_KI`, `PID_KD` |
| Thời gian an toàn | `robot_config.h` | `FAILSAFE_TIMEOUT_MS`, `CMD_VEL_TIMEOUT_MS`, `FAILSAFE_BRAKE` |
| Loại LiDAR | `robot_config.h` | `LIDAR_LDS006` / `LIDAR_YDLIDAR_X2` / `LIDAR_CAMSENSE_X1` |
| Tốc độ quay LDS-006 | `robot_config.h` | `LDS006_TARGET_SPEED`, `LDS006_MOTOR_CONTROL` |
| Hướng LiDAR | `robot_config.h` | `LIDAR_ANGLE_CLOCKWISE`, `LIDAR_YAW_OFFSET_DEG` |
| Vị trí LiDAR trên xe | xacro | `lidar_height`, `lidar_x` |
| Kích thước xe với Nav2 | `nav2_params.yaml` | `robot_radius` (2 chỗ), `inflation_radius` (2 chỗ) |
| Độ chi tiết bản đồ | `mapper_params_online_async.yaml` | `resolution` |
| Cổng UDP | `secrets.h` / `robot_config.h` **và** lệnh launch | `AGENT_PORT`, `LIDAR_UDP_PORT` / `agent_port:=`, `lidar_port:=` |
| Nhiều robot cùng mạng | `robot_config.h` + laptop | `ROS_DOMAIN_ID` (firmware) và `export ROS_DOMAIN_ID=...` (laptop); `allowed_source_ip` trong `lidar_bridge.yaml` |
| Tắt log `[STAT]` | `robot_config.h` | `STATUS_PRINT_PERIOD_MS 0` |
| Hình 3D của xe | `amr_description/meshes/` | chạy với `use_meshes:=true` |

Sửa file `.h` thì **nạp lại firmware**. Sửa file `.yaml`, `.xacro`, `.py` trên laptop thì **chạy lại lệnh
launch** (đã build `--symlink-install` nên không cần build lại). Sau khi sửa, chạy `colcon test` để
chắc không làm lệch tên hay thông số giữa các phần.
