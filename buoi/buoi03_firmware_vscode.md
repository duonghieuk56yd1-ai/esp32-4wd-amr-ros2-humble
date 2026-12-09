# Buổi 03 — Firmware: cấu hình, nạp bằng VS Code và đọc log

## 1. Mục tiêu

* Hiểu firmware ESP32 gồm những phần nào, và **3 file cấu hình** chứa gì.
* Nạp firmware bằng **VS Code + PlatformIO**, đọc được **log Serial** và **đèn LED**: hai "cửa sổ" dò
  lỗi quan trọng nhất của robot.
* Thấy trong log: Wi-Fi vào được, LiDAR có dữ liệu (`lidar=OK`, `lspd`).

## 2. Chuẩn bị

* Xong Buổi 01 (VS Code + extension PlatformIO IDE) và Buổi 02 (đo điện xong).
* Cáp USB **có truyền dữ liệu**. Xe **kê bánh**.
* Laptop vào Wi-Fi **2.4 GHz** mà robot sẽ dùng.

### Các nút VS Code dùng trong mọi buổi

Mở thư mục: **File → Open Folder…** → chọn `~/esp32-4wd-amr-ros2-humble/firmware_esp32` (thư mục có
file `platformio.ini`). Thanh **dưới cùng** của VS Code có:

| Nút | Làm gì |
|---|---|
| `env:esp32dev` | chọn chương trình sẽ nạp. Luôn để **esp32dev** (firmware chính) trừ khi bài bảo khác |
| ✓ **Build** | biên dịch, kiểm tra lỗi |
| → **Upload** | biên dịch + nạp vào ESP32 |
| 🔌 **Serial Monitor** | xem log. Thoát: bấm vào khung Terminal rồi **Ctrl+C** (hoặc biểu tượng thùng rác) |

**Lấy code mới nhất** (panel **Source Control**, biểu tượng nhánh cây bên trái):

1. Có sửa file (ví dụ `robot_config.h`) → bấm **…** → **Stash** (cất tạm thay đổi).
2. **…** → **Pull, Push → Pull from…** → `origin` → nhánh `claude/sweet-einstein-i4f24j`.
3. **…** → **Stash → Pop Stash** để lấy lại thay đổi của bạn.

Lệnh ROS gõ trong **Terminal của VS Code** (**Ctrl+`**).

## 3. Hiểu dự án

### 3.1. Firmware chạy 3 việc song song trên 2 lõi CPU

| Task | File | Lõi | Ưu tiên | Làm gì | Bao lâu một lần |
|---|---|---|---|---|---|
| **Điều khiển** | `src/control_task.cpp` | 1 | cao nhất (10) | đọc encoder → tốc độ → PID → PWM cho L298N; odometry; an toàn (FAILSAFE/FAULT) | 50 lần/giây |
| **micro-ROS** | `src/microros_task.cpp` | 1 | 5 | Wi-Fi + Agent; nhận `/cmd_vel`; gửi `/odom`, `/joint_states`, `/tf` | 30 lần/giây |
| **LiDAR** | `src/lidar_task.cpp` | 0 | 4 | đọc LDS-006 qua UART; gom vòng quét; gửi UDP cổng 8889 | mỗi vòng quét |

`src/main.cpp` khởi động 3 task, lo đèn LED và in log trạng thái mỗi giây. Task điều khiển ưu tiên cao
nhất vì PID trễ là motor giật; còn Wi-Fi chậm thì chỉ `/odom` tới trễ một chút.

### 3.2. Ba file cấu hình trong `firmware_esp32/include/`

**`secrets.h`: Wi-Fi và IP laptop.** Không sửa file này, mà tạo `secrets_local.h` (Git bỏ qua, mật
khẩu không lên GitHub):

| Tên | Nghĩa |
|---|---|
| `WIFI_SSID`, `WIFI_PASSWORD` | Wi-Fi 2.4 GHz robot sẽ vào |
| `AGENT_IP` | **IP của laptop**: nơi ESP32 gửi mọi dữ liệu |

**`pinout.h`: chân nào nối với gì.** Khớp đúng bảng Buổi 02: L298N IN1–IN4 = D32, D33, D26, D27;
encoder D18/D19 (trái), D16/D17 (phải, in RX2/TX2 trên board); LiDAR D13 (nghe), D14 (gửi); LED D2.

**`robot_config.h`: thông số robot.**

| Nhóm | Ví dụ | Dùng ở buổi |
|---|---|---|
| 1. Cơ khí & encoder | `WHEEL_RADIUS_M 0.055f`, `WHEEL_SEPARATION_M 0.200f`, `ENCODER_PPR 374`, `*_INVERTED` | 05, 08 |
| 2. Giới hạn tốc độ | `MAX_LINEAR_VEL_MPS 0.40f` | 06 |
| 3. PID | `PID_KP`, `PID_KI` | 06 |
| 4. An toàn | `FAILSAFE_TIMEOUT_MS 500`, `CMD_VEL_TIMEOUT_MS 500` | 04 |
| 5. ROS 2 | tên node `esp32_base`, topic, joint | 04 |
| 6. LiDAR → UDP | cổng 8889, `LIDAR_YAW_OFFSET_DEG`, `LIDAR_ANGLE_CLOCKWISE` | 09 |

Sửa một trong 3 file này thì **phải Upload lại**.

### 3.3. Hai "cửa sổ" nhìn vào ESP32

**Đèn LED xanh (GPIO 2):**

| LED | Nghĩa |
|---|---|
| Nháy **nhanh** (5 lần/giây) | Đang vào Wi-Fi |
| Nháy **chậm** (1 lần/giây) | Có Wi-Fi, chờ Agent trên laptop |
| **Sáng liên tục** | Đã kết nối Agent, bình thường |
| Nháy **kép** | Lỗi động cơ (FAULT) |

**Log Serial**: mỗi giây 2 dòng `[STAT]`:

```
[STAT] wifi=OK rssi=-52 agent=ON link=8ms state=IDLE cmd=(0.00,0.00) wL=0.00/0.00 wR=0.00/0.00 rad/s duty=(0.00,0.00) tick=(0,0) encErr=(0,0)
[STAT] odom=(0.000 m, 0.000 m, 0.0 deg) v=0.00 w=0.00 | lidar=OK 4.8Hz valid=310 sent=120 sendErr=0 decErr=0 lspd=29900 | stack(c/u/l)=... heap=...
```

| Mục | Nghĩa | Bình thường |
|---|---|---|
| `wifi`, `rssi` | có Wi-Fi không; độ mạnh sóng (dBm) | `OK`, lớn hơn −70 |
| `agent`, `link` | đã kết nối Agent chưa; bao lâu từ gói cuối của laptop | `ON`, dưới ~100 ms |
| `state` | `FAILSAFE` (khoá), `IDLE` (đứng), `RUN` (chạy), `FAULT` (lỗi) | Buổi 04 |
| `cmd=(v,w)` | lệnh `/cmd_vel` đang nhận: m/s, rad/s | |
| `wL=đo/đặt` | tốc độ bánh trái **đo** / **mong muốn** (rad/s) | đo bám đặt (Buổi 06) |
| `duty` | công suất PWM cấp cho mỗi motor (−1…+1) | |
| `tick` | số đếm encoder | tăng khi bánh lăn tới (Buổi 05) |
| `encErr` | số lần encoder nhiễu | 0 |
| `odom` | xe ở đâu theo ESP32 (x, y, góc) | |
| `lidar` | có dữ liệu LiDAR không, số vòng/giây | `OK`, 4–5 Hz |
| `lspd` | tốc độ quay LiDAR tự báo (≈ vòng/phút × 100) | ổn định, khoảng 22000–30000 |

**Khi hỏi lỗi, luôn gửi kèm 2 dòng `[STAT]`.**

## 4. Làm

### 4.1. Lấy IP laptop

Terminal VS Code (**Ctrl+`**):

```bash
hostname -I
```

Chọn địa chỉ mạng Wi-Fi (`192.168.x.x` hoặc `10.x.x.x`), bỏ `172.17.x.x` (Docker). **Ghi sổ tay.**
Nên đặt **IP cố định** cho laptop trong router (DHCP reservation): IP đổi thì phải nạp lại firmware.

### 4.2. Tạo `secrets_local.h`

Trong VS Code, cột **Explorer** bên trái: chuột phải thư mục `include` → **New File** → gõ
`secrets_local.h`. Dán nội dung (thay bằng thông tin **của bạn**), **Ctrl+S** lưu:

```c
#define WIFI_SSID     "TenWiFi_2.4GHz"
#define WIFI_PASSWORD "MatKhauWiFi"
#define AGENT_IP      "192.168.1.100"
```

Tên Wi-Fi phân biệt chữ HOA/thường. `AGENT_IP` chỉ **một** địa chỉ.

### 4.3. Build

Thanh dưới: `env:esp32dev` → **✓ Build**. **Lần đầu 5–10 phút** (tải bộ biên dịch, build micro-ROS).
Cuối phải thấy `[SUCCESS]`.

### 4.4. Upload

Cắm USB ESP32, bật công tắc pin (để LiDAR và motor có điện). Bấm **→ Upload**. Kẹt ở
`Connecting....` thì **giữ nút BOOT** trên board tới khi thấy `Writing at 0x...`.

Đóng Serial Monitor trước khi Upload (cổng bị chiếm thì báo `FAILED`).

### 4.5. Đọc log

Bấm **🔌 Serial Monitor**, rồi nhấn nút **EN** trên board để xem từ lúc khởi động.

## 5. Kết quả đúng

```
[MAIN] ESP32 2WD AMR | micro-ROS Humble qua Wi-Fi UDP | LiDAR: LDS-006
[MAIN] r=0.0550 m, L=0.200 m, 1496 tick/vong | PID ...
[LIDAR] LDS-006 @ 115200 baud (RX GPIO13, TX GPIO14), gui "startlds$"
[UROS] Wi-Fi OK: IP 192.168.1.123, RSSI -52 dBm -> tim agent 192.168.1.100:8888
[STAT] wifi=OK rssi=-52 agent=-- link=-1ms state=FAILSAFE ...
[STAT] ... | lidar=OK 4.8Hz valid=300 ... lspd=29900 | ...
```

* `Wi-Fi OK: IP ...`: **ghi IP ESP32 và RSSI vào sổ tay.**
* `lidar=OK`, `lspd` có số ổn định: LiDAR chạy tốt. Chưa có → [Buổi 09, mục 6](buoi09_lidar.md#6-nếu-sai).
* `agent=--`, `state=FAILSAFE`, LED nháy chậm: **đúng**, chưa bật Agent (Buổi 04).

Thử từ laptop (thay bằng IP ESP32): `ping -c 10 192.168.1.123` → `0% packet loss`, `avg` dưới 20 ms.

## 6. Kiểm tra cuối buổi

- [ ] Upload báo `[SUCCESS]`
- [ ] Log có `Wi-Fi OK`, RSSI lớn hơn −70 dBm; LED nháy chậm
- [ ] `[STAT]` có `lidar=OK` và `lspd` ổn định
- [ ] Ping ESP32 không mất gói
- [ ] Giải thích được 3 task làm gì; đọc được các mục `[STAT]`

## 7. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| Upload không thấy cổng | Cáp chỉ sạc; `brltty` chưa gỡ; chưa vào nhóm `dialout` (Buổi 01, 4.6) |
| `could not open port ... busy` | Serial Monitor đang mở: đóng (thùng rác) rồi Upload |
| LED nháy nhanh mãi | Đọc `[WIFI] Chua vao duoc ...`: `khong thay mang` = sai tên hoặc mạng 5 GHz; `bi tu choi` = sai mật khẩu |
| Log `LOI: AGENT_IP ... khong hop le` | `AGENT_IP` phải là **đúng một** IP, có ngoặc kép |
| Build lỗi `secrets_local.h` | Sai cú pháp: mỗi dòng `#define TEN "giá trị"` |
| ESP32 không khởi động, lặp `flash read err` | Dây LiDAR đang ở **D12**: chuyển sang D14 (Buổi 02, 3.5) |
| `lidar=--`, log `Chua nhan duoc du lieu` | Đổi chỗ 2 dây xanh của LiDAR (tắt điện trước); xem Buổi 09 |
| Ping không trả lời | Laptop và ESP32 khác mạng; router bật "AP isolation" |

## 8. Ghi vào sổ tay

IP laptop, IP ESP32, RSSI tại chỗ robot chạy, `lspd` khi ổn định.

**Buổi sau:** [Buổi 04 — ESP32 vào ROS 2](buoi04_esp32_vao_ros2.md)
