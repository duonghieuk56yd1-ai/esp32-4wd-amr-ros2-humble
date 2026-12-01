# Buổi 02 — Firmware: hiểu, cấu hình, nạp và đọc log

## 1. Mục tiêu

* Hiểu firmware ESP32 của dự án gồm những phần nào, và **3 file cấu hình** chứa gì.
* Nạp firmware vào ESP32, đọc được **log Serial** và **đèn LED**. Đây là hai "cửa sổ" dò lỗi quan
  trọng nhất của robot.

## 2. Chuẩn bị

* Đã xong Buổi 01.
* ESP32 DevKit, cáp USB **có truyền dữ liệu**.
* Laptop kết nối vào Wi-Fi **2.4 GHz** mà robot sẽ dùng.

## 3. Hiểu dự án

### 3.1. Firmware chạy 3 việc song song trên 2 lõi CPU

ESP32 có **2 lõi CPU**. Firmware dùng **FreeRTOS** (hệ điều hành mini có sẵn trong ESP32) để chia
thành 3 **task**. Mỗi task giống một chương trình `loop()` riêng, chạy song song:

| Task | File | Lõi | Ưu tiên | Làm gì | Bao lâu một lần |
|---|---|---|---|---|---|
| **Điều khiển** | `src/control_task.cpp` | 1 | cao nhất (10) | đọc encoder → tính tốc độ → PID → xuất PWM cho motor; tính odometry; an toàn (FAILSAFE/FAULT) | 50 lần/giây |
| **micro-ROS** | `src/microros_task.cpp` | 1 | 5 | kết nối Wi-Fi + Agent; nhận `/cmd_vel`; gửi `/odom`, `/joint_states`, `/tf` | 30 lần/giây |
| **LiDAR** | `src/lidar_task.cpp` | 0 | 4 | đọc LiDAR qua cổng UART; gom thành vòng quét; gửi UDP cổng 8889 | mỗi vòng quét |

`src/main.cpp` khởi động 3 task này, rồi lo đèn LED và in log trạng thái mỗi giây.

**Vì sao task điều khiển ưu tiên cao nhất?** Nếu Wi-Fi chậm, cùng lắm `/odom` tới trễ một chút. Còn
nếu PID chạy trễ, motor sẽ giật hoặc vọt ga. Việc nào ảnh hưởng trực tiếp tới chuyển động thì được
ưu tiên trước.

Hai task trao đổi dữ liệu qua `src/shared_state.h`: task micro-ROS ghi lệnh `/cmd_vel` vào, task
điều khiển đọc ra; task điều khiển ghi vị trí và tốc độ, task micro-ROS đọc để gửi lên laptop.

### 3.2. Ba file cấu hình trong `firmware_esp32/include/`

**`secrets.h`: Wi-Fi và IP laptop.** Bạn **không sửa file này**, mà tạo `secrets_local.h` (Git bỏ
qua, nên mật khẩu không lên GitHub):

| Tên | Nghĩa |
|---|---|
| `WIFI_SSID`, `WIFI_PASSWORD` | Wi-Fi 2.4 GHz robot sẽ vào |
| `AGENT_IP` | **IP của laptop**: nơi ESP32 gửi mọi dữ liệu (cả micro-ROS lẫn LiDAR) |
| `AGENT_PORT` | 8888 (mặc định, để nguyên) |

**`pinout.h`: chân nào nối với gì.** Buổi này chưa đấu gì nên chỉ cần đọc lướt. Các chân đã chọn để
tránh chân "nguy hiểm" của ESP32 (chân flash, chân quyết định chế độ khởi động...).

**`robot_config.h`: mọi thông số của robot.** Các nhóm chính:

| Nhóm | Ví dụ | Dùng ở buổi |
|---|---|---|
| 1. Chọn LiDAR | `#define LIDAR_LDS006` | 05 |
| 2. Cơ khí & encoder | `WHEEL_RADIUS_M 0.0325f`, `ENCODER_PPR 374`, `*_INVERTED` | 09, 11 |
| 3. Giới hạn tốc độ | `MAX_LINEAR_VEL_MPS 0.40f` | 10 |
| 4. PID | `PID_KP`, `PID_KI` | 10 |
| 5. An toàn | `FAILSAFE_TIMEOUT_MS 500`, `CMD_VEL_TIMEOUT_MS 500` | 03, 10 |
| 6. ROS 2 | tên node `esp32_base`, tên topic, tên joint | 03 |
| 7. LiDAR → UDP | cổng 8889, `LIDAR_ANGLE_CLOCKWISE`, điều tốc LDS-006 | 05, 12 |

Mỗi lần sửa một trong 3 file này, **phải nạp lại** firmware thì ESP32 mới biết.

### 3.3. Hai "cửa sổ" nhìn vào ESP32

**Đèn LED xanh (GPIO 2)**, nhìn là biết ngay, không cần laptop:

| LED | Nghĩa |
|---|---|
| Nháy **nhanh** (5 lần/giây) | Đang vào Wi-Fi |
| Nháy **chậm** (1 lần/giây) | Có Wi-Fi, đang chờ Agent trên laptop |
| **Sáng liên tục** | Đã kết nối Agent, mọi thứ bình thường |
| Nháy **kép** | Lỗi động cơ (FAULT) |

**Log Serial**: mỗi giây ESP32 in 2 dòng `[STAT]` tóm tắt **toàn bộ** trạng thái:

```
[STAT] wifi=OK rssi=-52 agent=ON link=8ms state=IDLE cmd=(0.00,0.00) wL=0.00/0.00 wR=0.00/0.00 rad/s duty=(0.00,0.00) tick=(0,0) encErr=(0,0)
[STAT] odom=(0.000 m, 0.000 m, 0.0 deg) v=0.00 w=0.00 | lidar=OK 4.3Hz valid=310 sent=120 sendErr=0 decErr=0 lspd=22580 lduty=0.31 | stack(c/u/l)=... heap=...
```

| Mục | Nghĩa | Bình thường |
|---|---|---|
| `wifi`, `rssi` | có Wi-Fi không; độ mạnh sóng (dBm) | `OK`, lớn hơn −70 |
| `agent`, `link` | đã kết nối Agent chưa; bao lâu từ gói tin cuối của laptop | `ON`, dưới ~100 ms |
| `state` | trạng thái lái: `FAILSAFE` (khoá), `IDLE` (đứng), `RUN` (đang chạy), `FAULT` (lỗi) | xem Buổi 03 |
| `cmd=(v,w)` | lệnh `/cmd_vel` đang nhận: m/s, rad/s | |
| `wL=đo/đặt` | tốc độ bánh trái **đo được** / **mong muốn** (rad/s) | đo bám theo đặt (Buổi 10) |
| `duty` | công suất PWM đang cấp cho mỗi motor (−1…+1) | |
| `tick` | số đếm encoder mỗi bánh | tăng khi bánh lăn tới |
| `encErr` | số lần encoder bị nhiễu, mất cạnh | 0 |
| `odom` | xe ở đâu theo ESP32 tính (x, y, góc) | |
| `lidar` | có dữ liệu LiDAR không, tần số | `OK` (khi có LiDAR) |
| `lspd`, `lduty` | LDS-006: tốc độ LiDAR tự báo; duty ESP32 cấp cho motor quét (Buổi 05) | quanh 22600; 0,25–0,45 |

**Khi hỏi lỗi, luôn gửi kèm 2 dòng `[STAT]` này.** Chúng nói được hầu hết vấn đề.

## 4. Làm

### 4.1. Lấy IP laptop

```bash
hostname -I
```

Chọn địa chỉ của mạng Wi-Fi (dạng `192.168.x.x` hoặc `10.x.x.x`). Bỏ qua `172.17.x.x` (Docker).
**Ghi vào sổ tay.**

> Nên đặt **IP cố định** cho laptop trong trang quản trị router (mục "DHCP reservation" hoặc
> "Static lease"). Nếu IP laptop đổi, ESP32 sẽ gửi nhầm chỗ, và phải nạp lại firmware.

### 4.2. Tạo `secrets_local.h`

```bash
cd ~/esp32-4wd-amr-ros2-humble/firmware_esp32
```

```bash
gedit include/secrets_local.h
```

Gõ (thay bằng thông tin **của bạn**), rồi lưu:

```c
#define WIFI_SSID     "TenWiFi_2.4GHz"
#define WIFI_PASSWORD "MatKhauWiFi"
#define AGENT_IP      "192.168.1.100"
```

Tên Wi-Fi phân biệt chữ HOA/thường.

### 4.3. Chọn LiDAR

Mở `include/robot_config.h`, nhóm 1. Mặc định là **LDS-006** (`#define LIDAR_LDS006`). Nếu bạn dùng
YDLIDAR X2 hoặc Camsense X1, thêm `//` trước dòng LDS-006 và xoá `//` trước dòng của LiDAR bạn có.
Chưa có LiDAR thì cứ để mặc định, Buổi 05 sẽ dùng tới.

### 4.4. Build

```bash
pio run
```

**Lần đầu 5–10 phút**: PlatformIO tải bộ biên dịch cho ESP32 và build thư viện micro-ROS. Cuối cùng
phải thấy `[SUCCESS]` và dòng RAM/Flash đã dùng.

### 4.5. Nạp

Cắm ESP32. Kiểm tra laptop nhận board:

```bash
ls /dev/ttyUSB*
```

```bash
pio run -t upload
```

Nếu kẹt ở `Connecting....`, **giữ nút BOOT** trên board cho tới khi thấy `Writing at 0x...`.

### 4.6. Đọc log

```bash
pio device monitor
```

Nhấn nút **EN** trên board để xem log từ lúc khởi động. Thoát bằng `Ctrl+C`.

## 5. Kết quả đúng

```
[MAIN] ESP32 2WD AMR | micro-ROS Humble qua Wi-Fi UDP | LiDAR: LDS-006
[UROS] Wi-Fi OK: IP 192.168.1.123, RSSI -52 dBm -> tim agent 192.168.1.100:8888
[LIDAR] Chua nhan duoc du lieu: kiem tra TX LiDAR -> GPIO16, GPIO17 -> RX LiDAR (thu dao 2 day), nguon 5V, motor co quay
[STAT] wifi=OK rssi=-52 agent=-- link=-1ms state=FAILSAFE ...
```

* `Wi-Fi OK: IP ...`: ESP32 đã vào mạng. **Ghi IP ESP32 và RSSI vào sổ tay.**
* Dòng `[LIDAR] Chua nhan duoc du lieu`: **bình thường**, vì chưa có LiDAR.
* `agent=--`, `state=FAILSAFE`, LED nháy chậm: **đúng**, vì chưa bật Agent trên laptop (Buổi 03).

Thử từ laptop (thay bằng IP ESP32):

```bash
ping -c 10 192.168.1.123
```

`0% packet loss`, thời gian trung bình (`avg`) dưới 20 ms là tốt.

## 6. Kiểm tra cuối buổi

- [ ] `pio run -t upload` báo `[SUCCESS]`
- [ ] Log có `Wi-Fi OK`, RSSI lớn hơn −70 dBm
- [ ] LED nháy chậm
- [ ] Ping ESP32 không mất gói
- [ ] Giải thích được 3 task của firmware làm gì, và đọc được các mục trong dòng `[STAT]`

## 7. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| Không có `/dev/ttyUSB0` | Cáp chỉ sạc; `brltty` chưa gỡ (Buổi 01, 4.6) |
| `Permission denied` cổng USB | Chưa vào nhóm `dialout` hoặc chưa đăng xuất/đăng nhập lại |
| `could not open port ... busy` | Serial Monitor đang mở ở terminal khác: `Ctrl+C` ở đó trước khi nạp |
| LED nháy nhanh mãi, không có `Wi-Fi OK` | Đọc dòng `[WIFI] Chua vao duoc ... (ma N)`: `khong thay mang` = sai tên hoặc mạng chỉ phát 5 GHz (kiểm tra: `nmcli -f SSID,CHAN,FREQ device wifi list`, cần dòng 24xx MHz); `bi tu choi` = sai mật khẩu. Mạng "Khách" cũng không dùng được |
| Log có `LOI: AGENT_IP ... khong hop le`; dòng `[STAT]` có `stack(c/u/l)=.../0/0` | `AGENT_IP` phải là **đúng một** IP. `hostname -I` in nhiều địa chỉ, chỉ chép địa chỉ Wi-Fi: `"192.168.110.170"`, không phải `"192.168.110.170 172.17.0.1"` |
| Build lỗi `secrets_local.h` hoặc `AGENT_IP` | Sai cú pháp: mỗi dòng `#define TEN "giá trị"`, có ngoặc kép |
| Ping không trả lời | Laptop và ESP32 khác mạng; router bật "AP isolation" (chặn thiết bị nói chuyện với nhau) |

> Muốn hiểu sâu hơn: [hoc/bai01](../hoc/bai01_nhay_led/) (nạp code, Serial),
> [hoc/bai02](../hoc/bai02_millis/) (làm nhiều việc cùng lúc), [hoc/bai03](../hoc/bai03_wifi/) (Wi-Fi, IP).

## 8. Ghi vào sổ tay

IP laptop, IP ESP32, RSSI tại chỗ robot sẽ chạy.

**Buổi sau:** [Buổi 03 — ESP32 vào ROS 2](buoi03_esp32_vao_ros2.md)
