# Robot tự hành ESP32 + LiDAR · micro-ROS · ROS 2 Humble qua Wi-Fi — Cẩm nang A–Z

Robot vi sai 3 bánh: **2 bánh chủ động Ø110 mm có encoder** (driver **L298N**) và **1 bánh mắt trâu
phía trước**, LiDAR 2D **LDS-006** (bản 4 dây). ESP32 nói chuyện với Laptop
**hoàn toàn không dây qua Wi-Fi UDP**; Laptop chạy ROS 2 Humble để hiển thị 3D, quét bản đồ (SLAM) và
tự dẫn đường tránh vật cản (Nav2).

Xe đã lắp xong phần cứng. Thứ tự làm việc: **kiểm tra dây/nguồn → cài phần mềm → nạp firmware (VS
Code) → Bước 1 → Bước 2 → Bước 3 → Bước 4**.

> **Bắt đầu từ đây → [Lộ trình 12 buổi](buoi/README.md)**: đi từ xe đã lắp xong tới robot tự vẽ
> bản đồ và tự dẫn đường. Mỗi buổi làm một phần của **chính dự án này**, giải thích đúng những file
> và tham số đang dùng, có kết quả cần thấy, bảng xử lý lỗi và sổ tay ghi số liệu. Kèm 4 phụ lục:
> [linh kiện của xe](buoi/phu_luc_a_mua_linh_kien.md), [kỹ năng cơ bản](buoi/phu_luc_b_ky_nang_co_ban.md)
> (terminal, đo, hàn), [đọc hiểu mã nguồn](buoi/phu_luc_c_doc_hieu_ma_nguon.md),
> [từ điển thuật ngữ](buoi/phu_luc_d_tu_dien_thuat_ngu.md). Cẩm nang dưới đây là phần **tra cứu** cho
> các buổi đó.
>
> Tuỳ chọn: [hoc/](hoc/) gồm 11 bài tập nhỏ tách rời (nháy LED, UDP, micro-ROS...) để hiểu sâu từng
> khái niệm; [docs/GIAI_DOAN_1_ESP32_LAPTOP.md](docs/GIAI_DOAN_1_ESP32_LAPTOP.md) là bản gọn của
> Buổi 01, 03, 04.

## Mục lục

0. [Tổng quan hệ thống](#0-tổng-quan-hệ-thống)
1. [Linh kiện & dụng cụ](#1-linh-kiện--dụng-cụ)
2. [Sơ đồ cấp nguồn](#2-sơ-đồ-cấp-nguồn-pin-3s--l298n--buck-5-v)
3. [Bảng nối dây chi tiết](#3-bảng-nối-dây-chi-tiết)
4. [Cài phần mềm trên Laptop Ubuntu 22.04](#4-cài-phần-mềm-trên-laptop-ubuntu-2204)
5. [Cấu hình & nạp firmware ESP32](#5-cấu-hình--nạp-firmware-esp32)
6. [Bước 1 — Kết nối Wi-Fi & xem xe 3D trên RViz2](#6-bước-1--kết-nối-wi-fi--xem-xe-3d-trên-rviz2)
7. [Bước 2 — Chạy thử động cơ bằng bàn phím & hiệu chỉnh Odometry](#7-bước-2--chạy-thử-động-cơ-bằng-bàn-phím--hiệu-chỉnh-odometry)
8. [Bước 3 — Quét bản đồ bằng SLAM](#8-bước-3--quét-bản-đồ-bằng-slam)
9. [Bước 4 — Nav2 tự động dẫn đường, tránh vật cản](#9-bước-4--nav2-tự-động-dẫn-đường-tránh-vật-cản)
10. [Xử lý sự cố](#10-xử-lý-sự-cố)
11. [Kiểm thử tự động & CI](#11-kiểm-thử-tự-động--ci)
12. [Cấu trúc repo & tài liệu chi tiết](#12-cấu-trúc-repo--tài-liệu-chi-tiết)

---

## 0. Tổng quan hệ thống

```
        ROBOT (ESP32-WROOM-32)                            LAPTOP (Ubuntu 22.04 + ROS 2 Humble)
 ┌──────────────────────────────────────┐   Wi-Fi    ┌───────────────────────────────────────────┐
 │ Core 1: encoder → PID 50 Hz → L298N  │  2.4 GHz   │ micro-ROS agent  UDP 8888                 │
 │         odometry · failsafe          │◄──────────►│   ⇄ /cmd_vel  /odom  /joint_states  /tf    │
 │ Core 1: micro-ROS node "esp32_base"  │            │ amr_lidar_bridge UDP 8889 → /scan          │
 │ Core 0: LiDAR (Serial2) → gói UDP    │            │ robot_state_publisher · RViz2             │
 └──────────────────────────────────────┘            │ slam_toolbox (bản đồ) · Nav2 (dẫn đường)  │
                                                     └───────────────────────────────────────────┘
```

| Topic / TF | Kiểu | Ai phát | Tần số |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | bàn phím (teleop) hoặc Nav2 → ESP32 | khi có lệnh |
| `/odom` | `nav_msgs/Odometry` | ESP32 | 30 Hz |
| `/joint_states` | `sensor_msgs/JointState` (`left_wheel_joint`, `right_wheel_joint`) | ESP32 | 30 Hz |
| `/tf` `odom → base_footprint` | `tf2_msgs/TFMessage` | ESP32 | 30 Hz |
| `/scan` (`frame_id = laser_frame`) | `sensor_msgs/LaserScan` | `amr_lidar_bridge` | ~4–5 Hz |
| `/tf` `base_footprint → base_link → bánh xe, laser_frame` | URDF | `robot_state_publisher` | 30 Hz |
| `/tf` `map → odom` | | slam_toolbox (Bước 3) hoặc AMCL (Bước 4) | |

---

## 1. Linh kiện & dụng cụ

| Linh kiện | SL | Ghi chú |
|---|---|---|
| ESP32 DevKit V1 (ESP32-WROOM-32) + **đế mở rộng** có cột G-V-S | 1 | board PlatformIO `esp32dev`; jumper cột V đặt **3.3V** |
| Driver **L298N** | 1 | **giữ 3 jumper** (5V-EN, ENA, ENB); chỉ nối IN1–IN4 |
| Motor DC 12 V có encoder Hall, hộp số 1:34 | 2 | 11 xung/vòng motor × 34 = **374 xung/vòng bánh** |
| Bánh xe **Ø110 mm** | 2 | tâm 2 bánh cách **200 mm** |
| Bánh mắt trâu | 1 | 180 mm trước trục bánh |
| LiDAR **LDS-006** bản 4 dây + 2 điện trở 1 kΩ | 1 | UART 115200, 5 V; motor quét nối sẵn bên trong |
| Pin **3S** (đầy 12,6 V, cạn 9,9 V) | 1 | |
| Mạch hạ áp (buck) chỉnh **5,0–5,1 V**, ≥ 2 A | 1 | cho ESP32 (VIN) + LiDAR |
| Cầu chì 5 A + đế, công tắc ≥ 5 A | 1 | |
| 2 tầng mica (mặt trên 75 mm và 130 mm), cột đồng M3 | | |
| Đồng hồ vạn năng, thước dây, băng dính đánh dấu sàn | | |

Chi tiết và khi cần thay: [Phụ lục A](buoi/phu_luc_a_mua_linh_kien.md).

---

## 2. Sơ đồ cấp nguồn (pin 3S → L298N + buck 5 V)

```
 Pin 3S (+) ──[cầu chì 5 A]──[công tắc]──┬──► L298N  cọc 12V
                                         └──► Buck   IN+
 Pin 3S (−) ─────────────────────────────────► L298N  cọc GND ──► Buck IN−

 Buck OUT+ (5,0 V) ──┬──► ESP32 VIN
                     └──► LiDAR dây đỏ
 Buck OUT− ──────────────► ESP32 G
 L298N cọc 5V: để trống
```

1. **Chỉnh buck 5,0–5,1 V trước** khi nối ESP32 (buck mới thường để sẵn áp cao).
2. **Không bao giờ** nối 5 V vào chân **3V3** của ESP32.
3. **Mọi GND chung**: pin −, L298N, buck, ESP32, LiDAR, encoder.
4. Encoder lấy **3,3 V** từ cột V của đế (jumper 3.3V): tín hiệu A/B bằng áp nguồn encoder, mà chân
   ESP32 chỉ chịu 3,3 V.

Các bước đo trước khi bật: [Buổi 02, mục 4](buoi/buoi02_kiem_tra_xe_da_lap.md#4-đo-theo-thứ-tự-5-bước).

---

## 3. Bảng nối dây chi tiết

Sơ đồ trực quan: <https://claude.ai/artifact/FhRZbSpnSi4Efttw7vyPNb>. Chân khai báo trong
[`firmware_esp32/include/pinout.h`](firmware_esp32/include/pinout.h).

### 3.1. ESP32 ↔ L298N (giữ jumper ENA/ENB)

| ESP32 | L298N | Chức năng |
|---|---|---|
| GPIO 32 | IN1 | motor TRÁI (PWM khi tiến) |
| GPIO 33 | IN2 | motor TRÁI (PWM khi lùi) |
| GPIO 26 | IN3 | motor PHẢI (PWM khi tiến) |
| GPIO 27 | IN4 | motor PHẢI (PWM khi lùi) |

OUT1/OUT2 → motor trái, OUT3/OUT4 → motor phải. IN1 = PWM, IN2 = 0 → tiến; IN1 = 0, IN2 = PWM → lùi;
cả hai 0 → phanh. PWM 20 kHz, 10 bit.

### 3.2. Encoder ↔ ESP32 (cột G-V-S của đế, V = 3,3 V)

| Dây encoder | Bánh TRÁI | Bánh PHẢI |
|---|---|---|
| Đen (GND) | G | G |
| Xanh dương (VCC) | V (3,3 V) | V (3,3 V) |
| Vàng (A) | GPIO 18 | GPIO 16 (RX2) |
| Cam (B) | GPIO 19 | GPIO 17 (TX2) |

### 3.3. LiDAR LDS-006 ↔ ESP32 (Serial2, 115200 baud)

| Dây LiDAR | Nối tới |
|---|---|
| Đỏ (5 V) | Buck OUT+ |
| Đen (GND) | G |
| Xanh lá (TX của LiDAR) | 1 kΩ → GPIO 13 (ESP32 nghe) |
| Xanh dương (RX của LiDAR) | 1 kΩ → GPIO 14 (ESP32 gửi `startlds$`) |

**Không nối LiDAR vào GPIO 12** (chân strapping: bị kéo cao lúc khởi động thì ESP32 không chạy, xem
[Buổi 09 mục 6](buoi/buoi09_lidar.md#6-nếu-sai)).

### 3.4. Tra cứu theo chân ESP32

| Chân | Nối | | Chân | Nối |
|---|---|---|---|---|
| VIN | Buck OUT+ 5 V | | GPIO 18 | Encoder TRÁI A |
| G | GND chung | | GPIO 19 | Encoder TRÁI B |
| GPIO 2 | LED trạng thái (trên board) | | GPIO 16 (RX2) | Encoder PHẢI A |
| GPIO 17 (TX2) | Encoder PHẢI B | | GPIO 26 | L298N IN3 |
| GPIO 12 | **không dùng** (strapping) | | GPIO 27 | L298N IN4 |
| GPIO 13 | LiDAR TX (ESP32 nghe) | | GPIO 32 | L298N IN1 |
| GPIO 14 | LiDAR RX (ESP32 gửi) | | GPIO 33 | L298N IN2 |

---

## 4. Cài phần mềm trên Laptop Ubuntu 22.04

### 4.1. ROS 2 Humble (theo hướng dẫn chính thức docs.ros.org)

Locale UTF-8:

```bash
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

Thêm kho apt của ROS 2:

```bash
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

Cài ROS 2 Humble Desktop + công cụ phát triển. **Phải `apt upgrade` trước** (Ubuntu 22.04 mới cài
có thể bị gỡ nhầm gói hệ thống `systemd`/`udev` nếu bỏ qua bước này):

```bash
sudo apt update
sudo apt upgrade
sudo apt install ros-humble-desktop ros-dev-tools
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 4.2. Nav2, slam_toolbox, teleop và các gói cần thiết

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-teleop-twist-keyboard ros-humble-xacro ros-humble-joint-state-publisher-gui \
  ros-humble-tf2-tools git
```

### 4.3. Tải mã nguồn, build workspace và micro-ROS Agent

micro-ROS Agent cho Humble không có gói apt → build từ mã nguồn ngay trong workspace (file
[`ros2_ws/micro_ros_agent.repos`](ros2_ws/micro_ros_agent.repos); lần build đầu mất 3–5 phút và tải
thêm Micro-XRCE-DDS-Agent từ GitHub):

```bash
cd ~
git clone https://github.com/duonghieuk56yd1-ai/esp32-4wd-amr-ros2-humble.git
cd ~/esp32-4wd-amr-ros2-humble/ros2_ws
vcs import src < micro_ros_agent.repos
```

```bash
sudo rosdep init   # chỉ lần đầu trên máy; báo "already exists" thì bỏ qua
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

```bash
colcon build --symlink-install
echo "source ~/esp32-4wd-amr-ros2-humble/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

Kiểm tra: `ros2 pkg list | grep -E "amr_|micro_ros_agent"` phải thấy `amr_bringup`,
`amr_description`, `amr_lidar_bridge`, `micro_ros_agent`.

> Không muốn build agent? Bỏ lệnh `vcs import` và cài Docker
> (`sudo apt install docker.io && sudo usermod -aG docker $USER`, đăng xuất/đăng nhập lại):
> `bringup.launch.py` tự chạy image `microros/micro-ros-agent:humble` khi không có gói agent.

### 4.4. Mở tường lửa `ufw` cho UDP 8888 & 8889

```bash
sudo ufw allow 8888/udp comment 'micro-ROS agent'
sudo ufw allow 8889/udp comment 'AMR LiDAR'
sudo ufw status
```

(ufw đang tắt thì lệnh chỉ lưu luật — vẫn nên chạy để khi bật ufw không bị chặn.)

### 4.5. Wi-Fi cho robot

* ESP32 **chỉ chạy Wi-Fi 2.4 GHz**. Không dùng mạng "Khách/Guest" (chặn thiết bị nói chuyện với nhau).
* **Tắt tiết kiệm điện Wi-Fi của Laptop** — nếu bật, gói tin tới Laptop có thể trễ 100–300 ms, robot
  dễ báo mất kết nối. Cài `iw` nếu chưa có (`sudo apt install iw`), xem tên card Wi-Fi bằng
  `nmcli device` (dòng `wifi`, ví dụ `wlo1`), rồi:

  ```bash
  sudo iw dev wlo1 set power_save off
  ```

  Tắt vĩnh viễn:

  ```bash
  printf '[connection]\nwifi.powersave = 2\n' | sudo tee /etc/NetworkManager/conf.d/wifi-powersave-off.conf
  sudo systemctl restart NetworkManager
  ```

* Không có router? Cho Laptop phát Wi-Fi 2.4 GHz (`band bg`; Laptop sẽ có IP `10.42.0.1` →
  `AGENT_IP "10.42.0.1"`; card Wi-Fi thường không vừa phát vừa bắt mạng khác):

  ```bash
  nmcli device wifi hotspot ifname wlo1 band bg ssid AMR-NET password amr12345
  ```

### 4.6. PlatformIO (nạp firmware cho ESP32)

Cách 1 — VS Code + extension **PlatformIO IDE**. Cách 2 — dòng lệnh:

```bash
sudo apt install -y python3-venv python3-pip git cmake curl
curl -fsSL -o /tmp/get-platformio.py https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py
python3 /tmp/get-platformio.py
echo 'export PATH="$PATH:$HOME/.platformio/penv/bin"' >> ~/.bashrc
source ~/.bashrc
```

Quyền truy cập cổng USB-Serial (CP210x / CH340) — sau đó **đăng xuất rồi đăng nhập lại**:

```bash
curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core/develop/platformio/assets/system/99-platformio-udev.rules | sudo tee /etc/udev/rules.d/99-platformio-udev.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -a -G dialout,plugdev $USER
sudo apt remove -y brltty   # brltty của Ubuntu 22.04 hay "cướp" cổng CH340 → mất /dev/ttyUSB0
```

---

## 5. Cấu hình & nạp firmware ESP32

### 5.1. Lấy IP của Laptop

```bash
hostname -I
```

Ví dụ `192.168.1.100`. Nên đặt **IP cố định** cho Laptop (DHCP reservation trong router), vì ESP32
gửi cả micro-ROS lẫn LiDAR tới đúng IP này.

### 5.2. Khai báo Wi-Fi (không lộ mật khẩu khi push Git)

Tạo file `firmware_esp32/include/secrets_local.h` (đã nằm trong `.gitignore`):

```bash
cd ~/esp32-4wd-amr-ros2-humble/firmware_esp32
cat > include/secrets_local.h <<'EOF'
#define WIFI_SSID     "TenWiFi_2.4GHz"
#define WIFI_PASSWORD "MatKhauWiFi"
#define AGENT_IP      "192.168.1.100"
EOF
```

`AGENT_PORT` mặc định 8888 (trong [`secrets.h`](firmware_esp32/include/secrets.h)).

### 5.3. Thông số robot — `include/robot_config.h`

`WHEEL_RADIUS_M 0.055`, `WHEEL_SEPARATION_M 0.200`, `ENCODER_PPR 374`, `PID_KP/KI/KD`, giới hạn vận tốc
(`MAX_LINEAR_VEL_MPS 0.40`, `MAX_ANGULAR_VEL_RAD_S 3.0`), `FAILSAFE_TIMEOUT_MS 500`,
`CMD_VEL_TIMEOUT_MS 500`, đảo chiều motor/encoder, hướng LiDAR (`LIDAR_ANGLE_CLOCKWISE`,
`LIDAR_YAW_OFFSET_DEG`)…

### 5.4. Build & nạp

Cắm ESP32 vào Laptop bằng cáp USB (nên tắt công tắc pin khi nạp lần đầu):

```bash
cd ~/esp32-4wd-amr-ros2-humble/firmware_esp32
pio run
```

Lần đầu mất 5–10 phút (tải toolchain + build thư viện micro-ROS), các lần sau vài giây.

```bash
pio run -t upload
```

Nếu báo `Failed to connect to ESP32`: giữ nút **BOOT** trên board khi dòng `Connecting....` hiện ra.

```bash
pio device monitor
```

(Thoát bằng `Ctrl+C`.) Log mẫu khi mọi thứ đúng:

```
[     52][MAIN] ESP32 2WD AMR | micro-ROS Humble qua Wi-Fi UDP | LiDAR: LDS-006
[   2310][UROS] Wi-Fi OK: IP 192.168.1.123, RSSI -52 dBm -> tim agent 192.168.1.100:8888
[   2890][UROS] Da ket noi micro-ROS agent (node 'esp32_base', client key 0x1A2B3C4D)
[   2960][UROS] Dong bo thoi gian voi agent OK
[   3000][STAT] wifi=OK rssi=-52 agent=ON link=8ms state=FAILSAFE cmd=(0.00,0.00) ...
[   3000][STAT] odom=(0.000 m, 0.000 m, 0.0 deg) v=0.00 w=0.00 | lidar=OK 4.3Hz valid=310 ... lspd=29900 ...
```

`state=FAILSAFE` lúc mới bật là **bình thường**: motor chỉ được phép chạy sau khi nhận lệnh
`/cmd_vel` đầu tiên.

| LED xanh (GPIO 2) | Ý nghĩa |
|---|---|
| Nháy nhanh | Đang kết nối Wi-Fi (sai SSID/mật khẩu, Wi-Fi 5 GHz, `AGENT_IP` sai định dạng) |
| Nháy chậm | Có Wi-Fi, đang chờ micro-ROS agent trên Laptop |
| Sáng liên tục | Đã kết nối agent |
| Nháy kép | `FAULT` động cơ (xem Bước 2) |

---

## 6. Bước 1 — Kết nối Wi-Fi & xem xe 3D trên RViz2

**1.1. Xem mô hình 3D khi chưa có robot** (kiểm tra cài đặt ROS):

```bash
ros2 launch amr_description display.launch.py preview:=true
```

RViz2 hiện xe xanh dương, 2 bánh đen, bánh mắt trâu bạc, LiDAR đỏ/đen trên nóc; kéo thanh trượt
`left_wheel_joint` thấy bánh quay. Đóng lại bằng `Ctrl+C`.

> Muốn xe trong RViz giống hệt xe thật? Vẽ thân, bánh và LiDAR bằng **FreeCAD**, xuất STL rồi thêm
> `use_meshes:=true` vào mọi lệnh launch. Xem [ros2_ws/docs/FREECAD_URDF.md](ros2_ws/docs/FREECAD_URDF.md).

**1.2. Bật robot** (kê 2 bánh khỏi mặt đất), chờ LED **nháy chậm** (đã có Wi-Fi).

**1.3. Chạy toàn bộ phần Laptop** (micro-ROS agent UDP 8888 + LiDAR bridge UDP 8889 + URDF + RViz2):

```bash
ros2 launch amr_bringup bringup.launch.py
```

Vài giây sau LED **sáng liên tục**, terminal agent in `session established`, `lidar_bridge` in
`Nhận LiDAR LDS-006 từ 192.168.1.123: 360 tia, 4.3 Hz…`.

**1.4. Kiểm tra** (mở terminal mới):

```bash
ros2 topic list
```

Phải có `/cmd_vel /joint_states /odom /scan /tf /tf_static /robot_description`.

```bash
ros2 topic hz /odom
```

≈ 30 Hz. Với LiDAR: `ros2 topic hz /scan` ≈ 4–5 Hz.

```bash
ros2 run tf2_tools view_frames
```

Tạo `frames_*.pdf`: cây `odom → base_footprint → base_link → left/right_wheel_link, caster_wheel_link,
laser_frame` phải liền mạch.

**1.5. Trên RViz2** (Fixed Frame `odom`): thấy xe 3D, các chấm đỏ của LiDAR bao quanh đúng hình dạng
phòng (phía trước xe = trục X đỏ). **Xoay tay một bánh về phía trước** → vạch vàng trên bánh 3D quay
theo cùng chiều. Đưa tay lại gần phía trước LiDAR → chấm đỏ xuất hiện phía trước xe 3D.

**1.6. Chất lượng Wi-Fi**: ping IP của ESP32 (in trong log `Wi-Fi OK: IP …`):

```bash
ping -c 20 192.168.1.123
```

Trễ trung bình nên < 20 ms, không mất gói; RSSI trong log nên > −70 dBm.

---

## 7. Bước 2 — Chạy thử động cơ bằng bàn phím & hiệu chỉnh Odometry

Giữ `bringup.launch.py` chạy ở terminal 1. Robot vẫn **kê bánh khỏi mặt đất** cho tới mục 2.3.

**2.1. Chiều encoder.** Mở log Serial (`pio device monitor`, hoặc xem `ros2 topic echo /joint_states`).
Xoay tay từng bánh **về phía trước** → `tick` (và `position`) của bánh đó phải **tăng**. Nếu giảm, đổi
`ENCODER_LEFT_INVERTED` / `ENCODER_RIGHT_INVERTED` (0 ↔ 1) trong `robot_config.h`, nạp lại
(`pio run -t upload`). `encErr` phải đứng yên ở 0.

**2.2. Chiều motor.** Gửi lệnh tiến chậm liên tục 10 Hz (`Ctrl+C` để dừng):

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

Cả 2 bánh phải lăn **về phía trước**. Bánh nào quay ngược → đổi `MOTOR_LEFT_INVERTED` /
`MOTOR_RIGHT_INVERTED`. Nếu motor và encoder lệch chiều nhau, firmware tự ngắt và báo
`FAULT: banh ... quay NGUOC chieu lenh` (LED nháy kép); sửa xong gửi `/cmd_vel` = 0 để xoá lỗi.

**2.3. Lái bằng bàn phím** (đặt robot xuống sàn, khu vực trống):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.8
```

| Phím | Tác dụng |
|---|---|
| `i` / `,` | tiến / lùi |
| `j` / `l` | quay trái / phải tại chỗ |
| `u` `o` `m` `.` | đi cong |
| `k` (hoặc phím bất kỳ khác) | dừng |
| `q` / `z` | tăng / giảm 10 % mọi tốc độ |

**Nhấn GIỮ phím** để xe chạy liên tục: teleop chỉ gửi lệnh khi có phím, còn firmware tự dừng xe nếu
**0.5 s** không có lệnh mới (`CMD_VEL_TIMEOUT_MS`, an toàn khi Laptop treo). Xe có thể khựng nhẹ
~0.5 s đầu khi giữ phím (độ trễ lặp phím của bàn phím) — bình thường.

**Kiểm tra failsafe**: đang chạy, tắt Wi-Fi Laptop → motor phải ngắt trong 0.5 s (log `FAILSAFE`).
Bật lại Wi-Fi, firmware tự kết nối lại; xe chỉ chạy tiếp khi có lệnh **mới**.

**2.4. PID (thường không cần chỉnh).** Trong log Serial `wL=đo/đặt wR=đo/đặt` (rad/s): giá trị đo
phải bám giá trị đặt trong ~0.3 s. Bám chậm → tăng `PID_KP`; dao động → giảm `PID_KP`; còn sai lệch
lâu dài → tăng `PID_KI`.

**2.5. Hiệu chỉnh Odometry** — dùng công cụ `calibrate_odom` (in quãng đường và góc quay theo
`/odom`, rồi tính thông số mới):

*a) Bán kính bánh (đi thẳng).* Dán băng dính đánh dấu vị trí xuất phát (ví dụ mép trước xe).
Terminal 2:

```bash
ros2 run amr_bringup calibrate_odom
```

Terminal 3 — đi thẳng 0.1 m/s trong 10 s (≈ 1 m) rồi tự dừng:

```bash
ros2 topic pub -r 10 -t 100 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

Đo **quãng đường thật** bằng thước (cùng điểm mốc trên xe), về terminal 2 nhấn `Ctrl+C`, nhập số đo
(m). Công cụ in `WHEEL_RADIUS_M mới = r × thật / odom`.

*b) Khoảng cách 2 bánh (quay tại chỗ, làm SAU khi đã sửa bán kính).* Dán vạch mốc thẳng hướng mũi xe.
Chạy lại `calibrate_odom`, quay ≈ 5 vòng:

```bash
ros2 topic pub -r 10 -t 630 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
```

Dùng teleop nhấp `j`/`l` để mũi xe trùng đúng vạch mốc, đếm **số vòng thật** (ví dụ 5), `Ctrl+C` ở
terminal 2 và nhập 5. Công cụ in `WHEEL_SEPARATION_M mới = L × vòng_odom / vòng_thật`.

*c) Cập nhật* — sửa **cả hai** nơi cho khớp (test tự động sẽ báo nếu lệch):

| File | Dòng |
|---|---|
| `firmware_esp32/include/robot_config.h` | `#define WHEEL_RADIUS_M ...f` · `#define WHEEL_SEPARATION_M ...f` |
| `ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro` | `<xacro:arg name="wheel_radius" default="..."/>` · `wheel_separation` |

Nạp lại firmware (`pio run -t upload`), khởi động lại `bringup.launch.py`, đo lại cho tới khi sai số
< 2 %. Tốt: đi thẳng 1 m sai < 2 cm, quay 5 vòng sai < 10°.

---

## 8. Bước 3 — Quét bản đồ bằng SLAM

Tắt `bringup.launch.py` ở Bước 1–2 (`Ctrl+C`), rồi chạy (lệnh này đã gồm agent + LiDAR + URDF):

```bash
ros2 launch amr_bringup slam.launch.py
```

RViz2 mở `slam.rviz` (Fixed Frame `map`). Terminal khác, lái chậm:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.5
```

Mẹo để bản đồ đẹp:

* Đi chậm (≤ 0.2 m/s), **quay chậm** (LiDAR chỉ 5–7 vòng/s), dừng một chút ở các góc phòng.
* Đi dọc tường, đi hết các phòng, cuối cùng **quay về điểm xuất phát** để slam_toolbox "đóng vòng".
* Tránh kính, gương, vật đen bóng (LiDAR không thấy).

Lưu bản đồ khi đã ưng ý (tên khớp mặc định của Bước 4):

```bash
mkdir -p ~/maps && ros2 run nav2_map_server map_saver_cli -f ~/maps/amr_map
```

Được `~/maps/amr_map.pgm` (ảnh) + `~/maps/amr_map.yaml`. **Ghi nhớ vị trí & hướng xuất phát** của xe:
đó là gốc bản đồ, Bước 4 sẽ đặt xe về đúng chỗ này.

---

## 9. Bước 4 — Nav2 tự động dẫn đường, tránh vật cản

Đặt xe về **đúng điểm và hướng xuất phát lúc quét bản đồ**, rồi:

```bash
ros2 launch amr_bringup navigation.launch.py
```

(Bản đồ khác: thêm `map:=/đường/dẫn/ban_do.yaml`.) Trong RViz2 (`navigation.rviz`):

1. Chấm đỏ LiDAR phải **trùng tường trên bản đồ**. Nếu lệch: bấm **2D Pose Estimate**, nhấn-kéo tại
   vị trí thật của xe theo hướng mũi xe.
2. Bấm **Nav2 Goal** (hoặc **2D Goal Pose**), nhấn-kéo tại điểm đích → Nav2 vẽ đường (xanh) và xe tự
   chạy tới (tối đa 0.25 m/s), lệch hướng > 45° thì quay tại chỗ trước.
3. **Thử tránh vật cản**: đặt thùng giấy chắn ngang đường xe đang đi → vật hiện trên costmap (vùng
   màu quanh vật), Nav2 tính lại đường vòng qua (khoảng 1 lần/giây); vật quá gần thì xe dừng chờ
   (collision detection) rồi đi tiếp khi đường thông.
4. Panel **Navigation 2**: xem trạng thái, **Cancel** để huỷ.

**Dừng khẩn cấp**: `Ctrl+C` terminal Nav2 (firmware dừng xe sau 0.5 s không có lệnh) hoặc tắt công tắc.

Vừa quét bản đồ vừa dẫn đường (không cần bản đồ có sẵn):

```bash
ros2 launch amr_bringup navigation.launch.py slam:=true
```

Các thông số Nav2 đã tối ưu cho xe vi sai nhỏ qua Wi-Fi (`transform_tolerance: 0.5` s, Regulated
Pure Pursuit 10 Hz, footprint chữ nhật đúng thân xe, inflation 0.20 m) —
xem [`ros2_ws/README.md`](ros2_ws/README.md#cấu-hình-chính).

### Chạy nhanh hằng ngày

| Việc | Lệnh |
|---|---|
| Xem robot | `ros2 launch amr_bringup bringup.launch.py` |
| Lái tay | `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.8` |
| Quét bản đồ | `ros2 launch amr_bringup slam.launch.py` |
| Quét bản đồ cầm tay (chưa có động cơ) | `ros2 launch amr_bringup slam_handheld.launch.py` |
| Lưu bản đồ | `ros2 run nav2_map_server map_saver_cli -f ~/maps/amr_map` |
| Tự dẫn đường | `ros2 launch amr_bringup navigation.launch.py` |

---

## 10. Xử lý sự cố

| Hiện tượng | Nguyên nhân / cách xử lý |
|---|---|
| Log `Brownout detector was triggered`, ESP32 tự khởi động lại khi motor chạy | Pin yếu (< 10.5 V) → sạc; buck tụt áp khi motor chạy (đo VIN, mục 2); có thể thêm tụ 470–1000 µF ở OUT+ buck |
| LED nháy nhanh mãi | SSID/mật khẩu, Wi-Fi phải 2.4 GHz, `AGENT_IP` đúng định dạng |
| LED nháy chậm mãi | Chưa chạy `bringup.launch.py`; `AGENT_IP` ≠ IP Laptop (`hostname -I`); ufw chặn UDP 8888; mạng Guest/AP isolation |
| Có `/esp32_base` nhưng không có topic | `ROS_DOMAIN_ID` của Laptop phải bằng `ROS_DOMAIN_ID` trong `robot_config.h` (mặc định 0); chạy `ros2 daemon stop` rồi thử lại |
| Không có `/scan` | Log `lidar_bridge` cảnh báo không nhận gói → ufw 8889; log ESP32 `lidar=--` → dây TX LiDAR vào GPIO 13, LiDAR có quay không (nguồn 5 V), đúng model trong `robot_config.h` |
| LiDAR trong RViz bị lật gương / lệch góc | Đổi `LIDAR_ANGLE_CLOCKWISE`; xoay bằng `LIDAR_YAW_OFFSET_DEG` |
| Bánh 3D trong RViz quay ngược bánh thật | Đổi `ENCODER_*_INVERTED` (Bước 2.1) |
| Log `FAULT ... quay NGUOC chieu lenh` | Motor và encoder cùng bánh lệch chiều: đổi `MOTOR_*_INVERTED` hoặc `ENCODER_*_INVERTED` |
| Log `FAULT ... khong quay` | Kẹt bánh, tuột dây encoder, hoặc VM không có điện |
| Log `FAILSAFE: mat ket noi` liên tục | Wi-Fi yếu (RSSI < −75 dBm), chưa tắt power save Laptop (mục 4.5), router xa |
| Xe chạy khựng khi dùng teleop | Phải **giữ phím** (lệnh hết hạn sau 0.5 s); muốn khác thì sửa `CMD_VEL_TIMEOUT_MS` |
| Xe đi thẳng bị lệch | Hiệu chỉnh odometry (Bước 2.5); 2 motor khác nhau nhiều → kiểm tra PID trên log `wL`/`wR` |
| Bản đồ bị nhoè, tường đôi | Quay chậm hơn; hiệu chỉnh odometry; kiểm tra `ros2 topic hz /scan` |
| Nav2 không chạy, chờ TF `map` | Đặt **2D Pose Estimate**; `/scan` có dữ liệu không |
| Nav2: xe quay vòng / lắc mãi | Vị trí AMCL sai → 2D Pose Estimate; giảm `desired_linear_vel` |
| `pio run -t upload` không thấy cổng | Cáp USB chỉ sạc; chưa vào nhóm `dialout`; `brltty` chưa gỡ (mục 4.6) |
| `colcon test` báo `test_matches_firmware` lỗi sau khi hiệu chỉnh | Chưa sửa URDF xacro cho trùng `robot_config.h` (Bước 2.5c) |
| Dòng `1 package had stderr output: amr_lidar_bridge` khi build | Cảnh báo của setuptools, không phải lỗi |

Log Serial mỗi giây có 2 dòng `[STAT]` (trạng thái Wi-Fi/agent, `cmd`, vận tốc đo/đặt, duty PWM,
tick, odometry, LiDAR, stack các task) — dán 2 dòng này khi cần hỏi lỗi.

---

## 11. Kiểm thử tự động & CI

Firmware — 56 unit test chạy trên PC, không cần ESP32:

```bash
cd ~/esp32-4wd-amr-ros2-humble/firmware_esp32 && pio test -e native
```

| Bộ test | Nội dung |
|---|---|
| `test_kinematics` | động học vi sai 2 bánh (thuận/nghịch, giới hạn tốc độ giữ độ cong), chuẩn hoá góc, odometry (đi thẳng/lùi, quay tại chỗ, cung tròn, khép kín vòng tròn, không phụ thuộc bước tích phân), chuỗi đầy đủ tick encoder → odometry so với nghiệm giải tích |
| `test_pid` | P/I/D, kẹp đầu ra, anti-windup, D trên giá trị đo + lọc, đối xứng tiến/lùi, đổi gain không giật, vòng kín với mô hình motor JGA25 (bám đích, đảo chiều, chịu tải, hồi phục sau bão hoà) |
| `test_scan_packet` | gom tia LiDAR (đổi chiều quay, bù góc, giữ điểm gần nhất), đóng gói/giải mã UDP, gói hỏng, gói do bộ mã hoá Python tạo ra |
| `test_quadrature` | giải mã encoder x4, nảy cạnh, mất cạnh, bộ đếm tràn 32 bit |
| `test_lds006` | giải mã gói LiDAR LDS-006, bắt lại đầu gói khi lệch, bộ điều tốc motor quét, gói "đứng yên" `5A A5` |

ROS 2 — 87 test (giải mã gói LiDAR UDP, node bridge, URDF, launch, tham số Nav2/SLAM, công cụ hiệu
chỉnh odometry, **đối chiếu tên topic/frame và thông số giữa firmware ↔ URDF ↔ bridge ↔ SLAM ↔ Nav2 ↔
RViz**, flake8/pep257):

```bash
cd ~/esp32-4wd-amr-ros2-humble/ros2_ws && colcon test && colcon test-result --verbose
```

GitHub Actions ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)) chạy cả hai mỗi lần push:
`pio test` + `pio run` cho firmware, và đúng các lệnh `vcs import` → `rosdep install` → `colcon build`
→ `colcon test` của mục 4.3 trong container `ros:humble-ros-base` (Ubuntu 22.04).

---

## 12. Cấu trúc repo & tài liệu chi tiết

```
esp32-4wd-amr-ros2-humble/
├── firmware_esp32/                 # PlatformIO + micro-ROS (Humble) cho ESP32
│   ├── platformio.ini
│   ├── include/                    # secrets.h · pinout.h · robot_config.h
│   ├── src/                        # control_task (Core 1) · microros_task (Core 1) · lidar_task (Core 0)
│   ├── lib/amr_core/               # PID, động học, encoder, gói LiDAR, driver LDS-006 (logic thuần, test trên PC)
│   ├── test/                       # 5 bộ unit test Unity
│   └── README.md                   # chi tiết firmware, định dạng gói UDP, failsafe
├── ros2_ws/src/
│   ├── amr_description/            # URDF/Xacro + RViz2 (robot_view.rviz) + meshes/ (STL từ FreeCAD)
│   ├── amr_lidar_bridge/           # UDP 8889 → /scan
│   └── amr_bringup/                # bringup · slam · slam_handheld · navigation · calibrate_odom
│   (ros2_ws/README.md: chi tiết launch, tham số Nav2/SLAM)
├── buoi/                           # LỘ TRÌNH 12 BUỔI + 4 phụ lục: chạy toàn bộ dự án, hiểu từng phần
├── hoc/                            # 11 bài tập nhỏ tách rời (tuỳ chọn)
├── docs/GIAI_DOAN_1_ESP32_LAPTOP.md  # chạy dự án khi mới có ESP32 + laptop
└── .github/workflows/ci.yml
```

* [`firmware_esp32/README.md`](firmware_esp32/README.md) — kiến trúc firmware, định dạng gói LiDAR
  UDP, bảng failsafe, ghi chú kỹ thuật.
* [`ros2_ws/README.md`](ros2_ws/README.md) — các launch file và tham số, cấu hình Nav2/slam_toolbox.
* [`ros2_ws/docs/FREECAD_URDF.md`](ros2_ws/docs/FREECAD_URDF.md) — vẽ xe bằng FreeCAD, xuất STL, đưa vào URDF.
