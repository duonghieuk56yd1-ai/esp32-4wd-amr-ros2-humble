# Buổi 01 — Hiểu tổng thể dự án và cài đặt laptop

## 1. Mục tiêu

* Nắm được robot gồm những phần nào, dữ liệu chạy từ đâu tới đâu.
* Biết mỗi thư mục trong repo làm gì.
* Laptop cài đủ phần mềm, build được workspace, và **82 test tự động đều qua**. Tức là phần mềm trên
  máy bạn giống hệt bản đã kiểm tra.

## 2. Chuẩn bị

* Laptop **Ubuntu 22.04** (cài thật, không phải máy ảo; máy ảo hay gặp lỗi mạng với ESP32).
* Internet ổn định. Tổng tải về khoảng 3–4 GB.
* Khoảng 2–3 giờ, phần lớn là thời gian chờ cài đặt.

## 3. Hiểu dự án

### 3.1. Robot gồm hai "bộ não"

```
        ROBOT: ESP32                                   LAPTOP: Ubuntu + ROS 2 Humble
 ┌───────────────────────────────┐    Wi-Fi     ┌─────────────────────────────────────────┐
 │ Đọc encoder 2 bánh            │   2.4 GHz    │ micro-ROS Agent  (cổng UDP 8888)        │
 │ PID giữ tốc độ bánh           │ ◄──────────► │ LiDAR bridge     (cổng UDP 8889)        │
 │ Tính odometry (xe đang ở đâu) │              │ RViz: hiển thị 3D                       │
 │ Đọc LiDAR, gửi qua Wi-Fi      │              │ slam_toolbox: vẽ bản đồ                 │
 └───────────────────────────────┘              │ Nav2: tìm đường, ra lệnh lái            │
                                                └─────────────────────────────────────────┘
```

**Vì sao chia hai?** ESP32 rẻ, phản ứng nhanh (tính PID 50 lần/giây), nhưng yếu, không vẽ nổi bản
đồ. Laptop mạnh nhưng không điều khiển trực tiếp motor được. Nên:

* **ESP32 lo việc "tay chân"** cần nhanh và đều đặn: bánh xe, encoder, an toàn.
* **Laptop lo việc "suy nghĩ"**: bản đồ, tìm đường.
* Hai bên nói chuyện **không dây qua Wi-Fi**, nên robot không phải kéo dây theo laptop.

### 3.2. Các "kênh tin nhắn" (topic) chính

ROS 2 cho các chương trình nói chuyện qua những kênh có tên, gọi là **topic**. Robot dùng:

| Topic | Nội dung | Chiều |
|---|---|---|
| `/cmd_vel` | lệnh lái: tốc độ tới (m/s), tốc độ quay (rad/s) | laptop → ESP32 |
| `/odom` | vị trí và vận tốc xe do ESP32 tự tính từ encoder | ESP32 → laptop |
| `/joint_states` | góc quay của từng bánh | ESP32 → laptop |
| `/tf` | cây toạ độ: các bộ phận nằm ở đâu so với nhau | ESP32 và laptop |
| `/scan` | một vòng quét LiDAR: khoảng cách 360 hướng | ESP32 → bridge → laptop |
| `/map` | bản đồ phòng | slam_toolbox → Nav2, RViz |

Bạn sẽ gặp lại từng topic này ở các buổi sau, và tự kiểm tra nó bằng lệnh.

### 3.3. Đi một vòng repo

```
esp32-4wd-amr-ros2-humble/
├── firmware_esp32/            ← CHẠY TRÊN ESP32 (Buổi 02, 03, 06, 07, 09)
│   ├── platformio.ini            cấu hình build: board, thư viện micro-ROS, LiDAR
│   ├── include/                  3 file cấu hình bạn sẽ sửa:
│   │   ├── secrets.h               Wi-Fi, IP laptop (điền vào secrets_local.h)
│   │   ├── pinout.h                chân ESP32 nối với gì
│   │   └── robot_config.h          kích thước bánh, PID, giới hạn tốc độ, LiDAR...
│   ├── src/                      chương trình chính, chia 3 "task" chạy song song
│   └── lib/amr_core/             toán thuần: PID, động học, giải mã encoder (có test trên PC)
│
├── ros2_ws/                   ← CHẠY TRÊN LAPTOP ("workspace" ROS 2)
│   └── src/
│       ├── amr_description/      mô hình 3D của xe (URDF) + cấu hình RViz     (Buổi 04)
│       ├── amr_lidar_bridge/     nhận gói LiDAR UDP 8889, phát ra /scan        (Buổi 09)
│       └── amr_bringup/          các lệnh khởi động + cấu hình SLAM, Nav2      (Buổi 03, 10, 11)
│
├── buoi/                      ← lộ trình bạn đang đọc
├── hoc/                       ← bài tập nhỏ tách rời (tuỳ chọn)
└── README.md                  ← cẩm nang tra cứu đầy đủ
```

**Workspace ROS 2 là gì?** Một thư mục chứa các **gói** (package) ROS. Lệnh `colcon build` biên dịch
các gói trong `src/` vào thư mục `install/`. Lệnh `source install/setup.bash` báo cho terminal biết
các gói đó ở đâu, để `ros2 launch amr_bringup ...` tìm thấy chúng.

### 3.4. Các phần mềm sắp cài, mỗi cái để làm gì

| Phần mềm | Vai trò trong dự án |
|---|---|
| **ROS 2 Humble Desktop** | nền tảng: topic, TF, RViz, các công cụ `ros2 ...` |
| **Nav2**, **slam_toolbox** | tự dẫn đường; vẽ bản đồ (Buổi 10, 11) |
| **teleop_twist_keyboard** | lái robot bằng bàn phím |
| **xacro**, **joint_state_publisher_gui** | dựng và xem mô hình 3D |
| **micro-ROS Agent** | "phiên dịch" để ESP32 tham gia ROS 2. Không có gói cài sẵn cho Humble, nên build từ mã nguồn trong workspace |
| **PlatformIO** | biên dịch và nạp firmware vào ESP32 |
| **ufw** (tường lửa) | phải **mở cổng 8888 và 8889** để gói tin từ ESP32 vào được laptop |

## 4. Làm

Các lệnh dài nằm trong [README chính, mục 4](../README.md#4-cài-phần-mềm-trên-laptop-ubuntu-2204).
Ở đây giải thích **từng nhóm lệnh làm gì**; bạn chạy theo đúng thứ tự.

### 4.1. Cài ROS 2 Humble — README mục 4.1

Ba nhóm lệnh:

1. **Locale UTF-8**: ROS cần hệ thống hiểu ký tự Unicode.
2. **Thêm kho phần mềm của ROS**: Ubuntu mặc định không biết ROS ở đâu; gói `ros2-apt-source` thêm
   địa chỉ kho và khoá xác thực.
3. **`sudo apt upgrade` rồi `sudo apt install ros-humble-desktop ros-dev-tools`**. Bắt buộc
   `upgrade` trước, vì trên Ubuntu 22.04 mới cài, bỏ bước này có thể làm hệ thống gỡ nhầm gói quan
   trọng.

Dòng `echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc` làm cho **mọi terminal mới tự nạp ROS**.
Mở terminal mới và kiểm tra:

```bash
printenv ROS_DISTRO
```

Phải in `humble`.

### 4.2. Cài Nav2, SLAM và công cụ — README mục 4.2

Một lệnh `sudo apt install ...` duy nhất. Khoảng 1 GB.

### 4.3. Tải dự án và build workspace — README mục 4.3

```bash
cd ~
```

```bash
git clone -b claude/sweet-einstein-i4f24j https://github.com/duonghieuk56yd1-ai/esp32-4wd-amr-ros2-humble.git
```

```bash
cd ~/esp32-4wd-amr-ros2-humble/ros2_ws
```

Tải mã nguồn micro-ROS Agent vào `src/`. File `micro_ros_agent.repos` ghi sẵn cần tải những gì:

```bash
vcs import src < micro_ros_agent.repos
```

**rosdep** đọc file `package.xml` của mọi gói, tìm xem còn thiếu thư viện nào, rồi cài giúp:

```bash
sudo rosdep init
```

(Nếu báo `already exists` là đã làm rồi, bỏ qua.)

```bash
rosdep update
```

```bash
rosdep install --from-paths src --ignore-src -r -y
```

**Build** (lần đầu 3–5 phút, do phải build micro-ROS Agent):

```bash
colcon build --symlink-install
```

`--symlink-install`: file Python, launch và cấu hình được **liên kết** thay vì sao chép, nên sửa xong
không cần build lại.

Kết quả đúng: `Summary: N packages finished`. Dòng `1 package had stderr output: amr_lidar_bridge`
là cảnh báo vô hại của setuptools, không phải lỗi.

Cho mọi terminal mới tự nạp workspace:

```bash
echo "source ~/esp32-4wd-amr-ros2-humble/ros2_ws/install/setup.bash" >> ~/.bashrc
```

```bash
source ~/.bashrc
```

### 4.4. Mở tường lửa — README mục 4.4

```bash
sudo ufw allow 8888/udp comment 'micro-ROS agent'
```

```bash
sudo ufw allow 8889/udp comment 'AMR LiDAR'
```

Vì sao: ESP32 **tự gửi tới** laptop. Tường lửa mặc định chặn gói tin lạ đi vào, ESP32 vẫn tưởng là đã
gửi xong (UDP không báo nhận), còn laptop không thấy gì.

### 4.5. Wi-Fi cho robot — README mục 4.5

Đọc kỹ và **tắt chế độ tiết kiệm điện Wi-Fi của laptop**. Khi bật, card Wi-Fi "ngủ" giữa các gói,
làm gói tin tới trễ 100–300 ms. ESP32 coi im lặng quá 0,5 giây là mất kết nối và **ngắt motor**, nên
robot sẽ chạy giật cục.

### 4.6. Cài PlatformIO — README mục 4.6

Gồm cài PlatformIO, quyền dùng cổng USB (nhóm `dialout`), và gỡ `brltty` (phần mềm hỗ trợ khiếm
thị trên Ubuntu 22.04, hay "chiếm" cổng USB của ESP32). **Đăng xuất rồi đăng nhập lại** sau bước này.

### 4.7. Chạy 82 test tự động

```bash
cd ~/esp32-4wd-amr-ros2-humble/ros2_ws
```

```bash
colcon test --packages-select amr_description amr_lidar_bridge amr_bringup
```

```bash
colcon test-result --verbose
```

Các test kiểm tra: mô hình 3D đúng, giải mã gói LiDAR đúng, **tên topic và frame thống nhất** giữa
firmware ↔ URDF ↔ SLAM ↔ Nav2, kích thước bánh trong firmware khớp URDF... Sau này bạn sửa cấu hình
mà lỡ làm lệch, test sẽ báo.

Firmware cũng có test chạy ngay trên laptop (PID, động học, giải mã encoder, gói LiDAR):

```bash
cd ~/esp32-4wd-amr-ros2-humble/firmware_esp32
```

```bash
pio test -e native
```

## 5. Kiểm tra cuối buổi

- [ ] `printenv ROS_DISTRO` in `humble` ở terminal mới
- [ ] `ros2 pkg list | grep -E "amr_|micro_ros_agent"` in đủ 4 dòng: `amr_bringup`,
      `amr_description`, `amr_lidar_bridge`, `micro_ros_agent`
- [ ] `colcon test-result` báo `0 errors, 0 failures` (tổng số nó đếm hơi lớn hơn 82 vì tính cả
      vài mục kiểm tra phụ; vài mục `skipped` là bình thường)
- [ ] `pio test -e native` báo 46 test `PASSED`
- [ ] `sudo ufw status` có `8888/udp` và `8889/udp` (hoặc ufw đang `inactive`)
- [ ] Xem thử mô hình xe: `ros2 launch amr_description display.launch.py preview:=true`. Hiện xe
      3D, kéo thanh trượt thì bánh quay.

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| `apt` báo `Unable to locate package ros-humble-...` | Chưa thêm kho ROS (4.1 nhóm 2) hoặc chưa `sudo apt update` |
| `rosdep install` báo thiếu khoá | Chạy lại `rosdep update` |
| `colcon build` lỗi ở `micro_ros_agent` | Thiếu Internet khi build (nó tải thêm Micro-XRCE-DDS); chạy lại `colcon build`. Không được thì dùng Docker cho Agent (ghi chú cuối README 4.3) |
| `ros2 launch amr_bringup ...` báo `package not found` | Terminal chưa `source install/setup.bash` |
| `pio: command not found` | Chưa thêm PATH ở 4.6; mở terminal mới |

## 7. Ghi vào sổ tay

Chưa có số nào. Ghi lại thời gian build để lần sau biết chờ bao lâu.

**Buổi sau:** [Buổi 02 — Firmware: nạp và đọc log](buoi02_firmware_nap_va_doc_log.md)
