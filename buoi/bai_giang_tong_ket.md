# Bài giảng tổng kết: hiểu cả dự án từ con số 0

File này **hệ thống lại tất cả** những gì bạn đã làm với chiếc xe, theo đúng thứ tự tín hiệu đi trong
robot: **điện → vi điều khiển → Wi-Fi → ROS 2 → toạ độ (TF) → bản đồ (SLAM) → tự đi (Nav2)**. Mỗi phần
có: ý chính, **ví dụ bằng số của chính xe bạn**, và chỗ nó nằm trong dự án.

Đọc xong bạn sẽ trả lời được: *bấm 2D Goal Pose trên RViz thì chuyện gì xảy ra cho tới khi bánh xe quay?*

> Các buổi chi tiết nằm trong [README](README.md) (Buổi 01–12, Phụ lục A–E). File này là bản **tóm
> tắt có ví dụ**, đọc trước khi trình bày hoặc khi quên.

---

## Mục lục

0. [Bức tranh toàn cảnh](#0-bức-tranh-toàn-cảnh)
1. [Điện: nguồn, 3V3, 5V, GND chung](#1-điện-nguồn-3v3-5v-gnd-chung)
2. [Motor, L298N và PWM](#2-motor-l298n-và-pwm)
3. [Encoder: đếm vòng bánh](#3-encoder-đếm-vòng-bánh)
4. [Firmware ESP32: chương trình chạy trên xe](#4-firmware-esp32-chương-trình-chạy-trên-xe)
5. [Kết nối: Wi-Fi, micro-ROS, agent](#5-kết-nối-wi-fi-micro-ros-agent)
6. [ROS 2 cơ bản: node, topic, launch](#6-ros-2-cơ-bản-node-topic-launch)
7. [Toạ độ và TF: map, odom, base_footprint](#7-toạ-độ-và-tf-map-odom-base_footprint)
8. [Odometry: xe tự đoán mình đi bao xa](#8-odometry-xe-tự-đoán-mình-đi-bao-xa)
9. [LiDAR: mắt của xe](#9-lidar-mắt-của-xe)
10. [SLAM: vừa vẽ bản đồ vừa định vị](#10-slam-vừa-vẽ-bản-đồ-vừa-định-vị)
11. [Nav2: tự dẫn đường](#11-nav2-tự-dẫn-đường)
12. [Chế độ không encoder (xe bạn đang chạy)](#12-chế-độ-không-encoder-xe-bạn-đang-chạy)
13. [Dò lỗi: những lỗi bạn đã gặp](#13-dò-lỗi-những-lỗi-bạn-đã-gặp)
14. [Quy trình chạy hằng ngày và bảng lệnh](#14-quy-trình-chạy-hằng-ngày-và-bảng-lệnh)
15. [Câu hỏi tự kiểm tra](#15-câu-hỏi-tự-kiểm-tra)

---

## 0. Bức tranh toàn cảnh

Robot có **hai bộ não**:

* **ESP32 (trên xe):** nhỏ, yếu, nhưng nhanh và đúng giờ. Lo việc "tay chân": quay motor, đọc LiDAR,
  gửi dữ liệu qua Wi-Fi.
* **Laptop (Ubuntu + ROS 2 Humble):** mạnh. Lo việc "suy nghĩ": vẽ bản đồ, tìm đường, hiển thị RViz.

```
 ┌──────────────── XE ────────────────┐            ┌──────────── LAPTOP ─────────────┐
 │                                    │   Wi-Fi    │                                  │
 │  LiDAR ──UART──► ESP32 ──UDP 8889──┼───────────►│ lidar_bridge ──► /scan           │
 │                   │  ▲             │            │                                  │
 │                   │  │ micro-ROS   │  UDP 8888  │ micro-ROS agent ◄──► ROS 2       │
 │                   │  └─────────────┼◄──────────►│   /odom, /tf  ►  SLAM, Nav2, RViz│
 │  L298N ◄──PWM─────┘   /cmd_vel     │            │   /cmd_vel    ◄  Nav2 / teleop   │
 │    │                               │            │                                  │
 │  2 motor (+ encoder)               │            │                                  │
 └────────────────────────────────────┘            └──────────────────────────────────┘
```

**Ví dụ một vòng đầy đủ:** bạn bấm `i` trong teleop →
laptop gửi `/cmd_vel` (tiến 0,10 m/s) → agent chuyển qua Wi-Fi → ESP32 tính duty cho 2 motor →
L298N cấp điện → bánh quay → LiDAR thấy tường lùi lại → SLAM cập nhật vị trí xe trên bản đồ →
RViz vẽ xe tiến lên.

**Cấu trúc thư mục dự án:**

| Thư mục | Là gì |
|---|---|
| `firmware_esp32/` | Code C++ chạy trên ESP32 (mở bằng PlatformIO trong VS Code) |
| `ros2_ws/src/amr_description/` | Mô hình 3D của xe (URDF) |
| `ros2_ws/src/amr_lidar_bridge/` | Nhận gói LiDAR UDP → topic `/scan` |
| `ros2_ws/src/amr_bringup/` | File launch, tham số SLAM/Nav2, cấu hình RViz |
| `buoi/` | Bài hướng dẫn (bạn đang đọc) |

---

## 1. Điện: nguồn, 3V3, 5V, GND chung

### Ý chính

* **Pin 3S (~11–12,6 V)** → cấp thẳng cho **L298N** (motor cần điện áp cao).
* **Mạch hạ áp (buck) 5 V** → cấp cho **ESP32 qua chân VIN** và LiDAR.
* ESP32 tự hạ xuống **3,3 V** bên trong. Chân tín hiệu ESP32 **chỉ chịu 3,3 V**.
* **GND chung:** pin, L298N, buck, ESP32 phải nối chung một đường GND. Điện áp luôn là "so với GND",
  không chung GND thì tín hiệu vô nghĩa.

### Ví dụ

* **Đèn L298N không sáng khi chưa bật pin** là bình thường: L298N lấy điện từ pin, không từ USB.
* **Encoder cắm 3V3** chứ không cắm 5 V: encoder cấp 5 V sẽ trả tín hiệu 5 V vào chân ESP32 (chỉ chịu
  3,3 V) → lâu dài hỏng chân. Cột **V** trên đế mở rộng của xe bạn **không có điện**, nên dùng chân
  **3V3** hoặc **VIN**.
* **Brownout (sụt áp):** motor khởi động kéo dòng lớn → áp tụt → ESP32 tự reset. Dấu hiệu: số đầu dòng
  `[STAT]` (mili-giây từ lúc bật) đột nhiên nhỏ lại, Serial in `Brownout detector was triggered`.
  Sửa: sạc pin, thêm **tụ 470–1000 µF** ở VIN–GND, dây chắc.

---

## 2. Motor, L298N và PWM

### Ý chính

ESP32 không đủ dòng để quay motor. **L298N** là "công tắc điện tử": ESP32 ra lệnh, L298N đóng điện
pin vào motor.

Mỗi motor dùng 2 chân: trái `IN1/IN2 = 32/33`, phải `IN3/IN4 = 26/27`.

| IN1 | IN2 | Motor |
|---|---|---|
| PWM | 0 | quay tiến |
| 0 | PWM | quay lùi |
| 0 | 0 | dừng |

**PWM** = bật/tắt rất nhanh (20 000 lần/giây). **Duty** = % thời gian bật. Duty 50 % → motor nhận
trung bình một nửa điện áp → quay khoảng một nửa tốc độ.

### Ví dụ

* Firmware dùng PWM **10 bit** (0…1023). Duty 42,7 % → giá trị `0.427 × 1023 ≈ 437`.
* **Đi tới mà xe lại lùi:** một motor lắp ngược chiều. Sửa bằng cờ `MOTOR_LEFT_INVERTED` /
  `MOTOR_RIGHT_INVERTED` trong `robot_config.h` (xe bạn: phải = 1). Phía **trước** của xe là phía
  **bánh mắt trâu**.
* **Duty nhỏ thì bánh không lăn** (ma sát, hộp số): dưới khoảng 30 % motor chỉ "rít". Vì vậy có
  `OPENLOOP_MIN_DUTY = 0.30` (mục 12).

---

## 3. Encoder: đếm vòng bánh

### Ý chính

Encoder gắn sau motor, có 2 kênh **A, B** tạo xung khi trục quay. Đếm xung → biết bánh quay bao nhiêu.
Hai kênh lệch nhau 1/4 chu kỳ → biết **chiều** quay. Đếm cả 4 cạnh lên/xuống của A và B → gấp 4 lần.

### Ví dụ (số của xe bạn)

* `ENCODER_PPR = 374` → mỗi vòng bánh = `374 × 4 = 1496` **tick**.
* Chu vi bánh Ø110 mm: `2π × 0,055 = 0,3456 m`.
* Mỗi tick ≈ `0,3456 / 1496 ≈ 0,23 mm`. Đếm được 4488 tick = 3 vòng = **1,04 m**.

### Chẩn đoán bạn đã làm

Dòng `[STAT]` có `pin=L11 R11`: mức logic của kênh A, B mỗi bánh.

| Thấy | Nghĩa |
|---|---|
| Xoay bánh, số nhảy 00 → 01 → 11 → 10 | Encoder tốt |
| Luôn `11` dù xoay | Có điện (điện trở kéo lên) nhưng **không có xung**: sai chân, encoder hỏng, hoặc kiểu đầu ra khác |
| Luôn `00` | Mất nguồn encoder hoặc chập GND |

Motor của xe là motor BRM tháo từ máy ATM, bo encoder "3732 ENC", 6 chân hàn. Đã thử nhiều cách đấu,
vẫn `11` → để sau, khi có đồng hồ vạn năng làm theo [Phụ lục E, Phần B](phu_luc_e_chay_khong_encoder.md).

---

## 4. Firmware ESP32: chương trình chạy trên xe

### Ý chính

Mở `firmware_esp32/` bằng VS Code + PlatformIO. Thanh dưới cùng: **✓ Build**, **→ Upload**,
**🔌 Serial Monitor**, chọn `env:esp32dev`.

ESP32 có **2 nhân (core)**, firmware chia việc:

| Task | Core | Làm gì |
|---|---|---|
| control | 1 | 50 lần/giây: tính duty motor, đọc encoder, odometry, failsafe |
| micro-ROS | 1 | Nhận `/cmd_vel`, gửi `/odom`, `/tf`, `/joint_states` (30 lần/giây) |
| LiDAR | 0 | Đọc LiDAR qua UART, gửi gói UDP về laptop |

**Mọi con số chỉnh được nằm ở `include/robot_config.h`**, chân cắm ở `include/pinout.h`, Wi-Fi và IP
laptop ở `include/secrets_local.h` (không đưa lên GitHub).

### Ví dụ đọc dòng `[STAT]` (mỗi giây 1 lần)

```
[  43149][STAT] wifi=OK rssi=-47 agent=ON link=12ms state=OK(VONG HO) cmd=(0.10,0.00) ...
```

| Phần | Nghĩa |
|---|---|
| `43149` | ESP32 đã chạy 43,1 giây kể từ lúc bật |
| `wifi=OK rssi=-47` | Có Wi-Fi, sóng mạnh (−30 rất mạnh … −80 rất yếu) |
| `agent=ON` | Đã nối micro-ROS agent trên laptop |
| `link=12ms` | Độ trễ khứ hồi |
| `state=OK(VONG HO)` | Chạy bình thường, chế độ không encoder |
| `cmd=(0.10,0.00)` | Lệnh đang nhận: tiến 0,10 m/s, quay 0 rad/s |

### Đèn LED

| Đèn | Nghĩa |
|---|---|
| Nháy nhanh | Chưa có Wi-Fi |
| Nháy chậm | Có Wi-Fi, chờ agent |
| Sáng đứng | Đã nối agent |
| Nháy đôi | FAILSAFE |

### An toàn (failsafe)

Không nhận `/cmd_vel` trong **500 ms** (`CMD_VEL_TIMEOUT_MS`) → xe **tự dừng**. Ví dụ: tắt teleop
giữa chừng, rớt Wi-Fi → xe dừng sau nửa giây chứ không chạy mãi.

---

## 5. Kết nối: Wi-Fi, micro-ROS, agent

### Ý chính

ROS 2 trên laptop nói bằng giao thức **DDS** (nặng). ESP32 yếu nên chạy **micro-ROS** (bản thu nhỏ).
Cần **agent** trên laptop làm "phiên dịch":

```
ESP32 (micro-ROS) ◄── UDP 8888 ──► micro-ROS agent ◄── DDS ──► các node ROS 2
```

* Agent **tự bật** khi chạy `bringup.launch.py` (và mọi launch gọi nó). Chỉ được có **1 agent** trên
  cổng 8888.
* LiDAR **không** đi qua agent: ESP32 gửi thẳng gói UDP cổng **8889** tới `lidar_bridge`.
* Cả hai cổng gửi tới IP laptop `AGENT_IP` trong `secrets_local.h`.

### `ROS_DOMAIN_ID`

Giống "số kênh". Hai bên phải **cùng số**: firmware `ROS_DOMAIN_ID 0` trong `robot_config.h`, laptop
dòng `export ROS_DOMAIN_ID=0` trong `~/.bashrc`. Khác số → agent nối được nhưng laptop không thấy topic.

### Ví dụ

* LiDAR có dữ liệu (`/scan` chạy) nhưng `agent=--` → **IP laptop đúng** (LiDAR tới được) nhưng agent
  chưa chạy hoặc bị kẹt. Sửa: tắt launch, `pkill -f micro_ros_agent`,
  `docker rm -f amr_micro_ros_agent`, bấm **EN** trên ESP32, chạy lại.
* Laptop đổi IP (mạng cấp IP mới) → LiDAR **và** agent cùng mất → sửa `AGENT_IP` rồi Upload lại.

---

## 6. ROS 2 cơ bản: node, topic, launch

### Ý chính

| Khái niệm | Giải thích | Ví dụ trong dự án |
|---|---|---|
| **Node** | Một chương trình | `/esp32_base` (ESP32), `/slam_toolbox`, `/lidar_bridge` |
| **Topic** | "Kênh" gửi tin, ai cũng nghe được | `/cmd_vel`, `/odom`, `/scan`, `/tf`, `/map` |
| **Message** | Kiểu dữ liệu trên topic | `/cmd_vel` là `Twist`: `linear.x` (m/s), `angular.z` (rad/s) |
| **Launch** | File bật nhiều node một lúc | `navigation.launch.py` |
| **Package** | Thư mục gom node + cấu hình | `amr_bringup` |

### Ví dụ lệnh soi hệ thống

```bash
ros2 node list                  # thấy /esp32_base là ESP32 đã vào ROS
ros2 topic list                 # /cmd_vel /odom /scan /tf /map ...
ros2 topic hz /odom             # ~26–30 Hz là tốt
ros2 topic echo /cmd_vel        # xem lệnh đang gửi xuống xe
```

### Launch gọi lồng nhau

```
navigation.launch.py
 ├── bringup.launch.py   agent micro-ROS + lidar_bridge + robot_state_publisher (URDF)
 ├── slam.launch.py      slam_toolbox (khi encoders:=false hoặc slam:=true)
 ├── AMCL + map_server   (chỉ khi có encoder)
 ├── Nav2                planner, controller, behavior, velocity_smoother
 └── RViz
```

Tham số truyền bằng `ten:=giatri`, ví dụ `encoders:=false`, `agent:=none`, `posegraph:=~/maps/amr_map`.

### Build và source

* `colcon build --symlink-install`: dịch workspace. `--symlink-install` → sửa file `.yaml`/`.py` có sẵn
  **không cần build lại**, chỉ cần chạy lại launch. **Thêm file mới** thì phải build.
* `source install/setup.bash`: cho terminal biết các gói vừa build. **Mỗi terminal mới** đều phải
  source (thường đã để sẵn trong `~/.bashrc`).

---

## 7. Toạ độ và TF: map, odom, base_footprint

### Ý chính

Robot có nhiều **khung toạ độ (frame)**. Mỗi frame là một bộ 3 trục: **x đỏ (phía trước), y xanh lá
(bên trái), z xanh dương (lên trên)**. Mẹo: **RGB = XYZ**.

**TF** là cây quan hệ giữa các frame:

```
map ──► odom ──► base_footprint ──► base_link ──► laser_frame
 │        │            │                 │              │
SLAM/   ESP32 gửi    tâm trục 2 bánh   thân xe        tâm LiDAR
AMCL    (odometry)   trên mặt đất                     (cách trục 0,128 m về trước)
```

| TF | Ai gửi | Loại |
|---|---|---|
| `map → odom` | slam_toolbox hoặc AMCL | Thay đổi (sửa sai lệch) |
| `odom → base_footprint` | ESP32 qua micro-ROS | Thay đổi, 30 lần/giây |
| `base_footprint → base_link → laser_frame` | `robot_state_publisher` đọc URDF | **Tĩnh** (gửi 1 lần trên `/tf_static`) |

### Ví dụ: đổi toạ độ một điểm

LiDAR thấy tường cách nó **1,00 m thẳng phía trước**. LiDAR đặt trước trục bánh 0,128 m →
trong `base_footprint` tường ở `x = 1,128 m`. Nếu SLAM nói xe đang ở `(2, 1)` trên map, quay mặt theo
trục x của map → tường ở `(3,128; 1)` trên map. TF làm phép tính này tự động cho mọi điểm.

### Vì sao hay gặp lỗi `Message Filter dropping message`

Mỗi tin `/scan` có **dấu thời gian**. SLAM/Nav2 cần biết **đúng lúc đó** LiDAR ở đâu → tra TF tại thời
điểm đó. Nếu TF `odom → base_footprint` **chưa tới** (agent chưa nối, Wi-Fi trễ) → không tra được →
bỏ tin, báo lỗi. **Gốc rễ gần như luôn là `agent=--` hoặc Wi-Fi.**

### `Fixed Frame` trong RViz

RViz vẽ mọi thứ so với một frame cố định, thường là `map`. Bộ trục **đứng yên** trên màn hình chính là
`map`, đặt ở chỗ xe đứng lúc bật SLAM.

---

## 8. Odometry: xe tự đoán mình đi bao xa

### Ý chính

**Odometry** = cộng dồn chuyển động bánh để đoán vị trí. Xe vi sai (2 bánh chủ động + bánh mắt trâu):

```
v = (v_phải + v_trái) / 2              tốc độ tiến (m/s)
ω = (v_phải − v_trái) / L              tốc độ quay (rad/s),  L = 0,200 m
```

Ngược lại, từ lệnh `/cmd_vel` ra tốc độ mỗi bánh:

```
v_trái = v − ω·L/2        v_phải = v + ω·L/2        ω_bánh = v_bánh / r   (r = 0,055 m)
```

### Ví dụ

* **Đi thẳng** `v = 0,10`, `ω = 0`: hai bánh `0,10 m/s` → `0,10 / 0,055 = 1,82 rad/s`.
* **Quay tại chỗ** `v = 0`, `ω = 0,3`: phải `+0,03 m/s`, trái `−0,03 m/s` → mỗi bánh `0,55 rad/s`,
  ngược chiều nhau.
* **Encoder đếm** trái 1496, phải 1496 tick trong 1 giây → mỗi bánh đi 0,3456 m → xe tiến 0,35 m, không
  quay.

### Sai số

Bánh trượt, bán kính đo lệch 1 mm → odometry lệch dần theo thời gian. Vì vậy cần **LiDAR** sửa lại
(SLAM/AMCL gửi `map → odom` để bù). Hiệu chỉnh odometry: [Buổi 08](buoi08_hieu_chinh_odometry.md).

---

## 9. LiDAR: mắt của xe

### Ý chính

LDS-006 quay tròn, đo khoảng cách bằng tia laser, khoảng **5 vòng/giây**. Firmware chia mỗi vòng thành
**360 tia** (1°/tia), đo được **0,12–8 m**, gửi UDP 8889 → `lidar_bridge` → topic `/scan`.

### Ví dụ

* `/scan` có `ranges[0] = 1.20` → tia 0° (phía trước) gặp vật cách 1,20 m. `ranges[90] = 0.50` → bên
  trái 0,50 m.
* **LiDAR bị lật/ngược** (RViz thấy tường phía trước nằm phía sau, hoặc đối xứng trái phải): chỉnh
  `LIDAR_ANGLE_CLOCKWISE` (đổi chiều quét) và `LIDAR_YAW_OFFSET_DEG` (xoay, ví dụ `180`) trong
  `robot_config.h`, Upload lại. Kiểm tra: đặt hộp trước mũi xe, chấm đỏ phải hiện trước mũi xe trong RViz.

---

## 10. SLAM: vừa vẽ bản đồ vừa định vị

### Ý chính

**SLAM** (Simultaneous Localization And Mapping): xe chưa có bản đồ, vừa đi vừa vẽ, đồng thời biết
mình đang ở đâu trên bản đồ đang vẽ. Dự án dùng **slam_toolbox**.

Cách làm cơ bản: **so khớp vòng quét (scan matching)**. Vòng quét mới giống vòng cũ nhưng dịch đi 10 cm
→ xe đã đi 10 cm. Giống bạn bịt mắt rồi mở ra, nhìn tường là biết mình đã bước bao xa.

### Bản đồ: 3 màu

| Màu | Nghĩa |
|---|---|
| Trắng | Trống, đi được |
| Đen | Vật cản (tường) |
| Xám | Chưa biết (LiDAR chưa quét tới) |

### Ví dụ: vì sao bản đồ bị chồng lên nhau

Bản đầu tiên của chế độ không encoder **đoán** odom từ lệnh (chưa có encoder). Lệnh "quay 90°" nhưng
xe thật chỉ quay 70° → odom nói sai → SLAM đặt vòng quét sai chỗ → tường bị vẽ chồng, xoay lệch.
Cách sửa đã làm: **odom đứng yên**, để SLAM **chỉ tin LiDAR** (mục 12).

### Lưu bản đồ (SLAM còn đang chạy)

```bash
ros2 run amr_bringup save_map              # → ~/maps/amr_map.*
```

| File | Dùng cho |
|---|---|
| `amr_map.pgm` + `amr_map.yaml` | Ảnh bản đồ, dùng với AMCL khi có encoder (`map:=...yaml`) |
| `amr_map.posegraph` + `amr_map.data` | Bản đồ dạng slam_toolbox, dùng lại khi không encoder (`posegraph:=...`) |

---

## 11. Nav2: tự dẫn đường

### Ý chính

Bạn bấm **2D Goal Pose** → Nav2:

1. **Planner** tìm đường trên **global costmap** (cả bản đồ) → đường kẻ trên RViz.
2. **Controller** (Regulated Pure Pursuit) bám theo đường, mỗi 0,1 s tính một `/cmd_vel`, né vật cản
   gần trên **local costmap** (ô vuông 3 × 3 m quanh xe).
3. **Velocity smoother** làm mượt lệnh rồi gửi `/cmd_vel` xuống ESP32.
4. Kẹt thì **behavior** (quay, lùi, chờ) thử gỡ. Tới cách đích ~15–20 cm → xong.

### Costmap: bản đồ "chi phí"

| Màu trên RViz | Nghĩa |
|---|---|
| Hồng / đỏ đậm | Vật cản thật |
| Xanh ngọc | **Vùng cấm**: tâm xe vào đây là thân xe đụng tường |
| Xanh nhạt dần | Đi được nhưng Nav2 thích đi xa tường |
| Không màu | Trống hoàn toàn |

Hai tham số quyết định độ rộng vùng cấm (`config/nav2_params.yaml`, mỗi cái 2 chỗ):

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `footprint` | chữ nhật `x −0,065…0,245`, `y ±0,12` (m) | Hình xe quanh tâm trục bánh: thân + 2 bánh + 1 cm |
| `inflation_radius` | 0,20 m | Vùng đệm quanh tường |

### Ví dụ: vì sao trước kia xe không đi được

Trước: xe là **hình tròn bán kính 0,26 m** + đệm 0,35 m → lối đi phải rộng hơn ~1 m mới lọt. Trong
phòng bạn, xe đứng trong khoảng trắng nhỏ bị vùng xanh ngọc bao kín → `Feedback: aborted`.
Sau: hình chữ nhật đúng xe + đệm 0,20 m → lọt chỗ rộng khoảng 0,3–0,4 m.

### Ý nghĩa bảng Navigation 2 trong RViz

| Dòng | Nghĩa |
|---|---|
| `Navigation: active` | Nav2 đã sẵn sàng |
| `Localization: inactive` | Không có AMCL. **Bình thường** khi không encoder (SLAM định vị thay) |
| `Feedback: aborted` | Lệnh đi thất bại: xem log terminal (`Failed to make progress`, `failed to create plan`…) |

---

## 12. Chế độ không encoder (xe bạn đang chạy)

### 12.1. Firmware: vòng hở (`USE_WHEEL_ENCODERS 0`)

Có encoder: **PID** đo tốc độ thật, tự tăng giảm duty cho đúng (vòng kín). Không encoder: không đo được
→ **đoán duty theo công thức** (vòng hở):

```
duty = MIN_DUTY + (1 − MIN_DUTY) × |ω_bánh| / FULL_SPEED
     = 0,30     + 0,70           × |ω_bánh| / 10
```

**Ví dụ:** tiến 0,10 m/s → `ω_bánh = 1,82 rad/s` → `duty = 0,30 + 0,70 × 0,182 = 0,427` → **42,7 %**.
Lệnh rất nhỏ (gần 0) → duty 0, xe dừng.

Odom **đứng yên ở 0**: TF `odom → base_footprint` luôn là `(0, 0, 0)`, gọi là **TF đơn vị (identity)**.
Vì vậy trên RViz frame `odom` luôn **dính ngay dưới xe**.

### 12.2. SLAM chỉ dựa LiDAR

`slam.launch.py encoders:=false` → dùng `mapper_params_handheld.yaml`: xử lý **mọi** vòng quét (không
chờ odom báo đã đi xa), cửa sổ tìm kiếm rộng ±0,4 m, ±20°. slam_toolbox tự dịch `map → odom` để đặt xe
đúng chỗ.

**Lái chậm, quay chậm** (0,10 m/s; 0,3 rad/s): vòng quét sau phải còn giống vòng quét trước để khớp.

### 12.3. Nav2 không encoder

```bash
ros2 launch amr_bringup navigation.launch.py encoders:=false
```

* Bật **slam_toolbox** thay cho AMCL + map_server (AMCL cần odom nên không dùng được).
* Ghép đè `nav2_params_no_encoder.yaml`: local costmap và behavior đo trong khung **map**, tốc độ
  0,10 m/s, nới dung sai TF.

### 12.4. Dùng lại bản đồ đã lưu

```bash
ros2 launch amr_bringup navigation.launch.py encoders:=false posegraph:=~/maps/amr_map
```

slam_toolbox chạy chế độ **localization**: nạp bản đồ cũ, **không vẽ thêm**, chỉ so khớp để biết xe ở
đâu. Đặt xe đúng chỗ bắt đầu vẽ, hoặc dùng **2D Pose Estimate**.

### 12.5. So sánh hai chế độ

| | Có encoder | Không encoder |
|---|---|---|
| Firmware | PID vòng kín | Duty vòng hở |
| Odom | Đếm tick, cộng dồn | Đứng yên ở 0 |
| Định vị trên bản đồ cũ | AMCL (`map:=...yaml`) | slam_toolbox localization (`posegraph:=...`) |
| Tốc độ Nav2 | 0,25 m/s | 0,10 m/s |
| Chỗ trống, hành lang dài | Ổn | Dễ lạc |

---

## 13. Dò lỗi: những lỗi bạn đã gặp

Dò **từ dưới lên**: điện → ESP32 → Wi-Fi → agent → topic → TF → SLAM/Nav2. Tầng dưới hỏng thì tầng
trên báo lỗi lung tung.

| Hiện tượng | Tầng | Nguyên nhân | Cách sửa |
|---|---|---|---|
| LED nháy nhanh | Wi-Fi | Sai tên/mật khẩu Wi-Fi, router xa | Sửa `secrets_local.h`, Upload |
| LED nháy chậm, `agent=--` | Agent | Agent chưa chạy/kẹt, sai IP | `pkill -f micro_ros_agent`, bấm EN, chạy lại launch |
| `agent=ON` nhưng `ros2 topic list` không có `/odom` | Domain | `ROS_DOMAIN_ID` hai bên khác nhau | Sửa cho trùng |
| `dropping message ... queue is full` / `earlier than all the data in the transform cache` | TF | Thiếu TF `odom → base_footprint` | Kiểm tra `agent=ON`, `tf2_echo odom base_footprint` |
| `two unconnected trees` (tf2_echo) | TF | ESP32 chưa gửi TF | Như trên |
| Đang chạy thì mất kết nối, số ms đầu `[STAT]` nhỏ lại | Điện | Brownout, ESP32 reset | Sạc pin, tụ 470–1000 µF ở VIN |
| `lidar_bridge` báo không nhận UDP | LiDAR | LiDAR chưa quay, sai IP, có 2 bridge | Kiểm tra dây LiDAR, `pkill`, chạy lại |
| Tường trong RViz đối xứng sai/ngược | LiDAR | Chiều quét / góc lắp | `LIDAR_ANGLE_CLOCKWISE`, `LIDAR_YAW_OFFSET_DEG` |
| Bấm đi tới mà xe lùi | Motor | Motor ngược chiều | `MOTOR_*_INVERTED` |
| Encoder luôn `11` | Encoder | Chưa có xung | Phụ lục E, Phần B |
| Bản đồ chồng, tường xoay | SLAM | Odom đoán sai | Odom đứng yên (đã sửa) |
| Odom cách xa xe | TF | Firmware cũ còn đoán odom | Nạp firmware mới `USE_WHEEL_ENCODERS 0` |
| `Feedback: aborted` | Nav2 | Bị vùng cấm bao, hoặc xe không nhúc nhích | Footprint chữ nhật (đã sửa), tăng `OPENLOOP_MIN_DUTY` |
| Serial Monitor im lặng | VS Code | Chọn nhầm cổng (`/dev/ttyS4`) | Chọn `/dev/ttyUSB0` |

**Lệnh dò nhanh:**

```bash
ros2 node list                                   # có /esp32_base?
ros2 topic hz /odom                              # ~26–30 Hz?
ros2 topic hz /scan                              # ~5 Hz?
ros2 run tf2_ros tf2_echo odom base_footprint    # ra số đều đặn?
ros2 run tf2_ros tf2_echo map odom               # SLAM đã chạy?
```

---

## 14. Quy trình chạy hằng ngày và bảng lệnh

### Lấy code mới

VS Code → **Source Control** → `...` → **Stash** → **Pull** → **Pop Stash**. Nếu có file mới trong
`ros2_ws`:

```bash
cd ~/esp32-4wd-amr-ros2-humble/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Nếu `firmware_esp32` đổi: mở PlatformIO → **→ Upload**.

### Một buổi chạy (không encoder)

1. Bật pin, chờ LED **sáng đứng** sau khi chạy launch.
2. **Lần đầu (vẽ bản đồ):**
   ```bash
   ros2 launch amr_bringup slam.launch.py encoders:=false
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.1 -p turn:=0.3
   ros2 run amr_bringup save_map
   ```
3. **Các lần sau (tự đi):**
   ```bash
   ros2 launch amr_bringup navigation.launch.py encoders:=false posegraph:=~/maps/amr_map
   ```
   RViz: (2D Pose Estimate nếu cần) → **2D Goal Pose**.
4. Xong: Ctrl+C các terminal, **tắt công tắc pin**.

### Bảng lệnh

| Việc | Lệnh |
|---|---|
| Lái tay | `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.1 -p turn:=0.3` |
| SLAM không encoder | `ros2 launch amr_bringup slam.launch.py encoders:=false` |
| Nav2 vẽ mới | `ros2 launch amr_bringup navigation.launch.py encoders:=false` |
| Nav2 dùng bản đồ cũ | `ros2 launch amr_bringup navigation.launch.py encoders:=false posegraph:=~/maps/amr_map` |
| Lưu bản đồ | `ros2 run amr_bringup save_map [~/maps/ten]` |
| Agent chạy riêng | `docker run -it --rm --net=host microros/micro-ros-agent:humble udp4 --port 8888` rồi thêm `agent:=none` vào launch |
| Dọn agent kẹt | `pkill -f micro_ros_agent` và `docker rm -f amr_micro_ros_agent` |
| Xem domain | `echo $ROS_DOMAIN_ID` |

---

## 15. Câu hỏi tự kiểm tra

Tự trả lời trước, rồi bấm để xem đáp án.

<details><summary>1. Vì sao cần micro-ROS agent? Không có nó thì sao?</summary>

ESP32 chạy micro-ROS, laptop chạy DDS; agent phiên dịch giữa hai bên. Không có agent: laptop không thấy
`/odom`, `/tf`, ESP32 không nhận `/cmd_vel`; SLAM/Nav2 báo lỗi TF, xe không chạy (LED nháy chậm,
`agent=--`).
</details>

<details><summary>2. Lệnh tiến 0,10 m/s. Ở chế độ không encoder, duty mỗi motor là bao nhiêu?</summary>

`ω_bánh = 0,10 / 0,055 = 1,82 rad/s`; `duty = 0,30 + 0,70 × 1,82 / 10 ≈ 0,43` → khoảng **43 %**.
</details>

<details><summary>3. Quay tại chỗ 0,3 rad/s thì mỗi bánh chạy thế nào?</summary>

`v = ±ω·L/2 = ±0,3 × 0,1 = ±0,03 m/s`: bánh phải tiến, bánh trái lùi, mỗi bánh `0,55 rad/s`.
</details>

<details><summary>4. Encoder đếm 2992 tick ở mỗi bánh. Xe đi bao xa?</summary>

`2992 / 1496 = 2 vòng`; `2 × 0,3456 = 0,69 m`, đi thẳng (hai bánh bằng nhau).
</details>

<details><summary>5. Trên RViz, frame nào đứng yên? Frame odom nằm đâu khi không encoder?</summary>

`map` đứng yên (Fixed Frame). Không encoder thì `odom → base_footprint` luôn bằng 0 nên `odom` dính ngay
dưới xe, đi theo xe.
</details>

<details><summary>6. Local costmap và global costmap khác nhau thế nào?</summary>

Global phủ cả bản đồ, planner dùng để tìm đường. Local là ô 3 × 3 m quanh xe, cập nhật liên tục từ
LiDAR, controller dùng để né vật cản gần.
</details>

<details><summary>7. Thấy lỗi "Message Filter dropping message". Kiểm tra gì đầu tiên?</summary>

Serial Monitor: `agent=ON` chưa? Rồi `ros2 run tf2_ros tf2_echo odom base_footprint`. Thiếu TF từ ESP32
là nguyên nhân phổ biến nhất.
</details>

<details><summary>8. Vì sao khi không encoder không dùng AMCL mà dùng slam_toolbox?</summary>

AMCL dự đoán chuyển động bằng odom rồi dùng LiDAR sửa. Odom đứng yên → AMCL tưởng xe không bao giờ di
chuyển. slam_toolbox định vị chỉ bằng so khớp LiDAR, không cần odom.
</details>

<details><summary>9. Vì sao xe tự reset khi bắt đầu chạy, và sửa thế nào?</summary>

Motor kéo dòng lớn lúc khởi động → áp tụt (brownout) → ESP32 reset. Sạc pin, thêm tụ 470–1000 µF ở
VIN–GND, dây nguồn chắc, GND chung.
</details>

<details><summary>10. Muốn dùng lại bản đồ khi không encoder thì phải lưu thế nào?</summary>

Lưu bằng `ros2 run amr_bringup save_map` (có `.posegraph` + `.data`), không chỉ `map_saver_cli`. Dùng
lại bằng `posegraph:=~/maps/amr_map`.
</details>

<details><summary>11. Thêm một file cấu hình mới vào amr_bringup thì có cần colcon build không?</summary>

Có. `--symlink-install` chỉ giúp **sửa** file đã có không cần build; file **mới** phải build để được cài
vào `install/`.
</details>

<details><summary>12. Kể lại: bấm 2D Goal Pose → bánh quay.</summary>

RViz gửi đích → Nav2 planner tìm đường trên global costmap → controller tính `/cmd_vel` theo đường và
local costmap → velocity smoother → agent → Wi-Fi → ESP32 nhận `/cmd_vel` → tính tốc độ từng bánh (động
học vi sai) → duty PWM (vòng hở hoặc PID) → L298N → motor quay. Trong lúc đó LiDAR → `/scan` → SLAM cập
nhật vị trí → Nav2 điều chỉnh tiếp.
</details>

---

**Tiếp theo:** khi có đồng hồ vạn năng, sửa encoder ([Phụ lục E, Phần B](phu_luc_e_chay_khong_encoder.md))
rồi chạy lại Buổi 05, 06, 08 để có odometry thật, Nav2 nhanh và chắc hơn.
