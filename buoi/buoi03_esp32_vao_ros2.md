# Buổi 03 — ESP32 vào ROS 2: topic, TF, RViz và cơ chế an toàn

## 1. Mục tiêu

* Chạy phần laptop của dự án (`bringup.launch.py`), hiểu nó khởi động những gì.
* Thấy ESP32 xuất hiện trong ROS 2; kiểm tra từng topic, cây TF.
* Hiểu **máy trạng thái an toàn** của firmware (FAILSAFE, IDLE, RUN, FAULT) và thử từng trạng thái
  **trước khi** có motor thật.

## 2. Chuẩn bị

* Xong Buổi 02: ESP32 đã có firmware, LED nháy chậm.
* ESP32 cắm USB vào laptop (vừa cấp điện, vừa xem log).
* 2 sợi dây cắm (jumper), dùng ở bước 4.5.
* Mở sẵn **3 terminal**: **T1** log Serial, **T2** bringup, **T3** kiểm tra và lái.

## 3. Hiểu dự án

### 3.1. `bringup.launch.py` khởi động những gì

File: `ros2_ws/src/amr_bringup/launch/bringup.launch.py`. Một **launch file** là kịch bản chạy
nhiều node cùng lúc, thay vì gõ từng lệnh ở từng terminal.

```
bringup.launch.py
├── micro-ROS Agent  (UDP 8888)  ← "phiên dịch" cho ESP32. Tham số agent:=auto: dùng gói ROS
│                                   nếu có, không thì dùng Docker
├── lidar_bridge     (UDP 8889)  ← nhận gói LiDAR → /scan  (chưa có LiDAR: chỉ cảnh báo)
└── display.launch.py (gói amr_description)
    ├── robot_state_publisher    ← đọc URDF + /joint_states → TF của từng bộ phận
    └── RViz (robot_view.rviz)   ← hiển thị
```

### 3.2. Cây toạ độ TF: ai phát cái gì

```
odom                         ← gốc: vị trí xe lúc ESP32 khởi động
 └── base_footprint          ← điểm trên mặt đất, dưới tâm trục bánh   [ESP32 phát, 30 lần/giây]
      └── base_link          ← tâm trục 2 bánh                        ┐
           ├── left_wheel_link                                         │ [robot_state_publisher
           ├── right_wheel_link                                        │  phát, tính từ URDF
           ├── caster_wheel_link                                       │  + /joint_states]
           └── laser_frame   ← tâm LiDAR                               ┘
```

* `odom → base_footprint` **do ESP32 tính** từ encoder: xe đã đi bao xa, quay bao nhiêu so với lúc
  bật. Đây là **odometry**.
* Phần dưới **do laptop tính** từ mô hình URDF (Buổi 04) và góc bánh trong `/joint_states`.
* Buổi 06 và 13 sẽ thêm một tầng trên cùng: `map → odom`.

### 3.3. Máy trạng thái an toàn (`control_task.cpp`)

Robot thật có thể gây nguy hiểm: lao vào chân người, rơi khỏi bàn, cháy motor. Firmware luôn ở một
trong 4 trạng thái:

```
   bật nguồn                                   mất liên lạc laptop > 0,5 s
       │                                   ┌──────────────────────────────────┐
       ▼                                   │                                  │
 ┌───────────┐  có kết nối + /cmd_vel MỚI  ┌┴─────┐  có lệnh khác 0   ┌──────┐ │
 │ FAILSAFE  │ ──────────────────────────► │ IDLE │ ────────────────► │ RUN  │─┤
 │ motor khoá│ ◄────────────────────────── │đứng  │ ◄──────────────── │chạy  │ │
 └───────────┘                             └──────┘  dừng hẳn         └──┬───┘ │
                                              ▲                          │     │
                                              │ nhận /cmd_vel = 0        │ PID đẩy công suất tối đa
                                           ┌──┴────┐                     │ mà bánh không quay > 1 s,
                                           │ FAULT │ ◄───────────────────┘ hoặc quay NGƯỢC chiều lệnh
                                           │ ngắt  │
                                           └───────┘
```

| Trạng thái | Khi nào | Motor |
|---|---|---|
| **FAILSAFE** | Lúc mới bật; hoặc quá `FAILSAFE_TIMEOUT_MS` (500 ms) không nghe gì từ laptop | **Phanh, khoá** |
| **IDLE** | Đã kết nối, đã có lệnh mới, đang đứng yên | Phanh nhẹ, sẵn sàng |
| **RUN** | Đang có lệnh lái | PID điều khiển |
| **FAULT** | Bánh kẹt / mất encoder / motor quay ngược chiều lệnh | **Ngắt**, LED nháy kép |

Thêm một lớp an toàn: **`CMD_VEL_TIMEOUT_MS` = 500 ms**. Quá 0,5 giây không có lệnh lái **mới** thì
tốc độ đặt về 0 (dừng mềm). Nếu laptop treo, xe không chạy mãi theo lệnh cuối cùng.

**Vì sao sau FAILSAFE phải có lệnh MỚI mới chạy lại?** Giả sử Wi-Fi mất khi đang ra lệnh "đi tới".
Wi-Fi có lại, nếu firmware dùng lệnh cũ, xe sẽ tự lao đi trong khi bạn không để ý. Bắt buộc lệnh mới
nghĩa là **con người phải chủ động** ra lệnh lại.

## 4. Làm

### 4.1. Mở log Serial (T1)

```bash
cd ~/esp32-4wd-amr-ros2-humble/firmware_esp32 && pio device monitor
```

### 4.2. Chạy bringup (T2)

```bash
ros2 launch amr_bringup bringup.launch.py
```

**Phải thấy:**

* T1: `Da ket noi micro-ROS agent (node 'esp32_base', ...)`, rồi `Dong bo thoi gian voi agent OK`,
  rồi `[STAT] ... agent=ON link=...ms state=FAILSAFE`.
* LED **sáng liên tục**.
* T2: log của Agent (`session established`...) và cảnh báo
  `Chưa nhận được gói LiDAR nào trên UDP 8889`. Cảnh báo này **bình thường** khi chưa có LiDAR.
* RViz mở, có xe 3D.

### 4.3. Kiểm tra từng topic (T3)

```bash
ros2 node list
```

Có `/esp32_base` (chính là ESP32), `/robot_state_publisher`, `/lidar_bridge`, `/rviz2`...

```bash
ros2 topic list
```

Có `/cmd_vel`, `/odom`, `/joint_states`, `/tf`, `/tf_static`, `/scan`, `/robot_description`.

```bash
ros2 topic hz /odom
```

Khoảng **30 Hz** (`ODOM_PUBLISH_HZ` trong `robot_config.h`). `Ctrl+C` để dừng.

```bash
ros2 topic echo /odom --once
```

Đọc phiếu: `header.frame_id: odom`, `child_frame_id: base_footprint`, `pose.pose.position` toàn 0
(xe chưa đi đâu).

```bash
ros2 topic echo /joint_states --once
```

`name: [left_wheel_joint, right_wheel_joint]`. **Hai tên này phải trùng tên joint trong URDF**
(`robot_config.h` nhóm 6 và file xacro), nếu không bánh 3D không quay. Test tự động đã kiểm tra điều
này cho bạn.

### 4.4. Xem cây TF (T3)

```bash
cd /tmp && ros2 run tf2_tools view_frames
```

Mở `frames_*.pdf` vừa tạo (`xdg-open frames_*.pdf`). Cây phải liền mạch như mục 3.2, và mỗi cạnh ghi
ai phát (`Broadcaster`), bao nhiêu lần/giây.

### 4.5. Làm bánh 3D quay bằng 2 sợi dây

Thí nghiệm này chạy trọn đường dữ liệu **chân encoder → ngắt → odometry → micro-ROS → `/joint_states`
→ RViz**, khi chưa có motor.

* Cắm một đầu của **cả hai** dây vào **GND** của ESP32. **Không bao giờ** dùng chân 5V/VIN.
* Bánh trái: kênh A = **D18**, kênh B = **D19**.
* Làm đúng thứ tự **"B vào trước, B ra trước"**: chạm D19 → chạm D18 → nhả D19 → nhả D18.

Mỗi chu kỳ, T1 báo `tick=(4,0)` tăng thêm 4, tức bánh lăn tới khoảng 1°. Chạm một dây không đủ: chạm
vào là −1, nhả ra là +1, tổng bằng 0. Giải thích chi tiết ở [hoc/bai09](../hoc/bai09_encoder/).

### 4.6. Thử lệnh lái và cơ chế an toàn (T3)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.8
```

Bấm chuột vào T3 để phím có tác dụng. Lần lượt:

| Làm | T1 phải in | Giải thích |
|---|---|---|
| Nhấn `i` **một lần** | `Ket noi OK + co /cmd_vel moi -> cho phep chay`, rồi `state=RUN cmd=(0.15,0.00) wL=0.00/4.62` | Lệnh mới mở khoá FAILSAFE. Bánh cần 4,62 rad/s (= 0,15 m/s ÷ 0,0325 m) nhưng đo được 0 vì chưa có motor |
| Chờ 1 giây | `state=IDLE` | Quá 0,5 s không có lệnh mới, tốc độ đặt về 0 |
| **Giữ** `i` khoảng 3 giây | `FAULT: banh TRAI khong quay du duty=...`, LED nháy kép | PID đẩy công suất tới tối đa mà bánh không quay → firmware kết luận kẹt hoặc mất encoder, ngắt motor |
| Nhấn `k` | `Nhan /cmd_vel = 0 -> xoa loi dong co` | Lệnh dừng xoá lỗi |
| Ở T2 nhấn `Ctrl+C` (tắt Agent) | Mất liên lạc, `state=FAILSAFE`, LED nháy chậm | Quá 0,5 s không nghe laptop thì khoá motor |
| Chạy lại bringup ở T2 | ESP32 tự kết nối lại (không cần reset) | Nhưng vẫn **khoá** tới khi bạn nhấn phím mới |

## 5. Kiểm tra cuối buổi

- [ ] LED sáng liên tục; `[STAT]` có `agent=ON`
- [ ] `ros2 topic hz /odom` khoảng 30 Hz
- [ ] Cây TF liền mạch từ `odom` tới các bánh và `laser_frame`
- [ ] Chu kỳ 2 dây làm `tick` tăng/giảm đúng 4
- [ ] Thấy đủ `FAILSAFE → IDLE → RUN → FAULT → IDLE`, và tự kết nối lại sau khi tắt Agent
- [ ] Giải thích được vì sao sau FAILSAFE phải có lệnh **mới** xe mới chạy

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| LED nháy chậm mãi, `agent=--` | `AGENT_IP` ≠ `hostname -I`; ufw chặn 8888; laptop và ESP32 khác mạng |
| T2 báo không tìm thấy `micro_ros_agent` | Chưa build Agent (Buổi 01, 4.3) |
| `agent=ON` nhưng `ros2 topic list` thiếu `/odom` | `ROS_DOMAIN_ID` laptop phải là 0; chạy `ros2 daemon stop` rồi thử lại |
| Kết nối rồi lại mất liên tục, log `FAILSAFE` | Chưa tắt tiết kiệm điện Wi-Fi laptop (README 4.5); RSSI yếu |
| RViz: RobotModel đỏ `No transform from [left_wheel_link]` | Chưa có `/joint_states`: ESP32 chưa kết nối |

## 7. Ghi vào sổ tay

`link=...ms` thường thấy trong `[STAT]`. Nếu hay vượt 100 ms, Wi-Fi chỗ bạn chưa ổn.

**Buổi sau:** [Buổi 04 — Mô hình xe](buoi04_mo_hinh_xe.md)
