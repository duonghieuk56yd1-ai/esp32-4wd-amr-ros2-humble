# Buổi 12 — Vận hành hằng ngày, dò lỗi, trình bày và nâng cấp

## 1. Mục tiêu

* Có quy trình bật/tắt robot gọn, an toàn, dùng hằng ngày.
* Biết **dò lỗi theo tầng**: tìm ra lỗi nằm ở đâu thay vì đoán.
* Chuẩn bị **trình bày** dự án: demo theo thứ tự, trả lời câu hỏi hay gặp.
* Biết hướng đi tiếp nếu muốn robot làm được nhiều hơn.

## 2. Quy trình hằng ngày

### Bật

1. Kiểm tra pin: đo ≥ 11,1 V.
2. Laptop: Wi-Fi đúng mạng; `hostname -I` vẫn là IP đã nạp vào firmware.
3. Bật công tắc robot. Chờ **LED nháy chậm** (có Wi-Fi, chờ Agent).
4. Chạy **một** trong các lệnh:

| Muốn | Lệnh |
|---|---|
| Xem robot, lái tay | `ros2 launch amr_bringup bringup.launch.py` |
| Vẽ bản đồ | `ros2 launch amr_bringup slam.launch.py` |
| Tự dẫn đường | `ros2 launch amr_bringup navigation.launch.py` |

5. Chờ **LED sáng liên tục**.
6. Lái tay (nếu cần):
   `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.8`

### Tắt

1. `Ctrl+C` ở các terminal (teleop trước, launch sau).
2. Tắt công tắc robot.
3. Pin 3S: không để cạn (dưới 9,9 V); cất ở mức lưu trữ (~3,8 V/cell = 11,4 V) nếu lâu không dùng.

## 3. Dò lỗi theo tầng

Hệ thống có nhiều tầng chồng lên nhau. **Kiểm tra từ dưới lên**: tầng dưới hỏng thì tầng trên chắc
chắn hỏng theo, nên sửa tầng trên trước chỉ mất thời gian.

| Tầng | Kiểm tra | Đúng | Buổi |
|---|---|---|---|
| 1. Nguồn | đo áp pin, buck 5 V, cột V 3,3 V | 11–12,6 V / 5,0 V / 3,3 V | 02 |
| 2. ESP32 + Wi-Fi | LED; `[STAT] wifi=OK rssi=` | LED không nháy nhanh; RSSI > −70 | 03 |
| 3. Kết nối laptop | `[STAT] agent=ON link=` | `ON`, link < 100 ms | 04 |
| 4. Topic | `ros2 topic hz /odom` / `/scan` | ~30 Hz / 4–5 Hz | 04, 09 |
| 5. Cây TF | `ros2 run tf2_tools view_frames` | liền mạch (thêm `map` khi chạy SLAM/Nav2) | 04, 10 |
| 6. Chuyển động | `[STAT] state=` `wL=đo/đặt` | `RUN`, đo bám đặt | 05, 06 |
| 7. Độ chính xác | đi 1 m, quay 5 vòng | sai < 2 cm, < 10° | 08 |
| 8. LiDAR | vật phía trước hiện phía trước | đúng hướng | 09 |
| 9. Bản đồ / định vị | chấm LiDAR trùng tường | trùng | 10, 11 |

**Bảng tra lỗi đầy đủ:** [README mục 10](../README.md#10-xử-lý-sự-cố).

**Khi hỏi người khác**, luôn gửi: tầng nào đã kiểm tra đúng, 2 dòng `[STAT]` mới nhất, log lỗi trong
terminal.

## 4. Hướng nâng cấp (khi đã chạy ổn)

| Nâng cấp | Lợi ích | Bắt đầu từ đâu |
|---|---|---|
| **IMU** (cảm biến quay MPU6050/BNO055 trên I2C, chân GPIO 21/22 đã để dành) | Góc quay chính xác hơn encoder, nhất là khi bánh trượt | Thêm đọc IMU trong firmware; trên laptop dùng `robot_localization` (EKF) gộp `/odom` + IMU; đặt `PUBLISH_ODOM_TF 0` trong `robot_config.h` để EKF phát TF thay ESP32 |
| **Đi theo nhiều điểm** (waypoints) | Tuần tra, giao đồ theo lộ trình | Nav2 đã bật sẵn `waypoint_follower`; dùng công cụ "Waypoint / Nav Through Poses" trong panel Navigation 2 của RViz |
| **Báo pin** | Biết lúc nào phải sạc, tự dừng khi pin yếu | Cầu phân áp từ pin vào một chân ADC của ESP32, phát `sensor_msgs/BatteryState` |
| **Tốc độ cao hơn** | Đi nhanh hơn | Tăng dần `desired_linear_vel` (Nav2) và `MAX_LINEAR_VEL_MPS` (firmware); kiểm tra lại PID và bản đồ |
| **Nhiều robot cùng mạng** | Hai robot cùng một Wi-Fi | Mỗi robot một `ROS_DOMAIN_ID`, cổng UDP riêng; `allowed_source_ip` trong `lidar_bridge.yaml` |
| **Hình xe đẹp trên RViz** | Trình bày, báo cáo | [ros2_ws/docs/FREECAD_URDF.md](../ros2_ws/docs/FREECAD_URDF.md) |

## 5. Bạn đã đi qua những gì

| Phần | Buổi | Hiểu được |
|---|---|---|
| Phần cứng | 02 | Đường nguồn 3S → cầu chì → L298N + buck 5 V; GND chung; encoder 3,3 V; LiDAR 4 dây qua 1 kΩ |
| Kiến trúc ESP32 ↔ laptop qua Wi-Fi | 01, 03–04 | micro-ROS, Agent, topic, TF, FreeRTOS 3 task |
| An toàn | 04, 06 | FAILSAFE, FAULT, timeout lệnh |
| Truyền động | 05–06 | L298N băm xung trên chân IN, encoder ×4, động học vi sai, PID |
| Mô hình robot | 07 | URDF/xacro, các con số phải khớp firmware |
| Đo lường | 08–09 | odometry và hiệu chỉnh; LiDAR → `/scan`, hướng, đồng bộ thời gian |
| Tự hành | 10–11 | SLAM, so khớp vòng quét, `map → odom`, AMCL, costmap, planner, controller |

## 6. Trình bày dự án

### 6.1. Demo theo thứ tự (mỗi bước chứng minh một tầng)

1. **Sơ đồ khối** (Buổi 01, 3.1): ESP32 lo "tay chân", laptop lo "suy nghĩ", nói qua Wi-Fi.
2. **Bật robot**: LED nháy chậm → chạy `bringup.launch.py` → LED sáng liên tục. Chỉ dòng `[STAT]`.
3. **Lái tay** bằng teleop: xe 3D trên RViz chạy theo xe thật.
4. **Rút Wi-Fi laptop** khi xe đang chạy: xe tự dừng trong 0,5 s (FAILSAFE).
5. **Mở bản đồ đã vẽ** (Buổi 10) hoặc vẽ trực tiếp một vòng ngắn.
6. **Nav2**: bấm **Nav2 Goal**, xe tự đi; đặt một hộp chắn đường, xe vòng qua.

### 6.2. Câu hỏi hay gặp

| Hỏi | Trả lời ngắn |
|---|---|
| URDF viết thế nào? | Đo xe thật → chọn gốc `base_link` ở tâm trục bánh → xacro: link + joint, bánh `continuous`, LiDAR `fixed` → test tự động so số với firmware ([Buổi 07, mục 3.5](buoi07_mo_hinh_xe_urdf.md)) |
| Vì sao không chạy ROS trên ESP32? | ESP32 yếu; micro-ROS cho nó là một node ROS 2 nhỏ, việc nặng (SLAM, Nav2) để laptop |
| Odometry tính thế nào? | Đếm tick encoder (1496 tick/vòng) → quãng đường mỗi bánh → động học vi sai → (x, y, góc) |
| Sao phải hiệu chỉnh? | Lốp lún, tiếp đất cả mặt: r, L hiệu dụng khác số đo thước. Đi 1 m, quay 5 vòng rồi tính lại |
| PID để làm gì? | Giữ bánh đúng tốc độ dù pin yếu đi hay sàn khác nhau |
| SLAM khác odometry ở đâu? | Odometry trôi dần; SLAM dùng LiDAR so với tường để sửa, phát `map → odom` |
| L298N sao không cần chân ENA/ENB? | Giữ jumper để EN luôn bật, băm PWM trên chân IN: tiết kiệm 2 chân, vẫn đủ tiến/lùi/phanh |
| Mất Wi-Fi thì sao? | Quá 0,5 s không nghe laptop → FAILSAFE khoá motor; có lại cũng không tự chạy, phải có lệnh mới |

Đến đây, mỗi file trong repo đều đã xuất hiện ít nhất một lần trong lộ trình. Khi muốn sửa gì, bạn đã
biết nó nằm ở đâu và ảnh hưởng tới phần nào.
