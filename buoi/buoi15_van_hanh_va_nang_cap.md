# Buổi 15 — Vận hành hằng ngày, dò lỗi có hệ thống, hướng nâng cấp

## 1. Mục tiêu

* Có quy trình bật/tắt robot gọn, an toàn, dùng hằng ngày.
* Biết **dò lỗi theo tầng**: tìm ra lỗi nằm ở đâu thay vì đoán.
* Biết hướng đi tiếp nếu muốn robot làm được nhiều hơn.

## 2. Quy trình hằng ngày

### Bật

1. Kiểm tra pin (còi báo pin yếu không kêu; đo ≥ 11,1 V).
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
3. Pin LiPo: không để cạn; cất ở mức lưu trữ (~3,8 V/cell = 11,4 V) nếu lâu không dùng.

## 3. Dò lỗi theo tầng

Hệ thống có nhiều tầng chồng lên nhau. **Kiểm tra từ dưới lên**: tầng dưới hỏng thì tầng trên chắc
chắn hỏng theo, nên sửa tầng trên trước chỉ mất thời gian.

| Tầng | Kiểm tra | Đúng | Buổi |
|---|---|---|---|
| 1. Nguồn | đo áp pin, 5 V, 3,3 V | 11–12,6 V / 5,0 V / 3,3 V | 08 |
| 2. ESP32 + Wi-Fi | LED; `[STAT] wifi=OK rssi=` | LED không nháy nhanh; RSSI > −70 | 02 |
| 3. Kết nối laptop | `[STAT] agent=ON link=` | `ON`, link < 100 ms | 03 |
| 4. Topic | `ros2 topic hz /odom` / `/scan` | ~30 Hz / 4–7 Hz | 03, 05 |
| 5. Cây TF | `ros2 run tf2_tools view_frames` | liền mạch (thêm `map` khi chạy SLAM/Nav2) | 03, 13 |
| 6. Chuyển động | `[STAT] state=` `wL=đo/đặt` | `RUN`, đo bám đặt | 09, 10 |
| 7. Độ chính xác | đi 1 m, quay 5 vòng | sai < 2 cm, < 10° | 11 |
| 8. LiDAR | vật phía trước hiện phía trước | đúng hướng | 05, 12 |
| 9. Bản đồ / định vị | chấm LiDAR trùng tường | trùng | 13, 14 |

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
| Kiến trúc ESP32 ↔ laptop qua Wi-Fi | 01–03 | micro-ROS, Agent, topic, TF, FreeRTOS 3 task |
| An toàn | 03, 08, 10 | FAILSAFE, FAULT, timeout lệnh, sơ đồ nguồn chống brownout |
| Mô hình robot | 04 | URDF/xacro, các con số phải khớp firmware |
| Cơ khí | 07 | 3 điều kiện hình học (đồng trục, nằm ngang, LiDAR thoáng), trọng tâm, vị trí anten |
| Truyền động | 09–10 | TB6612, PWM, encoder ×4, động học vi sai, PID |
| Đo lường | 05, 11–12 | LiDAR → `/scan`, điều tốc motor quét, odometry và hiệu chỉnh |
| Tự hành | 06, 13–14 | SLAM (cầm tay và trên xe), so khớp vòng quét, `map → odom`, AMCL, costmap, planner, controller |

Đến đây, mỗi file trong repo đều đã xuất hiện ít nhất một lần trong lộ trình. Khi muốn sửa gì, bạn đã
biết nó nằm ở đâu và ảnh hưởng tới phần nào.
