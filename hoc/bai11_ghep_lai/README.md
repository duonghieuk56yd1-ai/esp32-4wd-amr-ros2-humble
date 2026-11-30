# Bài 11 — Ghép tất cả: chạy dự án robot đầy đủ

## 1. Mục tiêu

Chạy **firmware và phần ROS 2 đầy đủ** của dự án, và nhận ra mỗi phần đến từ bài nào. Sau bài này,
không còn file nào trong dự án là "hộp đen".

## 2. Hiểu trước: bản đồ "bài học → dự án"

```
  ESP32 (firmware_esp32/)                                   Laptop (ros2_ws/)
 ┌─────────────────────────────────────────┐           ┌──────────────────────────────────┐
 │ main.cpp        LED trạng thái  (B1,B2) │           │ micro-ROS Agent          (B7)    │
 │ microros_task   Wi-Fi           (B3)    │  UDP 8888 │ robot_state_publisher    (B10)   │
 │                 /odom /tf /joint_states ├──────────►│ RViz                     (B5,B10)│
 │                 publisher       (B7)    │◄──────────┤ teleop → /cmd_vel        (B5)    │
 │                 /cmd_vel subscriber (B8)│           │                                  │
 │ control_task    PID, odometry           │  UDP 8889 │ amr_lidar_bridge → /scan (B4,B6) │
 │ encoders.cpp    ngắt quadrature (B9)    │──────────►│                                  │
 │ lidar_task      gửi gói UDP     (B4)    │           │ amr_description: URDF    (B10)   │
 └─────────────────────────────────────────┘           └──────────────────────────────────┘
```

| File trong dự án | Bạn đã học ở | Phần **mới** chưa học (đọc sau) |
|---|---|---|
| `firmware_esp32/src/main.cpp` | Bài 1, 2: LED, `millis()`, Serial | Khởi tạo các task FreeRTOS |
| `firmware_esp32/include/secrets.h` | Bài 3: tách mật khẩu | – |
| `firmware_esp32/src/microros_task.cpp` | Bài 3, 7, 8: Wi-Fi, publisher, subscriber, ping Agent | Bọc hàm đọc UDP làm nhịp tim; kết nối lại không cần khởi động lại; đồng bộ giờ |
| `firmware_esp32/src/encoders.cpp` | Bài 9: ngắt, bảng giải mã | Đọc thanh ghi GPIO trực tiếp |
| `firmware_esp32/src/control_task.cpp` | Bài 2, 8: vòng lặp định kỳ, dùng lệnh `/cmd_vel` | **PID**, **odometry**, FAILSAFE / FAULT |
| `firmware_esp32/src/lidar_task.cpp` | Bài 4: gửi gói UDP | Đọc LiDAR qua UART, đóng gói nhị phân |
| `firmware_esp32/include/robot_config.h` | Bài 9: `ENCODER_PPR`, bán kính bánh | Hệ số PID, giới hạn tốc độ |
| `ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro` | Bài 10: link, joint | xacro (biến, phép tính), collision, inertial |
| `ros2_ws/src/amr_lidar_bridge/.../bridge_node.py` | Bài 4, 6: socket UDP, node Python | Giải mã gói, `LaserScan` |
| `ros2_ws/src/amr_bringup/launch/bringup.launch.py` | Bài 5, 7, 10: các lệnh chạy bằng tay | Launch file: gom nhiều node vào một lệnh |

**Hai kiến thức mới quan trọng nhất** (dự án đã làm sẵn, đọc khi bạn sẵn sàng):

* **PID** (`lib/amr_core/src/amr_pid.cpp`): so sánh tốc độ **muốn** (từ `/cmd_vel`) với tốc độ
  **đo được** (từ encoder), rồi tăng hoặc giảm công suất motor cho tới khi bằng nhau.
* **Odometry** (`lib/amr_core/src/amr_diff_drive.cpp`): từ quãng đường hai bánh lăn (Bài 9), tính
  xe đã đi tới bao xa và xoay bao nhiêu độ, rồi phát lên `/odom`.

## 3. Làm

Làm theo tài liệu **[giai đoạn 1](../../docs/GIAI_DOAN_1_ESP32_LAPTOP.md)**, từ Bước 0 tới Bước 8.
Mỗi bước ở đó dùng lại kiến thức bạn đã có:

| Bước giai đoạn 1 | Dùng lại |
|---|---|
| 1. Xem xe FreeCAD trên RViz | Bài 10 |
| 2. Khai báo Wi-Fi, IP laptop, mở cổng 8888 | Bài 3, 4 |
| 3–4. Nạp firmware, đọc log Serial và LED | Bài 1, 2 |
| 5. Bật Agent + RViz bằng `bringup.launch.py` | Bài 7, 10 |
| 6. `ros2 topic list / hz / echo`, cây TF | Bài 5 |
| 7. Giả lập encoder bằng 2 dây, bánh 3D quay | Bài 9 |
| 8. Lái bằng bàn phím, FAILSAFE, FAULT | Bài 5, 8 |

## 4. Kết quả đúng

Đánh dấu đủ 9 ô trong "Bảng tự kiểm tra cuối giai đoạn 1" ở cuối tài liệu giai đoạn 1.

## 5. Nếu sai

Mỗi bước giai đoạn 1 có bảng "Nếu sai" riêng. Khi hỏi, gửi kèm **log Serial** (terminal T1) và **log
launch** (terminal T2).

## 6. Tự thử: đọc code dự án

Mở từng file, tìm đúng đoạn tương ứng với bài đã học:

1. `firmware_esp32/src/microros_task.cpp`: tìm chỗ tạo publisher `/odom` và subscriber `/cmd_vel`.
   Một cái dùng `..._init_default` như Bài 7, cái kia dùng `..._init_best_effort`. Đọc chú thích
   ngay phía trên: vì sao chọn khác nhau?
2. `firmware_esp32/src/control_task.cpp`: tìm `CMD_VEL_TIMEOUT_MS`. Xe làm gì khi quá 0,5 giây không
   có lệnh mới? Vì sao điều này an toàn?
3. `ros2_ws/src/amr_bringup/launch/bringup.launch.py`: tìm chỗ khởi động Agent. Nó tương ứng lệnh
   nào bạn gõ bằng tay ở Bài 7?

<details>
<summary>Gợi ý đáp án</summary>

1. `/odom` dùng `rclc_publisher_init_default` (**reliable**: có xác nhận, gửi lại khi mất) giống
   Bài 7, vì Nav2 chỉ nghe publisher reliable. `/cmd_vel` dùng `rclc_subscription_init_best_effort`
   (**best effort**: mất thì thôi, giống UDP ở Bài 4), để khi Wi-Fi chập chờn, robot không nhận bù
   một loạt **lệnh lái cũ**. Với lệnh lái, lệnh mới nhất mới quan trọng. Kiểu này gọi là **QoS**
   (chất lượng dịch vụ) của topic.
2. Tốc độ đặt về 0, xe tự dừng. Nếu laptop treo, Wi-Fi chập chờn hay bạn lỡ tắt bàn phím, xe không
   chạy mãi theo lệnh cuối cùng.
3. `ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888` (hoặc lệnh `docker run` nếu không có
   gói Agent).
</details>

## 7. Tiếp theo

Khi có thêm linh kiện, làm tiếp theo [README chính](../../README.md):

* motor + driver TB6612 + pin: **Bước 2** (lái thật, hiệu chỉnh odometry);
* LiDAR: **Bước 3** (SLAM vẽ bản đồ) và **Bước 4** (Nav2 tự dẫn đường).
