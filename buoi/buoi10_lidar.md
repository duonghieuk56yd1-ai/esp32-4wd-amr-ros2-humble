# Buổi 10 — LiDAR: từ tia laser tới `/scan`

## 1. Mục tiêu

* Hiểu dữ liệu LiDAR đi từ cảm biến → ESP32 → Wi-Fi → laptop → topic `/scan` như thế nào.
* Đấu LiDAR, thấy các chấm đỏ bao quanh xe trên RViz.
* Kiểm tra **hướng** của scan đúng với thực tế (không lật gương, không xoay lệch). Đây là điều kiện
  bắt buộc trước khi chạy SLAM.

## 2. Chuẩn bị

* Xong Buổi 09.
* LiDAR YDLIDAR X2/X2L hoặc Camsense X1.
* Bảng nối dây: [README mục 3.4](../README.md#34-lidar--esp32-serial2-115200-baud).

## 3. Hiểu dự án

### 3.1. LiDAR hoạt động thế nào

Đầu LiDAR **quay tròn** khoảng 5–7 vòng mỗi giây. Nó bắn tia laser, đo thời gian hoặc góc phản xạ để
biết vật cản ở mỗi hướng cách bao xa. Mỗi giây nó gửi vài nghìn cặp **(góc, khoảng cách)** qua cổng
nối tiếp (UART, 115200 baud) vào **GPIO 16** của ESP32.

### 3.2. Hành trình của dữ liệu

```
 LiDAR ──UART──► ESP32 lidar_task (lõi 0)                     Laptop
                 │ thư viện kaiaai/LDS giải mã từng điểm
                 │ gom 1 vòng → 360 ô (1°/ô), mỗi ô giữ
                 │   khoảng cách gần nhất
                 │ đóng gói nhị phân "AMRL"                    amr_lidar_bridge
                 └──── 1 gói UDP / vòng, cổng 8889 ─────────►  giải mã gói → /scan
                                                               (sensor_msgs/LaserScan,
                                                                frame_id = laser_frame)
```

| Phần | File | Ghi chú |
|---|---|---|
| Đọc LiDAR, gom vòng quét | `firmware_esp32/src/lidar_task.cpp` | chạy trên **lõi 0** (cùng lõi với Wi-Fi), không làm chậm PID ở lõi 1 |
| Đóng gói | `firmware_esp32/lib/amr_core/src/amr_scan_packet.cpp` | 44 byte đầu (loại LiDAR, số thứ tự, thời gian...) + khoảng cách 360 tia + cường độ |
| Giải mã, phát `/scan` | `ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/` | 38 test, có "gói mẫu" dùng chung với firmware để chắc hai bên hiểu nhau |

**Vì sao LiDAR không đi qua micro-ROS như `/odom`?** Một vòng quét khoảng 1 KB, 7 lần/giây. Đi qua
micro-ROS sẽ nặng và chậm. Một gói UDP gọn, gửi thẳng cho bridge thì nhẹ hơn nhiều.
([hoc/bai04](../hoc/bai04_udp/) có thí nghiệm UDP tương tự.)

**Đồng hồ:** ESP32 đã đồng bộ giờ với laptop (qua Agent), nên mỗi vòng quét được đóng dấu thời gian
**khớp** với `/odom`. SLAM cần điều này để biết xe đang ở đâu đúng lúc LiDAR quét.

### 3.3. Hướng của scan: quy ước ROS

ROS quy định: góc 0° = **phía trước** xe (trục X đỏ), góc tăng **ngược chiều kim đồng hồ** nhìn từ
trên xuống (90° = bên trái). Nhiều LiDAR giá rẻ đếm góc **theo chiều kim đồng hồ**, nên firmware đổi
lại. Hai tham số trong `robot_config.h`:

| Tham số | Sửa khi |
|---|---|
| `LIDAR_ANGLE_CLOCKWISE` (0/1) | Scan trên RViz bị **lật gương**: vật bên trái hiện bên phải |
| `LIDAR_YAW_OFFSET_DEG` | Scan bị **xoay lệch**: vật phía trước hiện chếch sang bên. Đơn vị độ, ngược chiều kim đồng hồ là dương |

## 4. Làm

### 4.1. Lắp và đấu dây (tắt công tắc)

LiDAR đã gắn ở Buổi 05: chính giữa tầng trên, **hướng 0° quay về phía trước xe** theo hình vẽ trong
tài liệu của hãng. Lắp lệch một chút không sao, bước 4.4 sẽ đo và bù bằng phần mềm.

| LiDAR | Nối tới |
|---|---|
| 5V | Buck #1 **5 V** |
| GND | GND chung |
| TX | **GPIO 16** |
| RX | GPIO 17 (YDLIDAR, không bắt buộc) |
| M_SCTR | GPIO 15 (YDLIDAR, không bắt buộc) |

Đúng loại LiDAR trong `robot_config.h` nhóm 1 (Buổi 02, 4.3)? Nếu đổi thì nạp lại firmware.

### 4.2. Kiểm tra trên ESP32

Bật công tắc, mở log Serial. Dòng `[STAT]` thứ hai:

```
lidar=OK 7.0Hz valid=325 sent=120 sendErr=0 decErr=0
```

| Mục | Nghĩa | Tốt |
|---|---|---|
| `lidar=OK` | đang nhận dữ liệu từ LiDAR | `OK` (không phải `--`) |
| `7.0Hz` | số vòng quét mỗi giây | X2: ~7, Camsense X1: ~5 |
| `valid` | số tia (trên 360) có khoảng cách hợp lệ ở vòng gần nhất | vài trăm trong phòng |
| `sent`, `sendErr` | số gói UDP đã gửi; số lần gửi lỗi | `sendErr` = 0 |

### 4.3. Kiểm tra trên laptop

Terminal 1:

```bash
ros2 launch amr_bringup bringup.launch.py
```

Log bridge phải có `Nhận LiDAR YDLIDAR X2 từ 192.168.1.123: 360 tia, 7.0 Hz`. Terminal 2:

```bash
ros2 topic hz /scan
```

Khoảng 7 Hz (X2) hoặc 5 Hz (X1).

### 4.4. Kiểm tra hướng (quan trọng)

Trên RViz (Fixed Frame `odom`), các chấm đỏ là tia LiDAR. Bật **TF** để thấy trục đỏ (phía trước xe).

1. **Phía trước:** đặt một hộp ngay **trước** mũi xe khoảng 50 cm. Trên RViz, cụm chấm phải hiện
   **phía trước** xe 3D (theo trục đỏ).
2. **Bên trái:** chuyển hộp sang **bên trái** xe. Cụm chấm phải sang **bên trái** xe 3D (phía trục xanh
   lá).

| Thấy | Sửa |
|---|---|
| Đúng cả hai | Không sửa gì |
| Phía trước đúng, nhưng trái ↔ phải bị đổi | Lật gương: đổi `LIDAR_ANGLE_CLOCKWISE` (1 ↔ 0) |
| Hộp phía trước lại hiện chếch một góc (ví dụ 90°) | Xoay lệch: đặt `LIDAR_YAW_OFFSET_DEG` bằng góc cần xoay. Lệch sang **phải** thì số **dương** |
| Hộp phía trước hiện **phía sau** | `LIDAR_YAW_OFFSET_DEG 180` (LiDAR lắp ngược) |

Mỗi lần sửa thì nạp lại firmware và thử lại cả 2 bước.

3. **Khoảng cách:** đặt hộp cách tâm LiDAR đúng 1 m (đo bằng thước). Trên RViz dùng nút **Measure**
   ở thanh công cụ, nhấp từ tâm xe tới cụm chấm: khoảng 1 m.

### 4.5. Cập nhật vị trí LiDAR trong mô hình

Đo lại trên xe thật **độ cao tia laser** và **khoảng cách LiDAR tới trục bánh**. Sửa `lidar_height`,
`lidar_x` trong xacro nếu khác Buổi 05. SLAM dùng chính hai số này để đặt từng tia vào bản đồ.

## 5. Kiểm tra cuối buổi

- [ ] `[STAT]` báo `lidar=OK`, tần số đúng loại LiDAR
- [ ] `ros2 topic hz /scan` khoảng 5–7 Hz
- [ ] Vật **phía trước** hiện phía trước, vật **bên trái** hiện bên trái trên RViz
- [ ] Khoảng cách 1 m đo trên RViz khớp thực tế
- [ ] Lái xe quay chậm: tường trên RViz **đứng yên**, không "trôi" theo xe

Mục cuối là kiểm tra tổng hợp: nếu tường trôi theo khi xe quay, hoặc odometry góc sai (Buổi 09), hoặc
hướng LiDAR sai (4.4).

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| `lidar=--` | Dây TX LiDAR chưa vào GPIO 16; LiDAR không quay (thiếu 5 V); chọn sai loại trong `robot_config.h` |
| `lidar=OK` nhưng laptop không có `/scan` | Tường lửa chặn 8889 (`sudo ufw allow 8889/udp`) |
| Bridge cảnh báo `Stamp ESP32 lệch ...` | Đồng hồ chưa đồng bộ xong; bridge tự dùng giờ laptop, vẫn chạy được |
| Scan nhấp nháy, nhiều tia mất | Bề mặt đen bóng, kính, gương: LiDAR không thấy, bình thường |
| ESP32 reset khi LiDAR bật | Buck #1 yếu (LiDAR + ESP32 cần ≥ 1 A lúc khởi động); thiếu tụ 1000 µF |

## 7. Ghi vào sổ tay

`LIDAR_ANGLE_CLOCKWISE`, `LIDAR_YAW_OFFSET_DEG`, `lidar_height`, `lidar_x` cuối cùng.

**Buổi sau:** [Buổi 11 — Vẽ bản đồ bằng SLAM](buoi11_slam_ve_ban_do.md)
