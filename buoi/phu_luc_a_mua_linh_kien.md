# Phụ lục A — Linh kiện của xe, và khi cần thay

Xe dự án **đã lắp đủ**. Phụ lục này ghi lại **xe đang dùng gì**, để tra khi cần mua thay thế, và
**lỡ thay loại khác thì sửa code ở đâu**.

## A.1. Bảng linh kiện của xe

| # | Món | SL | Nối thế nào (chi tiết: [Buổi 02](buoi02_kiem_tra_xe_da_lap.md)) |
|---|---|---|---|
| 1 | ESP32 DevKit V1 (ESP32-WROOM-32), 30 chân | 1 | cắm trên đế mở rộng |
| 2 | **Đế mở rộng ESP32** có cột G-V-S, jumper chọn 3.3V/5V | 1 | jumper đặt **3.3V** |
| 3 | Motor DC giảm tốc **12 V có encoder Hall** (6 dây), tỉ số 1:34 | 2 | 2 dây motor → L298N OUT; encoder → cột G-V-S |
| 4 | Bánh xe **Ø110 mm** (bánh hồng) | 2 | tâm 2 bánh cách 200 mm |
| 5 | Bánh mắt trâu | 1 | 180 mm trước trục bánh |
| 6 | Driver **L298N** | 1 | giữ 3 jumper; IN1–IN4 → D32, D33, D26, D27 |
| 7 | LiDAR **LDS-006** bản 4 dây (motor quét nối sẵn bên trong) | 1 | đỏ 5 V, đen GND, xanh lá → 1 kΩ → D13, xanh dương → 1 kΩ → D14 |
| 8 | Điện trở **1 kΩ** | 2 | trên 2 dây xanh của LiDAR |
| 9 | Pin **3S** (11,1 V danh định, đầy 12,6 V) | 1 | |
| 10 | Cầu chì **5 A** + đế, công tắc ≥ 5 A | 1 bộ | ngay sau cực + của pin |
| 11 | Mạch hạ áp (buck) chỉnh được, ≥ 2 A | 1 | chỉnh **5,0–5,1 V**; OUT+ → VIN ESP32 + đỏ LiDAR |
| 12 | 2 tấm mica, cột đồng M3, ốc M3 | 1 bộ | tầng 1 cao 75 mm, tầng 2 cao 130 mm |
| 13 | Dây dupont, header 4 dây, dây điện nguồn | | |

## A.2. Khi thay linh kiện khác loại

| Thay | Phải để ý | Sửa ở đâu |
|---|---|---|
| **ESP32** | Mua đúng **WROOM-32** DevKit V1. **Không** mua WROVER (GPIO 16, 17 bận), S2, S3, C3 (khác chân) | – |
| **Motor tỉ số khác** | Encoder Hall 11 xung/vòng motor, chạy được **3,3 V** | `ENCODER_PPR` = 11 × tỉ số (1:34 → 374); `MAX_WHEEL_SPEED_RAD_S` ≈ 0,75 × (vòng/phút × 2π ÷ 60) trong `robot_config.h` |
| **Motor 6 V** | Pin 3S quá áp | `MOTOR_MAX_DUTY 0.5f` |
| **Bánh cỡ khác** | | `WHEEL_RADIUS_M` + `wheel_radius` (xacro), rồi hiệu chỉnh lại ([Buổi 08](buoi08_hieu_chinh_odometry.md)) |
| **Driver khác L298N** | Firmware viết cho kiểu IN-PWM (2 chân/motor, EN luôn bật) | `src/motor_driver.cpp`, `include/pinout.h` |
| **LiDAR khác** | Firmware chỉ còn driver LDS-006 | Phải viết lại `src/lidar_task.cpp` |
| **Pin 4S** | 16,8 V: vẫn trong giới hạn L298N, nhưng motor 12 V bị quá áp | `MOTOR_MAX_DUTY 0.75f` |

## A.3. Dụng cụ

| Dụng cụ | Dùng để |
|---|---|
| **Đồng hồ vạn năng số** (bắt buộc) | Đo áp, kiểm tra chập (Buổi 02) |
| Bộ tua vít nhỏ | Chỉnh biến trở mạch hạ áp |
| Thước kẹp, thước dây ≥ 1,5 m | Đo xe (Buổi 07), hiệu chỉnh odometry (Buổi 08) |
| Băng dính giấy | Đánh dấu bánh, vạch xuất phát |
| Mỏ hàn (nếu phải sửa mối hàn) | [Phụ lục B](phu_luc_b_ky_nang_co_ban.md) |

## A.4. Laptop

* **Ubuntu 22.04 cài thật** (song song Windows cũng được). Máy ảo hay lỗi mạng với ESP32.
* CPU x86-64; RAM **≥ 8 GB** (RViz + Nav2 khá nặng); trống **≥ 30 GB**; có Wi-Fi.
