# Buổi 05 — Encoder và motor: chỉnh chiều quay

## 1. Mục tiêu

* Hiểu L298N điều khiển chiều và tốc độ motor thế nào, encoder báo về những gì.
* Chỉnh 4 cờ `*_INVERTED` để: ra lệnh **tiến** thì **cả hai bánh lăn tới**, encoder cả hai bên
  **đếm tăng**.

## 2. Chuẩn bị

* Xong Buổi 04 (ESP32 vào ROS 2, LED sáng liên tục khi chạy bringup).
* Xe **kê bánh** suốt buổi này. Băng dính đánh dấu 1 điểm trên mỗi lốp.
* VS Code mở thư mục `firmware_esp32`; **T1** = 🔌 Serial Monitor, **T2** = bringup, **T3** = lệnh.

## 3. Hiểu dự án

### 3.1. L298N: chỉ dùng 4 chân IN

Jumper ENA/ENB giữ nguyên, nên "cổng" của mỗi motor luôn mở. Firmware băm xung **ngay trên chân IN**:

| IN1 (D32) | IN2 (D33) | Motor trái |
|---|---|---|
| xung PWM | 0 | quay **tới**, tốc độ theo độ rộng xung |
| 0 | xung PWM | quay **lùi** |
| 0 | 0 | **phanh** (dừng nhanh) |

Motor phải giống hệt với IN3 (D26) / IN4 (D27).

**PWM:** bật/tắt **20 000 lần mỗi giây**. Bật 30% thời gian thì motor nhận trung bình 30% điện áp,
gọi là **duty = 0,3**. 20 kHz nằm ngoài tai người, motor không rít. Log `duty=(0.30,0.30)` là số này.

L298N tự sụt khoảng 2 V, nên với pin 12 V motor nhận tối đa ~10 V. Bình thường.

Code: `firmware_esp32/src/motor_driver.cpp`, hàm `setDuty(side, duty)` nhận số −1…+1: dấu là chiều,
độ lớn là duty.

### 3.2. Encoder: bánh đã quay bao nhiêu, theo chiều nào

Encoder Hall cho ra 2 tín hiệu A (vàng), B (cam) lệch pha nhau. Firmware đếm **mọi cạnh** của A và B
(×4):

**374 xung/vòng bánh × 4 = 1496 tick/vòng** → mỗi tick ≈ 0,24° ≈ **0,23 mm** quãng đường (bánh Ø110).

Code: `src/encoders.cpp`, bảng giải mã `lib/amr_core/src/amr_quadrature.h`. Chi tiết:
[hoc/bai09](../hoc/bai09_encoder/).

### 3.3. Bốn cờ đảo chiều (`include/robot_config.h`, nhóm 1)

```c
#define MOTOR_LEFT_INVERTED     0   // 1 = đảo chiều motor trái
#define MOTOR_RIGHT_INVERTED    1
#define ENCODER_LEFT_INVERTED   0   // 1 = đảo dấu số đếm encoder trái
#define ENCODER_RIGHT_INVERTED  1
```

Hai motor lắp **đối xứng gương**, nên một bên thường phải đảo. Thay vì đổi dây, sửa cờ.
**Chỉnh encoder trước** (xoay tay, an toàn), **motor sau**.

### 3.4. FAULT "quay ngược chiều": lưới an toàn

Motor và encoder cùng bánh **lệch chiều** (motor quay tới, encoder báo lùi) thì PID tưởng "chậm quá",
đẩy công suất mạnh hơn, xe vọt ga. Firmware phát hiện: công suất tối đa mà bánh quay **ngược** lệnh
quá 0,3 s → **FAULT, ngắt motor**, log `FAULT: banh ... quay NGUOC chieu lenh`. Gặp trong buổi này là
bình thường: bảo vệ đang làm việc.

## 4. Làm

### 4.1. Cách sửa cờ và nạp lại (dùng mãi về sau)

1. Explorer → `include/robot_config.h` → sửa số `0` ↔ `1` → **Ctrl+S**.
2. Đóng Serial Monitor (thùng rác) → **→ Upload** → mở lại **🔌 Serial Monitor**.

### 4.2. Chiều encoder (xoay tay)

1. Mở T1 (Serial Monitor). Không cần bringup.
2. Xoay tay **bánh trái về phía trước** (chiều xe chạy tới). `tick` bên trái phải **tăng**.
3. Làm tương tự bánh phải (số thứ hai trong `tick=(trái,phải)`).
4. Bánh nào **giảm**: đổi cờ `ENCODER_..._INVERTED` bánh đó (4.1), thử lại.
5. Xoay đúng **1 vòng** (theo dấu băng dính): `tick` thay đổi khoảng **1496**.
6. `encErr` đứng yên ở **0**.

### 4.3. Chiều motor

T2:

```bash
ros2 launch amr_bringup bringup.launch.py
```

T3, gửi lệnh **tiến chậm** 10 lần/giây (firmware tự dừng nếu 0,5 s không có lệnh mới):

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

* Cả hai bánh lăn **về phía trước**. Bánh nào ngược: **Ctrl+C** ở T3, đổi `MOTOR_..._INVERTED` bánh
  đó (4.1), thử lại.
* `[STAT]`: phần **đo** của `wL=`, `wR=` gần **1,82** (= 0,1 m/s ÷ 0,055 m) và **dương**.
* Báo `FAULT ... quay NGUOC chieu lenh`: motor và encoder bánh đó lệch chiều. Làm lại 4.2 (encoder
  theo **tay xoay tới**), rồi motor theo **bánh lăn tới**. Xoá lỗi bằng lệnh dừng:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

Thử thêm **lùi** (`x: -0.1`) và **quay tại chỗ**:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 1.0}}"
```

Nhìn từ trên, xe quay **ngược chiều kim đồng hồ** → bánh **trái lùi**, bánh **phải tiến**.

### 4.4. Kiểm tra 1 vòng bánh trong ROS

```bash
ros2 topic echo /joint_states --field position
```

Xoay tay bánh trái đúng 1 vòng: số đầu tăng khoảng **6,28** (= 2π rad).

## 5. Kiểm tra cuối buổi

- [ ] Xoay tay bánh tới: `tick` cả hai bên tăng; 1 vòng ≈ 1496 tick; `encErr` = 0
- [ ] Lệnh `x: 0.1`: cả hai bánh lăn tới, `wL`, `wR` đo ≈ 1,8 rad/s
- [ ] Lệnh `angular z: 1.0`: bánh trái lùi, bánh phải tiến
- [ ] Không có FAULT khi chạy bình thường
- [ ] Ghi 4 giá trị `*_INVERTED` cuối cùng vào sổ tay

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| Motor không quay, không FAULT | Đo cọc 12V của L298N (phải ≈ áp pin); jumper ENA/ENB bị rút; dây IN lỏng |
| Một motor không quay | Dây OUT của motor đó lỏng; dây IN của bên đó cắm sai chân (Buổi 02, 3.3) |
| `FAULT ... khong quay` | Kẹt bánh; dây encoder tuột; L298N không có 12 V |
| ESP32 reset khi motor chạy (`Brownout`) | Buck yếu hoặc pin yếu; đo lại VIN khi motor chạy (Buổi 02) |
| `encErr` tăng khi motor chạy | Dây encoder chạy sát dây motor: tách xa |
| `tick` chỉ nhảy ±1 quanh một số | Mất một kênh A hoặc B: kiểm tra dây vàng/cam ở cột S |
| Một bánh quay nhanh hơn bánh kia | Bình thường lúc đầu. PID sẽ bù (Buổi 06) |
| Xoay bánh mà `tick` không đổi, `pin=L11 R11` đứng yên | Encoder không phát xung: đo theo [Phụ lục E phần B](phu_luc_e_chay_khong_encoder.md#phần-b-sửa-encoder-khi-có-đồng-hồ-vạn-năng). Trong lúc chờ, chạy tạm không encoder ([Phụ lục E phần A](phu_luc_e_chay_khong_encoder.md#phần-a-chạy-tạm-không-encoder)) |

## 7. Ghi vào sổ tay

4 giá trị `*_INVERTED`; số tick đo được cho 1 vòng bánh.

**Buổi sau:** [Buổi 06 — Lái xe và PID](buoi06_lai_xe_va_pid.md)
