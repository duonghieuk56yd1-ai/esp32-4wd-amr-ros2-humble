# Buổi 06 — Motor, driver TB6612 và encoder

## 1. Mục tiêu

* Hiểu driver TB6612 điều khiển chiều và tốc độ motor thế nào, và encoder báo về những gì.
* Đấu đủ 2 motor, driver, 2 encoder.
* Chỉnh 4 cờ đảo chiều `*_INVERTED` để: ra lệnh **tiến** thì **cả hai bánh lăn tới**, và encoder cả
  hai bên **đếm tăng**.

## 2. Chuẩn bị

* Xong Buổi 05 (nguồn đã chỉnh, đã đo).
* Driver TB6612FNG, 2 motor JGA25-370 có encoder, 2 bánh, tụ 470 µF/25 V, 2 tụ gốm 100 nF.
* **Kê robot** lên hộp sao cho 2 bánh **không chạm đất** suốt buổi này.
* Bảng nối dây: [README mục 3](../README.md#3-bảng-nối-dây-chi-tiết).

## 3. Hiểu dự án

### 3.1. TB6612FNG: "công tắc thông minh" cho motor

Chân GPIO của ESP32 chỉ cho ra vài mA, còn motor cần tới hơn 1 A. Driver nhận tín hiệu nhỏ từ ESP32
rồi đóng cắt dòng lớn từ pin vào motor. Mỗi motor dùng 3 chân:

| AIN1 | AIN2 | PWMA | Motor |
|---|---|---|---|
| 1 | 0 | xung PWM | quay **thuận**, tốc độ theo độ rộng xung |
| 0 | 1 | xung PWM | quay **nghịch** |
| 1 | 1 | bất kỳ | **phanh** (chập 2 đầu motor: dừng nhanh) |
| 0 | 0 | bất kỳ | **thả trôi** |

Chân **STBY** = 0 thì cả driver nghỉ (2 motor thả trôi).

**PWM (điều chế độ rộng xung):** bật/tắt nguồn motor **20 000 lần mỗi giây**. Bật 30% thời gian thì
motor nhận trung bình 30% điện áp, gọi là **duty = 0,3**. Tần số 20 kHz nằm ngoài tai người nghe, nên
motor không kêu rít. Trong log `[STAT]`, `duty=(0.30,0.30)` chính là con số này.

Code: `firmware_esp32/src/motor_driver.cpp`, hàm `setDuty(side, duty)` nhận số từ −1 tới +1: dấu là
chiều, độ lớn là duty.

### 3.2. Encoder: bánh đã quay bao nhiêu, theo chiều nào

Encoder Hall trên motor cho ra 2 tín hiệu A, B lệch pha nhau. Firmware đếm **mọi cạnh** của cả A và
B (giải mã ×4):

**374 xung/vòng bánh × 4 = 1496 tick/vòng** → mỗi tick ≈ 0,24° ≈ **0,14 mm** quãng đường.

(374 = 11 xung mỗi vòng motor × hộp số 1:34.) Code: `src/encoders.cpp` (hàm ngắt), bảng giải mã trong
`lib/amr_core/src/amr_quadrature.h`. Giải thích chi tiết: [hoc/bai09](../hoc/bai09_encoder/).

### 3.3. Bốn cờ đảo chiều

Hai motor lắp **đối xứng gương** (một bên quay ngược với bên kia khi nhìn từ ngoài vào), và dây có thể
cắm ngược. Thay vì đổi dây, firmware có 4 cờ trong `robot_config.h`:

```c
#define MOTOR_LEFT_INVERTED     0   // 1 = đảo chiều motor trái
#define MOTOR_RIGHT_INVERTED    1
#define ENCODER_LEFT_INVERTED   0   // 1 = đảo dấu số đếm encoder trái
#define ENCODER_RIGHT_INVERTED  1
```

**Đích cuối cùng:** gửi lệnh tiến thì cả hai bánh lăn tới, **và** encoder cả hai bên đếm **dương**.
Chỉnh **encoder trước** (bằng tay, an toàn), **motor sau**.

### 3.4. FAULT "quay ngược chiều": một lưới an toàn

Nếu motor và encoder cùng một bánh **lệch chiều nhau** (ví dụ motor quay tới nhưng encoder báo lùi),
PID sẽ hiểu là "đang chậm quá" và đẩy công suất **mạnh hơn**, rồi xe vọt ga. Firmware phát hiện:
công suất tối đa mà bánh quay **ngược** chiều lệnh quá 0,3 s → **FAULT, ngắt motor**, log
`FAULT: banh ... quay NGUOC chieu lenh`. Buổi này bạn có thể gặp nó. Không sao, đó là bảo vệ đang
hoạt động đúng.

## 4. Làm

**Luôn tắt công tắc pin khi đấu dây.**

### 4.1. Đấu encoder trước

| Encoder | Bánh TRÁI | Bánh PHẢI |
|---|---|---|
| A (dây vàng, thường gọi C1) | GPIO 18 | GPIO 23 |
| B (dây xanh lá, C2) | GPIO 19 | GPIO 4 |
| VCC (xanh dương) | **3,3 V** (Buck #2) | **3,3 V** |
| GND (đen) | GND chung | GND chung |

Màu dây có thể khác tuỳ người bán. **Kiểm tra nhãn hoặc hỏi người bán.** VCC encoder **phải** là 3,3 V.

### 4.2. Kiểm tra chiều encoder bằng tay

1. Bật công tắc, chạy bringup trên laptop, mở log Serial (hoặc
   `ros2 topic echo /joint_states --field position` ở terminal khác).
2. Xoay tay **bánh trái về phía trước** (chiều xe chạy tới). `tick` bên trái phải **tăng**.
3. Làm tương tự bánh phải.
4. Bánh nào **giảm**: đổi cờ `ENCODER_..._INVERTED` của bánh đó (0 ↔ 1), nạp lại
   (`pio run -t upload`), thử lại.
5. Xoay đúng **1 vòng** bánh (đánh dấu bằng băng dính): `tick` phải thay đổi khoảng **1496**. Lệch
   nhiều thì `ENCODER_PPR` không đúng loại motor của bạn: hỏi người bán số xung và tỉ số hộp số.
6. `encErr` phải đứng yên ở **0**. Tăng liên tục là dây lỏng hoặc nhiễu.

### 4.3. Đấu driver và motor (tắt công tắc)

| ESP32 | TB6612 |
|---|---|
| GPIO 25 / 32 / 33 | PWMA / AIN1 / AIN2 (bánh trái) |
| GPIO 14 / 26 / 27 | PWMB / BIN1 / BIN2 (bánh phải) |
| GPIO 13 | STBY |
| GND | GND |

| TB6612 | Nối tới |
|---|---|
| VM | Nhánh (A) 12 V sau cầu chì, **tụ 470 µF sát chân VM–GND** |
| VCC | 3,3 V (Buck #2) |
| AO1 / AO2 | Motor trái M+ (đỏ) / M− (trắng) |
| BO1 / BO2 | Motor phải M+ / M− |

Hàn một **tụ gốm 100 nF** giữa 2 cực của **mỗi** motor (giảm nhiễu chổi than, đỡ làm hỏng tín hiệu
encoder).

### 4.4. Kiểm tra chiều motor

Bật công tắc (xe vẫn kê bánh), chạy bringup. Ở terminal khác, gửi lệnh **tiến chậm** 10 lần/giây:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```

`-r 10` = gửi 10 lần/giây. Phải gửi liên tục, vì firmware tự dừng nếu 0,5 s không có lệnh mới.

**Quan sát:**

* Cả hai bánh lăn **về phía trước**. Bánh nào quay ngược: `Ctrl+C`, đổi `MOTOR_..._INVERTED` của bánh
  đó, nạp lại, thử lại.
* Log `[STAT]`: `wL=` và `wR=` dạng `đo/đặt`, phần **đo** phải gần **3,08** (= 0,1 m/s ÷ 0,0325 m)
  và **dương**.
* Nếu báo `FAULT ... quay NGUOC chieu lenh`: motor và encoder bánh đó lệch chiều. Xem lại 4.2: chỉnh
  encoder theo **tay xoay tới**, rồi chỉnh motor theo **bánh lăn tới**. Sau khi sửa, gửi lệnh dừng để
  xoá lỗi:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

Thử lệnh **lùi** (`x: -0.1`) và **quay tại chỗ** (`"{angular: {z: 1.0}}"`: nhìn từ trên, xe quay
**ngược chiều kim đồng hồ** → bánh trái lùi, bánh phải tiến).

## 5. Kiểm tra cuối buổi

- [ ] Xoay tay bánh tới: `tick` cả hai bên tăng; 1 vòng ≈ 1496 tick; `encErr` = 0
- [ ] Lệnh `x: 0.1`: cả hai bánh lăn tới, `wL`, `wR` đo ≈ 3,1 rad/s
- [ ] Lệnh `angular z: 1.0`: bánh trái lùi, bánh phải tiến
- [ ] Không có FAULT khi chạy bình thường
- [ ] Ghi 4 giá trị `*_INVERTED` cuối cùng vào sổ tay

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| Motor không quay, không FAULT | VM không có điện (đo 12 V ở chân VM); STBY chưa nối GPIO 13 |
| `FAULT ... khong quay` | Kẹt bánh; dây encoder tuột; VM không có điện |
| ESP32 reset khi motor chạy (`Brownout`) | Sai sơ đồ nguồn (Buổi 05): ESP32 lấy điện chung motor; thiếu tụ; pin yếu |
| `encErr` tăng khi motor chạy | Nhiễu: thiếu tụ 100 nF ở motor; dây encoder chạy sát dây motor (tách xa hoặc xoắn đôi) |
| Một bánh quay nhanh hơn bánh kia rõ rệt | Bình thường lúc đầu (motor không giống hệt nhau). PID sẽ bù ở Buổi 07 |
| Motor kêu rít | Tần số PWM thấp: kiểm tra `MOTOR_PWM_FREQ_HZ` trong `pinout.h` là 20000 |

## 7. Ghi vào sổ tay

`MOTOR_LEFT_INVERTED`, `MOTOR_RIGHT_INVERTED`, `ENCODER_LEFT_INVERTED`, `ENCODER_RIGHT_INVERTED`; số
tick đo được cho 1 vòng bánh. Đo lại **bán kính bánh** và **khoảng cách 2 bánh** trên xe thật; nếu
khác Buổi 04 thì sửa lại cả xacro lẫn `robot_config.h`.

**Buổi sau:** [Buổi 07 — Lái xe và PID](buoi07_lai_xe_va_pid.md)
