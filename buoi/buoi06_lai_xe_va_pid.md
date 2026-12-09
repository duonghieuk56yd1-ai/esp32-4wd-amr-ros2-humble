# Buổi 06 — Lái xe bằng bàn phím: động học và PID

## 1. Mục tiêu

* Hiểu một lệnh `/cmd_vel` (tiến bao nhiêu, quay bao nhiêu) biến thành tốc độ **từng bánh** thế nào
  (**động học**).
* Hiểu **PID** giữ cho bánh quay đúng tốc độ mong muốn, và đọc được nó trên log.
* Lái robot trên sàn bằng bàn phím; thử cơ chế an toàn khi mất Wi-Fi.

## 2. Chuẩn bị

* Xong Buổi 05: chiều motor và encoder đã đúng.
* Sàn trống khoảng 2 × 2 m, xa cầu thang và mép bàn.
* Pin đầy. Laptop ở gần (Wi-Fi tốt).

## 3. Hiểu dự án

### 3.1. Động học: từ lệnh lái tới tốc độ từng bánh

Lệnh `/cmd_vel` chỉ có 2 số: **v** (tiến, m/s) và **ω** (quay, rad/s; dương = quay trái). Robot vi sai
(2 bánh điều khiển riêng) đổi ra tốc độ góc của từng bánh:

```
ω_trái = (v − ω × L/2) / r          L = khoảng cách 2 bánh = 0,200 m
ω_phải = (v + ω × L/2) / r          r = bán kính bánh       = 0,055 m
```

| Lệnh | ω_trái | ω_phải | Xe làm gì |
|---|---|---|---|
| v = 0,15, ω = 0 | 2,73 rad/s | 2,73 rad/s | đi thẳng |
| v = 0, ω = 0,8 | −1,45 rad/s | +1,45 rad/s | quay trái tại chỗ |
| v = 0,15, ω = 0,8 | 1,27 rad/s | 4,18 rad/s | đi cong sang trái |

Code: `firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp`, hàm `toWheelSpeeds`. Có 15 unit test cho
phần toán này (`firmware_esp32/test/test_kinematics/`).

**Giới hạn:** firmware kẹp lệnh ở `MAX_LINEAR_VEL_MPS` (0,40 m/s) và `MAX_ANGULAR_VEL_RAD_S` (3,0
rad/s). Nếu một bánh vượt `MAX_WHEEL_SPEED_RAD_S` (15 rad/s), **cả hai** bánh được giảm **cùng tỉ
lệ** (`limitWheelSpeeds`), để xe vẫn đi đúng **hình dạng đường cong**, chỉ chậm hơn.

### 3.2. PID: giữ bánh quay đúng tốc độ

Cùng một công suất (duty), bánh quay nhanh chậm khác nhau tuỳ pin còn đầy hay yếu, sàn trơn hay
thảm, xe nặng hay nhẹ. Vì vậy không thể "đặt duty 0,3 là xong". **PID** liên tục so sánh và sửa:

```
          sai số = tốc độ ĐẶT − tốc độ ĐO (từ encoder)
                          │
   duty = KP × sai số  +  KI × (cộng dồn sai số theo thời gian)  +  KD × (sai số thay đổi nhanh cỡ nào)
          └─ P: phản ứng ngay ┘  └─ I: xoá sai số còn sót lâu dài ┘   └─ D: hãm dao động (dự án để 0)
```

* **P** (`PID_KP` = 0,05): sai nhiều thì đẩy mạnh. Chỉ có P thì luôn thiếu một chút (vì sai số về 0
  thì duty cũng về 0).
* **I** (`PID_KI` = 0,60): cộng dồn phần thiếu đó theo thời gian, đẩy dần cho tới khi bám đúng. Đây
  là thành phần **chính** cho motor có hộp số.
* **D** (`PID_KD` = 0): encoder đo tốc độ khá nhiễu, D sẽ khuếch đại nhiễu, nên dự án để 0.
* **Chống tích luỹ quá đà (anti-windup):** khi duty đã chạm tối đa mà vẫn chưa đủ (lên dốc, kẹt),
  phần I ngừng cộng dồn. Nếu không, lúc hết kẹt xe sẽ vọt ga. Có 15 unit test cho PID
  (`firmware_esp32/test/test_pid/`).

Vòng PID chạy **50 lần/giây** (`CONTROL_LOOP_HZ`), trong task ưu tiên cao nhất (Buổi 03).

### 3.3. Đọc PID trên log

```
[STAT] ... state=RUN cmd=(0.15,0.00) wL=2.68/2.73 wR=2.70/2.73 rad/s duty=(0.31,0.29) ...
                                        └đo┘ └đặt┘
```

**Tốt:** sau khoảng 0,3 s, tốc độ đo nằm trong ±5% tốc độ đặt và ổn định. Hai bánh thường cần duty
**khác nhau** để quay bằng nhau: đó là PID đang bù chênh lệch giữa hai motor.

## 4. Làm

### 4.1. Lái thử khi vẫn kê bánh

Terminal 1:

```bash
ros2 launch amr_bringup bringup.launch.py
```

Terminal 2:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.8
```

| Phím | Tác dụng |
|---|---|
| `i` / `,` | tiến / lùi |
| `j` / `l` | quay trái / phải tại chỗ |
| `u` `o` `m` `.` | đi cong |
| `k` | dừng |
| `q` / `z` | tăng / giảm mọi tốc độ 10 % |

**Giữ phím** để chạy liên tục. Teleop chỉ gửi lệnh khi có phím; firmware tự dừng sau 0,5 s không có
lệnh mới. Lúc mới giữ phím, xe có thể khựng khoảng 0,5 s (độ trễ lặp phím của bàn phím): bình thường.

Đối chiếu log với bảng 3.1: giữ `i`, `wL` và `wR` đặt ≈ 2,73; giữ `j`, `wL` ≈ −1,45, `wR` ≈ +1,45.

### 4.2. Kiểm tra PID

Giữ `i`, nhìn log `[STAT]` vài giây:

| Thấy | Nghĩa | Sửa trong `robot_config.h` |
|---|---|---|
| Đo bám đặt trong ~0,3 s, ổn định | Tốt | Không sửa gì |
| Đo tăng **chậm**, mất hơn 1 s mới tới | PID yếu | Tăng `PID_KP` (0,05 → 0,08) |
| Đo **dao động** quanh giá trị đặt, motor rung | PID mạnh quá | Giảm `PID_KP`, hoặc giảm `PID_KI` |
| Đo **luôn thấp hơn** đặt một chút | Thiếu I | Tăng `PID_KI` |
| `duty` gần ±1,0 mà đo vẫn thấp | Motor không đủ sức ở tốc độ đó | Giảm `MAX_WHEEL_SPEED_RAD_S`; kiểm tra pin |

Mỗi lần sửa chỉ đổi **một** số trong `include/robot_config.h` (VS Code, **Ctrl+S**), **→ Upload**, thử lại. Thường thì **không cần sửa**.

### 4.3. Chạy trên sàn

Đặt xe xuống sàn. Lái chậm: tới, lùi, quay tại chỗ, đi cong. Quan sát trên RViz: xe 3D di chuyển theo
xe thật (đó là `/odom`), bánh 3D quay theo bánh thật (đó là `/joint_states`).

### 4.4. Thử mất Wi-Fi khi đang chạy

Giữ `i` cho xe chạy chậm, rồi **tắt Wi-Fi laptop** (biểu tượng mạng → Wi-Fi off).

* Xe phải **dừng trong khoảng 0,5 giây**. Serial Monitor (nếu đang cắm USB): `FAILSAFE: mat ket noi`.
* Bật lại Wi-Fi: ESP32 tự kết nối lại, nhưng **không tự chạy**. Phải nhấn phím mới.

## 5. Kiểm tra cuối buổi

- [ ] Lái được tới, lùi, quay trái/phải, đi cong
- [ ] Tốc độ đo bám tốc độ đặt trong khoảng 0,3 s
- [ ] Tính tay được ω_trái, ω_phải cho một lệnh bất kỳ, và khớp với log
- [ ] Tắt Wi-Fi laptop: xe dừng ngay, bật lại không tự chạy
- [ ] Xe 3D trên RViz di chuyển theo xe thật

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| Xe chạy giật cục | Phải **giữ** phím; Wi-Fi yếu (xem `link=` trong `[STAT]`); tiết kiệm điện Wi-Fi laptop chưa tắt |
| Xe đi thẳng nhưng lệch sang một bên | PID chưa bám (xem 4.2); hoặc odometry sai (Buổi 08) |
| ESP32 reset khi tăng tốc | Brownout: pin yếu; đo lại buck khi motor chạy (Buổi 02) |
| `FAILSAFE` liên tục dù Wi-Fi bật | RSSI quá yếu (< −75 dBm); laptop quá xa |
| Quay tại chỗ quá nhanh, khó điều khiển | Nhấn `z` vài lần, hoặc chạy teleop với `-p turn:=0.5` |

> Muốn hiểu sâu cách ESP32 nhận `/cmd_vel`: [hoc/bai08](../hoc/bai08_microros_nhan/).

## 7. Ghi vào sổ tay

Các giá trị PID cuối cùng nếu đã sửa; tốc độ tối đa xe chạy ổn.

**Buổi sau:** [Buổi 07 — Mô hình xe (URDF)](buoi07_mo_hinh_xe_urdf.md)
