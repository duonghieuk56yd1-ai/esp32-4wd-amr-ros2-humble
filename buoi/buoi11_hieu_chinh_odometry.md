# Buổi 11 — Hiệu chỉnh odometry

## 1. Mục tiêu

* Hiểu ESP32 tính **vị trí xe** từ encoder thế nào (odometry), và vì sao sai vài phần trăm đã đủ làm
  bản đồ SLAM méo.
* Đo và sửa `WHEEL_RADIUS_M`, `WHEEL_SEPARATION_M` sao cho: đi thẳng 1 m sai **dưới 2 cm**, quay 5
  vòng sai **dưới 10°**.

## 2. Chuẩn bị

* Xong Buổi 10: lái được trên sàn.
* Sàn phẳng, **cùng loại sàn sẽ chạy SLAM** (thảm và gạch cho kết quả khác nhau).
* Thước dây ≥ 1,5 m, băng dính để đánh dấu.

## 3. Hiểu dự án

### 3.1. Odometry: "đếm bước để biết mình ở đâu"

Mỗi chu kỳ (50 lần/giây), task điều khiển lấy số tick mới của 2 bánh, đổi ra quãng đường mỗi bánh đã
lăn:

```
d_trái = Δtick_trái × 2π × r / 1496
d_phải = Δtick_phải × 2π × r / 1496

quãng đường xe đi   ds = (d_trái + d_phải) / 2
góc xe quay         dθ = (d_phải − d_trái) / L
```

rồi cộng dồn vào vị trí (x, y, góc). Code: class `Odometry2D` trong
`firmware_esp32/lib/amr_core/src/amr_diff_drive.cpp`. Kết quả được gửi lên `/odom` và TF
`odom → base_footprint`.

### 3.2. Hai con số quyết định độ chính xác

| Số | Nếu sai 3% | Vì sao hay sai |
|---|---|---|
| **r** (`WHEEL_RADIUS_M`) | Mọi **quãng đường** sai 3%: đi 1 m thật, odom báo 0,97 m | Lốp cao su bị đè xuống dưới sức nặng xe; đường kính danh định khác thực tế |
| **L** (`WHEEL_SEPARATION_M`) | Mọi **góc quay** sai 3%: quay 360° thật, odom báo 371° | Lốp tiếp đất cả một mặt rộng, không phải một điểm; "L hiệu dụng" khác L đo bằng thước |

Sai số **góc** nguy hiểm hơn sai số quãng đường: lệch 3° thì sau 5 m đi thẳng, xe tưởng mình lệch ngang
hơn 25 cm. SLAM sẽ cố "sửa" bằng LiDAR, nhưng odometry càng đúng thì bản đồ càng sạch.

### 3.3. Công cụ `calibrate_odom`

File: `ros2_ws/src/amr_bringup/scripts/calibrate_odom.py`. Nó **nghe `/odom`**, cộng dồn quãng đường
và góc quay (kể cả quay nhiều vòng), rồi tính:

```
r_mới = r_cũ × quãng_đường_THẬT / quãng_đường_ODOM
L_mới = L_cũ × góc_ODOM / góc_THẬT
```

Công thức thứ hai "ngược" vì: L lớn hơn thì cùng chênh lệch bánh sẽ ra góc **nhỏ hơn**
(dθ = (d_phải − d_trái) / L).

**Thứ tự bắt buộc: sửa r trước, L sau.** Góc quay phụ thuộc cả r lẫn L; sửa r xong thì phần sai còn
lại của góc mới là do L.

## 4. Làm

Terminal 1 luôn chạy:

```bash
ros2 launch amr_bringup bringup.launch.py
```

### 4.1. Hiệu chỉnh bán kính bánh (đi thẳng)

1. Dán băng dính trên sàn làm **vạch xuất phát**. Chọn một **điểm mốc trên xe** (ví dụ mép trước
   thân xe), đặt mốc này đúng vạch. Xe hướng thẳng, phía trước trống ít nhất 1,5 m.
2. Terminal 2, bắt đầu đo:

   ```bash
   ros2 run amr_bringup calibrate_odom
   ```

3. Terminal 3, cho xe đi **0,1 m/s trong 10 giây** (≈ 1 m) rồi tự dừng:

   ```bash
   ros2 topic pub -r 10 -t 100 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
   ```

   `-r 10 -t 100` = gửi 10 lần/giây, tổng 100 lần (10 giây). Đi chậm để bánh không trượt.
4. Đo bằng thước **quãng đường thật** từ vạch xuất phát tới điểm mốc trên xe (mét, ví dụ `0.985`).
5. Về terminal 2, nhấn `Ctrl+C`, nhập số đo. Công cụ in:

   ```
   Quãng đường theo odom : 1.0153 m
   WHEEL_RADIUS_M mới = 0.03250 x 0.9850 / 1.0153 = 0.03153
     robot_config.h  : #define WHEEL_RADIUS_M 0.03153f
     amr_3wd.urdf.xacro: <xacro:arg name="wheel_radius" default="0.03153"/>
   ```

6. **Sửa cả hai file** theo đúng dòng công cụ in ra. Nạp lại firmware:

   ```bash
   cd ~/esp32-4wd-amr-ros2-humble/firmware_esp32 && pio run -t upload
   ```

   Khởi động lại bringup ở terminal 1 (`Ctrl+C` rồi chạy lại) để URDF mới có hiệu lực.
7. **Làm lại** 1–5 để kiểm tra: lệch dưới 2 cm trên 1 m là đạt.

### 4.2. Hiệu chỉnh khoảng cách bánh (quay tại chỗ)

1. Dán một vạch thẳng trên sàn, đặt **mũi xe trùng hướng vạch**.
2. Terminal 2: `ros2 run amr_bringup calibrate_odom`
3. Terminal 3, quay khoảng 5 vòng (0,5 rad/s × 63 giây ≈ 31,5 rad ≈ 5 vòng):

   ```bash
   ros2 topic pub -r 10 -t 630 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
   ```

4. Xe dừng gần vạch. Dùng teleop nhấp nhẹ `j` / `l` cho **mũi xe trùng đúng vạch**. Đếm **số vòng
   thật** (ví dụ 5).
5. Terminal 2: `Ctrl+C`, nhập `5`. Công cụ in `WHEEL_SEPARATION_M mới = ...` cùng 2 dòng cần sửa.
6. Sửa cả hai file, nạp lại, khởi động lại bringup, làm lại để kiểm tra: lệch dưới 10° sau 5 vòng là đạt.

### 4.3. Kiểm tra hai file đã khớp

```bash
cd ~/esp32-4wd-amr-ros2-humble/ros2_ws && colcon test --packages-select amr_bringup && colcon test-result
```

`test_matches_firmware` báo lỗi nghĩa là bạn quên sửa một trong hai file.

## 5. Kiểm tra cuối buổi

- [ ] Đi thẳng 1 m: sai dưới 2 cm
- [ ] Quay 5 vòng: sai dưới 10°
- [ ] `robot_config.h` và xacro cùng giá trị; `colcon test` không lỗi
- [ ] Giải thích được vì sao sửa r trước, L sau

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| Công cụ báo `Chưa nhận đủ /odom` | Bringup chưa chạy; ESP32 chưa kết nối (LED phải sáng liên tục) |
| Mỗi lần đo ra một số khác nhau nhiều | Bánh trượt: đi chậm hơn; sàn bụi; lốp mòn |
| Đi thẳng mà xe lệch hẳn sang một bên | Một bánh trượt hoặc PID một bên chưa bám (Buổi 10); bánh lắp lệch |
| Quay tại chỗ mà xe "trôi" khỏi chỗ | Bánh mắt trâu kẹt; trọng tâm lệch |
| Kết quả L lớn hơn thước đo vài mm | Bình thường: L hiệu dụng của lốp cao su thường khác số đo |

## 7. Ghi vào sổ tay

`WHEEL_RADIUS_M`, `WHEEL_SEPARATION_M` sau hiệu chỉnh; loại sàn đã đo.

**Hết giai đoạn C.** Tiếp theo: [Buổi 12 — Gắn LiDAR lên xe](buoi12_lidar_tren_xe.md)
