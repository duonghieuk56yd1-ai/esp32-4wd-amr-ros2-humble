# Buổi 12 — Gắn LiDAR lên xe: hướng, vị trí và thời gian khớp với odometry

## 1. Mục tiêu

* LiDAR đã chạy từ Buổi 05. Giờ nó **nằm trên xe**: kiểm tra lại hướng so với **mũi xe**, đo lại vị
  trí trong mô hình, và chắc chắn tia quét **khớp với odometry** khi xe di chuyển.
* Đây là điều kiện bắt buộc trước khi vẽ bản đồ bằng robot (Buổi 13).

## 2. Chuẩn bị

* Xong Buổi 11 (odometry đã hiệu chỉnh).
* LiDAR đã lắp trên tầng trên (Buổi 07), mũi tên "phía trước" quay về mũi xe.
* Bảng nối dây LiDAR: [Buổi 05, mục 4.2](buoi05_lidar_lds006.md#42-đấu-nối-rút-usb-esp32-ra-trước).

## 3. Hiểu dự án

### 3.1. Khác gì so với lúc cầm tay

| | Buổi 05–06 (cầm tay) | Từ buổi này (trên xe) |
|---|---|---|
| Ai phát `odom → base_footprint` | Launch phát **đứng yên** | **ESP32**, từ encoder (Buổi 10–11) |
| Đồng hồ của `/scan` | Giờ laptop lúc nhận gói | **Giờ ESP32 đã đồng bộ với laptop qua Agent**, khớp với `/odom` |
| "Phía trước" | Mũi tên băng dính | **Mũi xe** (trục X đỏ của `base_link`) |
| Nguồn 5 V của LiDAR | USB / sạc dự phòng | Buck #1 (Buổi 08) |

**Đồng hồ quan trọng thế nào?** Xe quay 90°/giây. Nếu vòng quét được gắn thời gian lệch 0,1 giây so với
`/odom`, SLAM sẽ đặt nó lệch 9°: tường bị nhoè. Khi có Agent, ESP32 đồng bộ đồng hồ với laptop mỗi
10 giây, rồi đóng dấu mỗi vòng quét bằng giờ đó (log bridge báo `Stamp LiDAR: ROS time từ ESP32`).

### 3.2. Hai tham số hướng trong `robot_config.h`

| Tham số | Sửa khi |
|---|---|
| `LIDAR_ANGLE_CLOCKWISE` (0/1) | Đã chỉnh ở Buổi 05. Không cần sửa lại |
| `LIDAR_YAW_OFFSET_DEG` | Mũi tên LiDAR **không** trùng mũi xe: vật phía trước xe hiện chếch sang bên. Đơn vị độ, ngược chiều kim đồng hồ là dương |

## 4. Làm

### 4.1. Kiểm tra trên ESP32

Bật công tắc pin. Log Serial, dòng `[STAT]` thứ hai: `lidar=OK`, `lspd` quanh 22600, như Buổi 05.
Nếu LiDAR quay chậm hơn hoặc ESP32 tự khởi động lại khi bật, xem lại Buck #1 (Buổi 08).

### 4.2. Kiểm tra trên laptop

```bash
ros2 launch amr_bringup bringup.launch.py
```

Log bridge lúc đầu: `Nhận LiDAR LDS-006 từ 192.168.x.x: 360 tia, 4.3 Hz, stamp giờ Laptop` (ESP32
chưa kịp đồng bộ đồng hồ). Vài giây sau khi Agent kết nối, phải có thêm dòng:

```
Stamp LiDAR: ROS time từ ESP32 (đồng hồ đã đồng bộ qua micro-ROS agent)
```

### 4.3. Hướng so với mũi xe

Trên RViz (Fixed Frame `odom`), bật **TF** để thấy trục đỏ (mũi xe).

1. Đặt một hộp ngay **trước mũi xe** khoảng 50 cm: cụm chấm phải nằm **trên trục đỏ**.
2. Chuyển hộp sang **bên trái** xe: cụm chấm sang **bên trái** (phía trục xanh lá).

| Thấy | Sửa |
|---|---|
| Đúng cả hai | Không sửa gì |
| Hộp phía trước lại hiện chếch một góc | Đặt `LIDAR_YAW_OFFSET_DEG` bằng góc cần xoay. Cụm chấm lệch sang **phải** mũi xe thì số **dương** |
| Hộp phía trước hiện **phía sau** | `LIDAR_YAW_OFFSET_DEG 180` (LiDAR lắp ngược) |
| Trái ↔ phải bị đổi | `LIDAR_ANGLE_CLOCKWISE` sai, làm lại Buổi 05 mục 4.6 |

Mỗi lần sửa thì nạp lại firmware và thử lại cả 2 bước.

### 4.4. Cập nhật vị trí LiDAR trong mô hình

Đo trên xe thật **độ cao tia laser** (từ sàn tới giữa đầu quay) và **khoảng cách LiDAR tới trục
bánh**. Sửa `lidar_height`, `lidar_x` trong xacro nếu khác Buổi 07. SLAM dùng chính hai số này để đặt
từng tia vào bản đồ.

### 4.5. Kiểm tra tổng hợp: quét có khớp với odometry không

Lái xe (Buổi 10) **quay chậm tại chỗ** một vòng, rồi đi thẳng 1 m. Trên RViz (Fixed Frame `odom`):

* **tường đứng yên**, không "trôi" theo xe → LiDAR, odometry và đồng hồ đều khớp;
* tường **xoay theo xe** khi xe quay → odometry góc sai (Buổi 11, phần L) hoặc hướng LiDAR sai (4.3);
* tường **giật cục** khi xe quay → đồng hồ lệch: xem log bridge có dòng `Stamp LiDAR: ROS time từ ESP32` không.

## 5. Kiểm tra cuối buổi

- [ ] `[STAT]` báo `lidar=OK`, `lspd` ổn định khi chạy bằng pin
- [ ] Log bridge có dòng `Stamp LiDAR: ROS time từ ESP32`
- [ ] Vật **phía trước mũi xe** hiện trên trục đỏ, vật **bên trái** hiện bên trái
- [ ] Quay xe chậm: tường trên RViz **đứng yên**
- [ ] `lidar_height`, `lidar_x` trong xacro khớp xe thật

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| `lidar=--` khi chạy pin, dù cắm USB thì được | Buck #1 chưa tới LiDAR, hoặc thiếu GND chung |
| ESP32 reset khi LiDAR bắt đầu quay | Buck #1 yếu (cần ≥ 1 A lúc khởi động); thiếu tụ 1000 µF (Buổi 08) |
| Bridge cảnh báo `Stamp ESP32 lệch ...` | Đồng hồ chưa đồng bộ xong; bridge tự dùng giờ laptop, vẫn chạy được nhưng kém chính xác khi quay |
| Scan có "cụm chấm" luôn đi theo xe | Cột, dây, anten trên xe cao ngang mặt quét: hạ thấp hoặc nâng LiDAR (Buổi 07) |

## 7. Ghi vào sổ tay

`LIDAR_YAW_OFFSET_DEG`, `lidar_height`, `lidar_x` cuối cùng.

**Buổi sau:** [Buổi 13 — Vẽ bản đồ bằng SLAM trên robot](buoi13_slam_ve_ban_do.md)
