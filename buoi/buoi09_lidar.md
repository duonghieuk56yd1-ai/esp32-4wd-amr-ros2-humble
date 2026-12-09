# Buổi 09 — LiDAR LDS-006 trên xe: `/scan`, hướng, khớp với odometry

## 1. Mục tiêu

* Hiểu LiDAR đo thế nào và dữ liệu đi LiDAR → ESP32 → Wi-Fi → laptop → `/scan` ra sao.
* Thấy chấm LiDAR trên RViz **khớp phòng thật**: đúng hướng so với **mũi xe**, đúng khoảng cách.
* Chắc chắn tia quét **khớp odometry** khi xe chạy: điều kiện bắt buộc trước khi vẽ bản đồ.

## 2. Chuẩn bị

* Xong Buổi 08 (odometry đã hiệu chỉnh).
* LiDAR đã lắp trên tầng 2, nối 4 dây theo [Buổi 02, mục 3.5](buoi02_kiem_tra_xe_da_lap.md#35-lidar-lds-006-4-dây-motor-quét-nối-sẵn-bên-trong).
* Một hộp giấy, thước dây.

## 3. Hiểu dự án

### 3.1. LiDAR đo thế nào

Đầu LiDAR có tia laser và cảm biến, **quay tròn** 4–5 vòng/giây nhờ motor nhỏ bên trong. Mỗi độ đo
một khoảng cách; một vòng được **360 khoảng cách**, vẽ quanh LiDAR là thấy hình căn phòng.

### 3.2. LDS-006 bản 4 dây

LDS-006 (tháo từ robot hút bụi) **không có tài liệu chính thức**; firmware viết theo thông tin cộng đồng
và đã chạy trên máy thật.

| Đặc điểm | LDS-006 | Firmware xử lý ở đâu |
|---|---|---|
| Cổng nối tiếp | UART **115200** baud, RX = D13, TX = D14 | `src/lidar_task.cpp` |
| Bật gửi dữ liệu | Phải nhận chuỗi **`startlds$`** | ESP32 gửi lúc khởi động, gửi lại mỗi 2 giây tới khi có dữ liệu |
| Motor quét | Nối sẵn bên trong, chạy bằng chính dây đỏ 5 V | Không cần điều tốc; chỉ cần 5 V đủ (≥ 4,85 V) |
| Dữ liệu | Gói **22 byte**, 4 điểm/gói, 90 gói/vòng | `lib/amr_core/src/amr_lds006.cpp` (có test tự động) |

**Một gói 22 byte:**

```
 byte:  0     1        2-3     4-7      8-11     12-15    16-19    20-21
       FA  | chỉ số | tốc độ | điểm 1 | điểm 2 | điểm 3 | điểm 4 | tổng kiểm
             A0..F9            (mỗi điểm: 2 byte khoảng cách mm + 2 byte độ phản xạ)
```

* Chỉ số `A0` → 0°, `A1` → 4°, ..., `F9` → 356°. Chỉ số **`FB`** = "motor quay sai tốc độ", không có
  điểm đo. Hay gặp khi 5 V yếu.
* **Tổng kiểm** sai → gói hỏng do nhiễu, bỏ đi, đếm vào `decErr`.
* **Tốc độ** (byte 2–3) ≈ vòng/phút × 100: chính là `lspd` trong `[STAT]`. Máy thật: ~29900 (5 vòng/giây).

### 3.3. Hành trình dữ liệu

```
 LDS-006 ──UART──► ESP32 lidar_task (lõi 0)                       Laptop
                   │ Lds006Parser: ghép gói 22 byte, kiểm tổng
                   │ ScanAssembler: gom 1 vòng → 360 tia
                   │ đóng gói "AMRL"                              amr_lidar_bridge
                   └──── 1 gói UDP / vòng, cổng 8889 ── Wi-Fi ──►  giải mã → /scan (laser_frame)
```

LiDAR không đi qua micro-ROS như `/odom`: một vòng ~1 KB, gửi thẳng UDP nhẹ và nhanh hơn.

### 3.4. Đồng hồ: vì sao quan trọng

Xe quay 90°/giây. Vòng quét gắn giờ lệch 0,1 s so với `/odom` thì SLAM đặt nó lệch 9°: tường nhoè.
ESP32 đồng bộ đồng hồ với laptop qua Agent mỗi 10 giây, đóng dấu mỗi vòng quét bằng giờ đó (log bridge:
`Stamp LiDAR: ROS time từ ESP32`).

### 3.5. Hai tham số hướng trong `robot_config.h` (nhóm 6)

| Tham số | Sửa khi |
|---|---|
| `LIDAR_ANGLE_CLOCKWISE` (0/1) | Trái ↔ phải bị **lật gương** trên RViz |
| `LIDAR_YAW_OFFSET_DEG` | Vật ngay trước mũi xe hiện **chếch một góc**. Đơn vị độ, ngược chiều kim đồng hồ là dương |

## 4. Làm

### 4.1. Kiểm tra trên ESP32

Bật công tắc, mở **🔌 Serial Monitor**. Dòng `[STAT]` thứ hai:

```
lidar=OK 4.8Hz valid=310 sent=52 sendErr=0 decErr=0 lspd=29900
```

| Mục | Nghĩa | Tốt |
|---|---|---|
| `lidar=OK` | đang nhận điểm đo | `OK` |
| `4.8Hz` | số vòng quét mỗi giây | 4–5 |
| `valid` | số tia đo được trên 360 | vài trăm trong phòng |
| `decErr` | gói hỏng | đứng yên hoặc tăng rất chậm |
| `lspd` | tốc độ quay tự báo | ổn định |

### 4.2. Kiểm tra trên laptop

```bash
ros2 launch amr_bringup bringup.launch.py
```

Log bridge: `Nhận LiDAR LDS-006 từ 192.168.x.x: 360 tia, ... Hz`, vài giây sau thêm
`Stamp LiDAR: ROS time từ ESP32 (đồng hồ đã đồng bộ qua micro-ROS agent)`. Ở terminal khác:

```bash
ros2 topic hz /scan
```

Khoảng 4–5 Hz.

### 4.3. Hướng so với mũi xe

RViz (Fixed Frame `odom`), tích **TF**: trục **đỏ = mũi xe**, xanh lá = bên trái.

1. Đặt hộp ngay **trước mũi xe** ~50 cm: cụm chấm phải nằm **trên trục đỏ**.
2. Dời hộp sang **bên trái** xe: cụm chấm sang **bên trái** (phía trục xanh lá).

| Thấy | Sửa trong `include/robot_config.h` |
|---|---|
| Đúng cả hai | Không sửa |
| Trái ↔ phải bị đổi | `LIDAR_ANGLE_CLOCKWISE` `1` ↔ `0` |
| Hộp phía trước hiện chếch một góc | `LIDAR_YAW_OFFSET_DEG` = góc đó. Cụm chấm lệch sang **phải** mũi xe thì số **dương** |
| Hộp phía trước hiện **phía sau** | `LIDAR_YAW_OFFSET_DEG 180.0f` |

Mỗi lần sửa: **Ctrl+S** → **→ Upload** → thử lại cả 2 bước. Sửa `LIDAR_ANGLE_CLOCKWISE` trước, góc sau.

### 4.4. Khoảng cách

Đặt hộp cách tâm LiDAR **đúng 1 m** (thước dây). RViz: nút **Measure** trên thanh công cụ, nhấp từ
tâm LiDAR tới cụm chấm: khoảng **1 m**.

### 4.5. Vị trí LiDAR trong mô hình

Đo độ cao tia laser (sàn → giữa đầu quay) và khoảng cách LiDAR tới trục bánh. Khác `lidar_height`
0.1475 / `lidar_x` 0.128 thì sửa trong xacro ([Buổi 07](buoi07_mo_hinh_xe_urdf.md)). SLAM dùng 2 số này để
đặt từng tia vào bản đồ.

### 4.6. Quét có khớp odometry không

Xe xuống sàn. Lái (teleop, Buổi 06) **quay chậm tại chỗ** một vòng, rồi đi thẳng 1 m. RViz (Fixed
Frame `odom`):

* **tường đứng yên** → LiDAR, odometry và đồng hồ khớp;
* tường **xoay theo xe** → odometry góc sai (Buổi 08, phần L) hoặc hướng LiDAR sai (4.3);
* tường **giật cục** → đồng hồ lệch: log bridge có `Stamp LiDAR: ROS time từ ESP32` chưa?

### 4.7. Thử nghiệm nhỏ để hiểu

1. Đưa tay lại gần LiDAR: chấm của tay xuất hiện. Gần hơn 12 cm: biến mất (`LIDAR_RANGE_MIN_M 0.12`).
2. Gương, kính: tia đi xuyên hoặc bật đi, **không có chấm**. SLAM cũng "không thấy" những vật này.

### 4.8. Khi LiDAR không chạy: chương trình test riêng

Chương trình `lds006_test` chỉ dùng **ESP32 + LiDAR** (không Wi-Fi, không ROS). Chân giữ nguyên.

1. Thanh dưới VS Code: bấm `env:esp32dev` → chọn **`env:lds006_test`** → **→ Upload** → **🔌 Serial
   Monitor**.
2. Mỗi giây in một dòng. Khi tốt:

```
[TEST] speed=29906 (~299 vong/phut) OK | goi=450/s sai_toc=0 loi_cs=0 | vong=102 5.0Hz | diem=240/360 | 0:192 90:0 180:2536 270:1282 | gan nhat 166 mm @356
```

| Mục | Nghĩa |
|---|---|
| `speed` | như `lspd`; `OK`/`SAI_TOC` theo tỉ lệ gói `FB` |
| `goi=…/s` | gói đúng mỗi giây (350–450 khi quay đều) |
| `sai_toc` | tổng gói `FB`. Tăng mãi = 5 V yếu |
| `0:` `90:` `180:` `270:` | khoảng cách (mm) ở 4 góc |
| `gan nhat … @87` | điểm gần nhất và góc: đưa tay lại gần, số giảm, góc chỉ đúng phía tay |

Phím (bấm vào khung Terminal trước, không cần Enter):

| Phím | Làm gì |
|---|---|
| `s` | gửi lại `startlds$` |
| `$` | gửi riêng 1 byte `$` |
| `d` | in đủ 360 dòng `goc,mm,phan_xa` |
| `h` | in 64 byte thô: gói đúng bắt đầu bằng `FA` |
| `w` | đảo vai trò D13/D14 bằng phần mềm (giống đổi chỗ 2 dây xanh). Chưa nhận byte nào thì chương trình **tự** đảo mỗi 3 giây và báo `CO DU LIEU! Day o GPIO.. la TX cua LiDAR` |
| `x` | dừng LiDAR |

3. Thử xong: chọn lại **`env:esp32dev`** → **→ Upload**. **Đừng quên bước này**, không thì xe không
   vào ROS.

## 5. Kiểm tra cuối buổi

- [ ] `[STAT]` có `lidar=OK`, `lspd` ổn định, khi chạy bằng pin
- [ ] `ros2 topic hz /scan` khoảng 4–5 Hz; log bridge có `Stamp LiDAR: ROS time từ ESP32`
- [ ] Vật trước mũi xe nằm trên trục đỏ; vật bên trái hiện bên trái
- [ ] Hộp cách 1 m đo trên RViz ≈ 1 m
- [ ] Quay xe chậm: tường trên RViz **đứng yên**

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| LiDAR **không quay** | Không có 5 V ở dây đỏ: đo buck OUT+, mối hàn, dây đen về GND |
| Quay, nhưng `lidar=--` và log `Chua nhan duoc du lieu` | Tắt điện, **đổi chỗ 2 dây xanh** (D13 ↔ D14); kiểm tra GND chung; thử `lds006_test` (4.8) |
| Log `Motor quet sai toc do` / `sai_toc` tăng mãi | 5 V yếu: đo dây đỏ khi LiDAR quay, phải ≥ 4,85 V; vặn buck lên 5,1 V |
| ESP32 không khởi động, lặp `flash read err` hoặc `assert failed: do_core_init` | Dây LiDAR đang ở **D12** (chân strapping): chuyển sang D14 |
| ESP32 reset khi LiDAR bắt đầu quay | Buck yếu (cần ≥ 1 A); thêm tụ 470–1000 µF ở OUT+/OUT− |
| `decErr` tăng nhanh | Nhiễu: dây ngắn lại, tránh xa dây motor |
| `lidar=OK` nhưng laptop không có `/scan` | Tường lửa: `sudo ufw allow 8889/udp` |
| Bridge cảnh báo `Stamp ESP32 lệch ...` | Đồng hồ chưa đồng bộ xong; tự dùng giờ laptop, vẫn chạy |
| Scan có cụm chấm luôn đi theo xe | Cột, dây cao ngang mặt quét: hạ thấp |

## 7. Ghi vào sổ tay

`LIDAR_ANGLE_CLOCKWISE`, `LIDAR_YAW_OFFSET_DEG`, `lidar_height`, `lidar_x` cuối cùng; `lspd` khi ổn định.

**Buổi sau:** [Buổi 10 — Vẽ bản đồ bằng SLAM](buoi10_slam_ve_ban_do.md)
