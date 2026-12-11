# Buổi 10 — Vẽ bản đồ phòng bằng SLAM

## 1. Mục tiêu

* Hiểu SLAM giải quyết vấn đề gì, và vì sao cần thêm khung toạ độ `map`.
* Lái robot vẽ bản đồ một phòng (hoặc cả nhà), rồi lưu bản đồ thành file.

## 2. Chuẩn bị

* Xong Buổi 09: `/scan` đúng hướng, tường đứng yên khi xe quay.
* Odometry đã hiệu chỉnh (Buổi 08).
* Phòng gọn: dọn dây điện dưới sàn, đóng cửa các phòng không muốn vẽ.
* Pin đầy.

## 3. Hiểu dự án

### 3.1. Vấn đề: odometry trôi dần

Odometry (Buổi 08) **cộng dồn** từng bước nhỏ. Mỗi bước sai một chút (bánh trượt, sàn gồ ghề), và sai
số **tích luỹ mãi**. Đi một vòng quanh phòng, xe có thể tưởng mình lệch vài chục cm so với thật.

**SLAM** (Simultaneous Localization And Mapping: vừa định vị vừa vẽ bản đồ) dùng LiDAR để sửa:

1. Vẽ dần bản đồ từ các vòng quét.
2. Mỗi vòng quét mới, **so khớp** với bản đồ đã có ("tường này trông giống tường kia, vậy mình đang ở
   đây"), rồi suy ra vị trí thật của xe.
3. Khi xe **quay lại chỗ cũ**, nhận ra và kéo cả bản đồ về cho khớp. Bước này gọi là **đóng vòng**
   (loop closure).

### 3.2. Thêm một tầng toạ độ: `map`

```
map                 ← khung bản đồ: cố định, không trôi
 └── odom           ← slam_toolbox phát map → odom: "độ trôi của odometry, đo bằng LiDAR"
      └── base_footprint   ← ESP32 phát (Buổi 04): mượt, nhanh, nhưng trôi dần
           └── ...
```

ESP32 **không cần biết** gì về bản đồ. Nó vẫn phát `odom → base_footprint` như cũ. slam_toolbox phát
thêm `map → odom` để **bù độ trôi**. Kết hợp lại, `map → base_footprint` là vị trí thật của xe trên bản
đồ.

### 3.3. File của dự án dùng trong buổi này

**`ros2_ws/src/amr_bringup/launch/slam.launch.py`** khởi động:

```
slam.launch.py
├── bringup.launch.py   (Agent, LiDAR bridge, URDF: giống Buổi 04)
├── slam_toolbox        (chế độ online async: vẽ trong khi đang chạy)
└── RViz (slam.rviz)    Fixed Frame = map
```

**`ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml`**: tham số slam_toolbox:

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `base_frame` | `base_footprint` | "vị trí xe" là điểm trên mặt đất |
| `resolution` | 0.05 | mỗi ô bản đồ 5 cm |
| `max_laser_range` | 8.0 | bỏ tia xa hơn 8 m (LiDAR giá rẻ kém chính xác ở xa) |
| `minimum_travel_distance` / `heading` | 0.2 m / 0.2 rad | chỉ thêm vòng quét mới vào bản đồ sau khi xe đi 20 cm hoặc quay khoảng 11° |
| `transform_timeout` | 0.5 | chờ TF tới 0,5 s, vì `/odom` qua Wi-Fi có thể trễ |
| `map_update_interval` | 3.0 | vẽ lại ảnh bản đồ mỗi 3 giây |

### 3.4. (Tuỳ chọn) Vẽ cầm tay

Dự án còn có `slam_handheld.launch.py`: vẽ bản đồ khi **cầm LiDAR đi** (không cần Agent, odometry đứng
yên). Xe đã chạy đủ rồi thì **không cần**: bản đồ vẽ bằng robot dùng odometry làm gợi ý, quét đúng độ
cao robot (~15 cm), nên chính xác hơn, và **đây là bản đồ Nav2 dùng** ở Buổi 11.

**Encoder chưa chạy** (firmware `USE_WHEEL_ENCODERS 0`)? Vẫn vẽ bằng xe được: thay lệnh ở mục 4.1 bằng
`ros2 launch amr_bringup slam.launch.py encoders:=false` và lái thật chậm. Xem
[Phụ lục E](phu_luc_e_chay_khong_encoder.md#a5-vẽ-bản-đồ).

## 4. Làm

### 4.1. Khởi động

Đặt xe ở **điểm xuất phát** dễ nhận ra (ví dụ góc thảm, mũi xe hướng thẳng một bức tường). **Đánh dấu
bằng băng dính** vị trí và hướng. Buổi 11 sẽ cần đặt xe về đúng chỗ này.

Terminal 1 (tắt bringup cũ nếu đang chạy):

```bash
ros2 launch amr_bringup slam.launch.py
```

RViz mở với Fixed Frame `map`. Vài giây sau, phần bản đồ đầu tiên hiện ra: **trắng** = trống, **đen**
= vật cản, **xám** = chưa biết.

Terminal 2, lái chậm:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.5
```

### 4.2. Lái để vẽ bản đồ đẹp

* **Đi chậm** (≤ 0,2 m/s) và **quay chậm**. LiDAR chỉ quét 4–7 vòng mỗi giây; quay nhanh thì mỗi vòng
  quét bị "méo", tường bị nhoè.
* Đi **dọc tường**, cách tường 0,5–1 m. **Dừng một chút ở góc phòng**.
* Đi hết các khu vực cần vẽ. Ô xám còn nhiều ở đâu thì đi tới đó.
* Cuối cùng **quay về điểm xuất phát** để slam_toolbox **đóng vòng**: có thể thấy bản đồ "giật" nhẹ một
  cái để khớp lại. Đó là dấu hiệu tốt.

**Theo dõi trên RViz:** tường phải là **một nét mảnh, liền**. Tường bị **đôi** hoặc **nhoè** là sai số
lớn: đi chậm lại, và kiểm tra lại Buổi 08–09.

### 4.3. Lưu bản đồ

Khi đã ưng ý, **không tắt slam.launch.py**. Terminal 3:

```bash
mkdir -p ~/maps && ros2 run nav2_map_server map_saver_cli -f ~/maps/amr_map
```

Tạo 2 file:

| File | Nội dung |
|---|---|
| `~/maps/amr_map.pgm` | **ảnh** bản đồ, mở được bằng trình xem ảnh: trắng = trống, đen = vật cản, xám = chưa biết |
| `~/maps/amr_map.yaml` | **mô tả** ảnh: mỗi điểm ảnh bao nhiêu mét (`resolution: 0.05`), góc dưới trái ảnh nằm ở toạ độ nào (`origin`), ngưỡng trống/vật cản |

Tên `amr_map` là tên Buổi 11 dùng mặc định.

> Encoder chưa chạy? Lưu bằng `ros2 run amr_bringup save_map` thay cho lệnh trên: thêm 2 file
> `.posegraph` + `.data` để dùng lại bản đồ khi không encoder
> ([Phụ lục E, A.7](phu_luc_e_chay_khong_encoder.md#a7-dùng-lại-bản-đồ-đã-lưu)).

Mở ảnh xem thử:

```bash
xdg-open ~/maps/amr_map.pgm
```

Có thể sửa ảnh bằng GIMP: tô đen một vùng không muốn robot đi vào (ví dụ chân cầu thang), tô trắng
vết nhiễu. Robot sẽ tin bản đồ đã sửa.

## 5. Kiểm tra cuối buổi

- [ ] Bản đồ có tường liền nét, không đôi, không nhoè
- [ ] Đã quay về điểm xuất phát (đóng vòng)
- [ ] Có 2 file `~/maps/amr_map.pgm` và `~/maps/amr_map.yaml`
- [ ] Vị trí và hướng xuất phát đã đánh dấu trên sàn và ghi vào sổ tay
- [ ] Giải thích được ai phát `map → odom`, ai phát `odom → base_footprint`, và vì sao cần cả hai

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| RViz báo không có frame `map` | slam_toolbox chưa nhận đủ `/scan` hoặc TF: kiểm tra `ros2 topic hz /scan`; ESP32 đã kết nối chưa |
| Tường bị đôi, bản đồ xoay lệch dần | Quay chậm hơn; odometry góc sai (Buổi 08, phần L); hướng LiDAR sai (Buổi 09) |
| Bản đồ "nhảy" lung tung | Hành lang dài, trống, giống nhau: LiDAR không có gì để so khớp. Đi gần vật có hình dạng đặc trưng |
| Cảnh báo `Message Filter dropping message` | TF tới trễ (Wi-Fi). Thỉnh thoảng thì không sao; liên tục thì kiểm tra `link=` trong `[STAT]` |
| `map_saver_cli` báo timeout | slam.launch.py đã tắt: phải lưu **khi nó còn chạy** |

## 7. Ghi vào sổ tay

Vị trí và hướng xuất phát; tên file bản đồ.

**Buổi sau:** [Buổi 11 — Nav2 tự dẫn đường](buoi11_nav2_tu_dan_duong.md)
