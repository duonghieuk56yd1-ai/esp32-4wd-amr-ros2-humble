# Buổi 06 — Vẽ bản đồ cầm tay: SLAM khi chưa có động cơ

## 1. Mục tiêu

* Hiểu **SLAM** là gì, và vì sao nó vẽ được bản đồ **chỉ bằng LiDAR**, không cần bánh xe.
* Cầm cụm ESP32 + LiDAR đi một vòng quanh phòng, thấy bản đồ hiện dần trên RViz, rồi **lưu bản đồ**
  thành file.

Đây là lúc bạn thấy được "phép màu" chính của dự án, trước khi phải lắp khung xe, motor hay pin.

## 2. Chuẩn bị

* Xong Buổi 05: `lidar=OK`, `/scan` đúng hướng, đã dán mũi tên "phía trước" trên LiDAR.
* Một **tấm phẳng** (bìa cứng, tấm gỗ mỏng, nắp hộp) để gắn ESP32 + breadboard + LiDAR. LiDAR phải
  **nằm phẳng**: tia laser nghiêng thì "chạm" sàn hoặc trần, bản đồ sai.
* **Sạc dự phòng** đã nuôi LiDAR từ Buổi 05. Nối thêm dây 5V → **VIN** của ESP32 (Buổi 05, mục 4.3) để
  cả cụm không còn dây nối laptop.
* Laptop đặt yên một chỗ, **cùng Wi-Fi** với ESP32 (Buổi 02).
* Một căn phòng có đồ đạc, góc cạnh. Tránh hành lang dài trống trơn.

## 3. Hiểu dự án

### 3.1. SLAM là gì

**SLAM** (Simultaneous Localization And Mapping) là **vừa vẽ bản đồ, vừa biết mình đang ở đâu trên
bản đồ đó**. Hai việc này dựa vào nhau:

* muốn vẽ đúng, phải biết LiDAR đang đứng ở đâu khi quét;
* muốn biết mình ở đâu, phải có bản đồ để so.

Cách giải quyết: làm cả hai **cùng lúc, từng bước nhỏ**.

1. Vòng quét đầu tiên trở thành bản đồ ban đầu. Vị trí lúc đó là gốc toạ độ `(0, 0)`.
2. Mỗi vòng quét mới, tìm vị trí sao cho các chấm của vòng mới **trùng khớp nhất** với tường đã có
   trên bản đồ. Việc này gọi là **so khớp vòng quét** (scan matching).
3. Biết vị trí rồi thì "tô" vòng quét mới vào bản đồ: bản đồ lớn dần.
4. Khi quay lại chỗ cũ, nhận ra "chỗ này mình đã qua", rồi kéo cả bản đồ cho khớp lại. Việc này gọi là
   **đóng vòng** (loop closure).

### 3.2. Không có bánh xe thì sao

Khi có bánh xe (từ Buổi 13), **odometry** từ encoder cho SLAM một **dự đoán** "xe vừa đi tới khoảng
20 cm", rồi SLAM chỉ cần tìm quanh dự đoán đó.

Bây giờ chưa có bánh xe, nên **không có dự đoán**: SLAM coi như bạn đứng yên, rồi **tự tìm** vị trí mới
trong một vùng xung quanh vị trí cũ. Vì thế:

* phải **đi chậm** (khoảng 1 bước chân mỗi giây) và **xoay chậm**, để giữa hai lần so khớp bạn không
  đi ra ngoài vùng tìm kiếm (±40 cm);
* cần **đồ vật có hình dạng** để so khớp. Ở hành lang dài, trơn, mọi vòng quét trông giống nhau, SLAM
  không biết bạn đã đi bao xa.

### 3.3. Các khung toạ độ

```
map                  ← slam_toolbox phát map → odom: "LiDAR đang ở đâu trên bản đồ"
 └── odom            ← launch phát odom → base_footprint ĐỨNG YÊN (chưa có bánh xe)
      └── base_footprint → base_link → laser_frame   (URDF, Buổi 04)
```

Khi có xe (Buổi 13), ESP32 sẽ phát `odom → base_footprint` từ encoder, và slam_toolbox chỉ phải **bù
phần trôi**. Bây giờ `odom → base_footprint` đứng yên, nên slam_toolbox gánh **toàn bộ** chuyển động
trong `map → odom`.

### 3.4. File của dự án dùng trong buổi này

**`ros2_ws/src/amr_bringup/launch/slam_handheld.launch.py`** khởi động:

```
slam_handheld.launch.py
├── amr_lidar_bridge          UDP 8889 → /scan (giống Buổi 05)
├── robot_state_publisher     URDF: base_footprint → base_link → laser_frame
├── joint_state_publisher     2 bánh xe đứng yên ở góc 0 (chưa có ESP32 báo góc bánh)
├── static_transform_publisher odom → base_footprint đứng yên
├── slam_toolbox              tham số mapper_params_handheld.yaml
└── RViz (slam_handheld.rviz) Fixed Frame = map
```

Launch này **không chạy micro-ROS Agent**. ESP32 vẫn gửi gói LiDAR bình thường, vì LiDAR không đi qua
micro-ROS (Buổi 05, mục 3.3). Đèn LED nháy chậm ("chờ Agent") là **bình thường**.

> **Vì sao không chạy Agent?** Khi có Agent, ESP32 cũng phát `odom → base_footprint`. Hai chương
> trình cùng phát một TF sẽ "giành" nhau, robot trên RViz nhảy lung tung.

**`ros2_ws/src/amr_bringup/config/mapper_params_handheld.yaml`**: giống bản dùng trên xe
(`mapper_params_online_async.yaml`, Buổi 13), chỉ khác 4 tham số:

| Tham số | Trên xe | Cầm tay | Vì sao |
|---|---|---|---|
| `minimum_travel_distance` | 0.2 | **0.0** | Trên xe: chỉ xử lý vòng quét mới khi odometry báo đã đi 20 cm. Cầm tay: odometry luôn báo 0, nên phải tắt điều kiện này |
| `minimum_travel_heading` | 0.2 | **0.0** | Tương tự, với góc quay |
| `minimum_time_interval` | 0.5 | **0.3** | Thay vào đó, xử lý theo thời gian: khoảng 3 vòng quét mỗi giây |
| `correlation_search_space_dimension` | 0.5 | **0.8** | Vùng tìm vị trí mới rộng hơn (±40 cm), vì không có dự đoán từ bánh xe |

Có test tự động (`test_slam_handheld_params`) bảo đảm hai file chỉ khác đúng 4 dòng này.

### 3.5. Đã thử bằng mô phỏng

Trước khi đưa cho bạn, cấu hình này đã chạy với một LiDAR **giả lập**: đi bộ 0,3 m/s quanh một phòng
7 × 5 m (có một cái hộp, một vách ngăn, một tấm chắn xiên), rồi quay về chỗ cũ. Sai số vị trí trung
bình **9 cm**, lớn nhất 20 cm. Bản đồ lưu được:

![Bản đồ vẽ từ LiDAR giả lập](hinh/ban_do_cam_tay_mo_phong.png)

Bản đồ thật của bạn sẽ "bẩn" hơn: có đồ đạc, chân bàn ghế, người đi lại.

## 4. Làm

### 4.1. Lắp cụm cầm tay

1. Gắn LiDAR lên tấm phẳng bằng băng dính 2 mặt hoặc dây rút, **mũi tên "phía trước" quay về một cạnh**
   của tấm. Đó là hướng bạn sẽ đi.
2. Gắn breadboard và ESP32 **phía sau** LiDAR, thấp hơn mặt quét. Dây không được che tia laser.
3. Rút cáp laptop, nối dây 5V → VIN, cắm sạc dự phòng. LiDAR phải quay, LED nháy chậm.

Có hai cách cầm:

| Cách | Làm thế nào | Ưu / nhược |
|---|---|---|
| **A. Đặt lên ghế xoay có bánh, hoặc thùng giấy trên xe đẩy** | Đẩy chậm từ phía sau | Phẳng, đều, dễ nhất. Người bạn hiện thành một cụm chấm phía sau, vẫn chạy được |
| **B. Cầm ngang ngực, hai tay đưa ra trước** | Đi chậm, giữ tấm phẳng | Không cần dụng cụ. Khó giữ phẳng; tay hơi rung cũng được |

Gắn LiDAR thấp, khoảng 15–50 cm như robot, thì bản đồ thấy cả chân bàn ghế. Cầm cao hơn thì bản đồ
"sạch" hơn (chỉ thấy tường) nhưng khác với những gì robot sẽ thấy sau này.

### 4.2. Khởi động

Đặt cụm LiDAR ở **điểm xuất phát**, ví dụ giữa phòng, mũi tên hướng về một bức tường. Trên laptop
(**tắt `bringup.launch.py` nếu đang chạy**, vì nó có Agent):

```bash
ros2 launch amr_bringup slam_handheld.launch.py
```

Trong log phải có:

```
[lidar_bridge]: Nhận LiDAR LDS-006 từ 192.168.x.x: 360 tia, 4.3 Hz, ...
[slam_toolbox]: Registering sensor: [Custom Described Lidar]
```

RViz mở với Fixed Frame `map`. Vài giây sau, phần bản đồ đầu tiên hiện ra quanh xe 3D:

* **trắng** = chỗ trống (tia laser đi qua được);
* **đen** = vật cản;
* **xám** = chưa biết.

### 4.3. Đi một vòng vẽ bản đồ

* **Đi thật chậm**: khoảng 1 bước chân mỗi giây. Dừng 1–2 giây sau mỗi vài bước.
* **Xoay thật chậm**: một vòng 360° mất ít nhất 10 giây. Xoay nhanh là lỗi hay gặp nhất.
* Đi **dọc tường**, cách tường 0,5–1 m, **dừng ở góc phòng**.
* Đi hết các vùng còn xám. Cuối cùng **quay về điểm xuất phát** để đóng vòng: có thể thấy bản đồ "giật"
  nhẹ một cái để khớp lại, đó là dấu hiệu tốt.

**Theo dõi trên RViz:**

* xe 3D di chuyển theo bạn trên bản đồ;
* các chấm nối nhau (**Pose Graph**) là những chỗ slam_toolbox đã dùng để vẽ: chính là quãng đường bạn
  đã đi;
* tường phải là **một nét mảnh, liền**. Nếu tường hiện **đôi** hoặc **nhoè**, dừng lại 2–3 giây cho
  SLAM bắt kịp, rồi đi chậm hơn.

### 4.4. Lưu bản đồ

Khi đã ưng ý, **không tắt `slam_handheld.launch.py`**. Mở terminal 2:

```bash
mkdir -p ~/maps && ros2 run nav2_map_server map_saver_cli -f ~/maps/ban_do_cam_tay
```

Thấy `Map saved successfully` là xong. Tạo 2 file:

| File | Nội dung |
|---|---|
| `~/maps/ban_do_cam_tay.pgm` | **ảnh** bản đồ: trắng = trống, đen = vật cản, xám = chưa biết |
| `~/maps/ban_do_cam_tay.yaml` | **mô tả** ảnh: mỗi điểm ảnh bao nhiêu mét (`resolution: 0.05`), góc ảnh nằm ở toạ độ nào (`origin`) |

Mở ảnh xem:

```bash
xdg-open ~/maps/ban_do_cam_tay.pgm
```

### 4.5. Thử nghiệm để hiểu

1. **Xoay nhanh** một vòng tại chỗ: bản đồ xuất hiện tường "ma" xiên lệch. Đó là vì giữa hai lần so
   khớp bạn đã xoay ra ngoài vùng tìm kiếm.
2. Đi vào một **hành lang dài, trống**: xe 3D trên RViz đi chậm hơn bạn hoặc đứng yên. LiDAR không có
   gì khác biệt để so khớp.
3. Nhờ một người **đi ngang** trước LiDAR: vệt người hiện rồi mờ dần, vì các vòng quét sau "xoá" lại.

## 5. Kiểm tra cuối buổi

- [ ] RViz hiện bản đồ lớn dần theo bước đi, xe 3D di chuyển theo
- [ ] Đã quay về điểm xuất phát (đóng vòng)
- [ ] Có 2 file `~/maps/ban_do_cam_tay.pgm` và `.yaml`, mở ảnh thấy đúng hình căn phòng
- [ ] Giải thích được: "so khớp vòng quét" là gì, và vì sao **không có bánh xe** thì phải đi chậm hơn
- [ ] Giải thích được vì sao launch này **không chạy** micro-ROS Agent

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| RViz báo không có frame `map` | Chưa có `/scan`: `ros2 topic hz /scan`. ESP32 có cắm điện, LiDAR có quay, `lidar=OK`? |
| Không có `/scan` dù `lidar=OK` | ESP32 đang gửi tới **IP laptop cũ** (đổi Wi-Fi?): sửa `AGENT_IP` (Buổi 02), nạp lại. Tường lửa: `sudo ufw allow 8889/udp` |
| Xe 3D nhảy lung tung, bản đồ chồng chéo | Đang chạy **cả** `bringup.launch.py` (có Agent): tắt hết, chỉ chạy `slam_handheld.launch.py` |
| Tường bị đôi, bản đồ xoay lệch dần | Đi và xoay chậm hơn; giữ LiDAR phẳng; kiểm tra lại hướng (Buổi 05, mục 4.6) |
| Xe 3D đứng yên khi bạn đi | Hành lang trống hoặc đi quá nhanh: quay về chỗ có đồ đạc, đứng yên vài giây |
| Bản đồ bị **lật gương** so với thực tế (trái thành phải) | `LIDAR_ANGLE_CLOCKWISE` sai (Buổi 05, mục 4.6) |
| `map_saver_cli` báo lỗi / timeout | `slam_handheld.launch.py` đã tắt: phải lưu **khi nó còn chạy** |
| Wi-Fi rớt khi đi xa laptop | Đứng gần router hơn; xem `rssi` trong `[STAT]` (Buổi 02) |

## 7. Ghi vào sổ tay

Tên file bản đồ; cách cầm nào cho bản đồ đẹp hơn; tốc độ đi và xoay hợp lý với bạn.

**Đến đây là hết giai đoạn B.** Bạn đã có LiDAR chạy được và một bản đồ thật. Khi có khung xe, motor,
driver và pin, làm tiếp [Buổi 07 — Nhận hàng, kiểm tra linh kiện và lắp khung xe](buoi07_lap_khung_xe.md).
Ở Buổi 13 bạn sẽ vẽ lại bản đồ **bằng robot**, có thêm odometry từ bánh xe nên chính xác hơn, và đó là
bản đồ Nav2 dùng để tự dẫn đường.
