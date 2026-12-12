# Phụ lục E — Chạy xe khi encoder chưa hoạt động

Dùng phụ lục này khi xoay bánh mà dòng `[STAT]` vẫn `tick=(0,0)` và `pin=L11 R11` đứng yên.
Có hai phần:

* **Phần A, chạy tạm không encoder:** xe vẫn lái được, vẫn vẽ được bản đồ SLAM để tập và trình bày.
* **Phần B, sửa encoder bằng đồng hồ vạn năng:** khi có đồng hồ, tìm đúng nguyên nhân rồi bật lại encoder.

Hai phần dùng chung một công tắc trong `include/robot_config.h`:

```c
#define USE_WHEEL_ENCODERS      0   // 0 = tạm chạy không encoder, 1 = bình thường
```

---

## Phần A. Chạy tạm không encoder

### A.1. Khác gì so với bình thường

| | Có encoder (`1`) | Không encoder (`0`) |
|---|---|---|
| Điều khiển bánh | PID giữ đúng tốc độ | **Vòng hở**: duty PWM tính thẳng từ lệnh lái |
| `/odom`, TF `odom → base_footprint` | Đo thật từ bánh | **Đứng yên ở gốc** (không đoán) |
| Vị trí trên bản đồ | odom + LiDAR | **Chỉ LiDAR** (slam_toolbox so khớp vòng quét) |
| Báo kẹt bánh (FAULT) | Có | Không (cần encoder) |
| Dòng `[STAT]` | `state=RUN` | `state=RUN(VONG HO)` |

Encoder vẫn được đọc và in ra `tick`, `pin` để bạn tiếp tục dò lỗi.

Vì sao không đoán vị trí theo lệnh lái? Muốn biết xe **đã đi đâu** thì phải **đo** bánh thật sự quay
bao nhiêu, mà việc đó cần encoder. Đoán theo lệnh thì sai dần (bánh trượt, pin yếu, 2 motor không đều),
nhất là khi xe quay. Góc đoán sai quá khoảng 20° là SLAM lạc, tường bị vẽ chồng lệch nhau. Để odom
đứng yên, slam_toolbox tìm vị trí mới quanh vị trí cũ (±0,4 m, ±20° mỗi 0,3 s), giống hệt
chế độ vẽ cầm tay.

Công thức vòng hở (trong `lib/amr_core/src/amr_open_loop.h`):

```
|duty| = OPENLOOP_MIN_DUTY + (1 − OPENLOOP_MIN_DUTY) × |tốc độ bánh muốn| ÷ OPENLOOP_FULL_SPEED_RAD_S
```

### A.2. Bật chế độ và nạp

1. VS Code → `include/robot_config.h`, nhóm **1b**: kiểm tra `#define USE_WHEEL_ENCODERS 0`.
2. Thanh dưới cùng: **✓ Build**, rồi **→ Upload**, rồi **🔌 Serial Monitor**.
3. Lúc khởi động sẽ thấy dòng `USE_WHEEL_ENCODERS 0: chay VONG HO …`.

### A.3. Tìm duty nhỏ nhất làm bánh lăn (`OPENLOOP_MIN_DUTY`)

Kê xe lên hộp cho bánh **không chạm đất**. Chạy bringup và teleop như Buổi 04 và 06:

```bash
ros2 launch amr_bringup bringup.launch.py
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

* Hạ tốc độ teleop xuống khoảng 0.05 m/s (phím `z` nhiều lần). Bấm `i` để tiến.
* **Bánh không quay, chỉ kêu ù:** tăng `OPENLOOP_MIN_DUTY` thêm 0.05, rồi nạp lại.
* **Bánh vọt nhanh dù tốc độ rất thấp:** giảm 0.05.
* Thường ra khoảng **0.25–0.45** với L298N và pin 3S.

Đặt xe xuống **sàn** rồi thử lại: trên sàn có tải, có thể phải tăng thêm khoảng 0.05.

### A.4. Chỉnh tốc độ tối đa (`OPENLOOP_FULL_SPEED_RAD_S`)

Odom đứng yên nên RViz không cho biết xe đi bao xa. Dùng đồng hồ bấm giờ:

1. Đánh dấu vạch xuất phát trên sàn.
2. Teleop tốc độ **0.10 m/s** (`speed 0.10`). Giữ `i` đúng **10 giây**, rồi bấm `k`. Đúng ra xe đi được 1 m.
3. Đo quãng đường **thật** `d` (m) bằng thước.
4. Đặt `OPENLOOP_FULL_SPEED_RAD_S` mới = cũ × `d`. Ví dụ: 10.0 × 1.25 = **12.5**.
5. Nạp lại, thử lại tới khi sai số dưới khoảng 10 %.

Hai bánh motor ATM có thể chạy không đều, nên xe đi hơi cong. Chuyện này bình thường ở chế độ vòng hở, vì không có encoder để bù. LiDAR vẫn tìm đúng vị trí trên bản đồ.

Thông số này chỉ để tốc độ thật gần với tốc độ bạn ra lệnh, **không ảnh hưởng tới bản đồ**.

### A.5. Vẽ bản đồ

```bash
ros2 launch amr_bringup slam.launch.py encoders:=false
```

`encoders:=false` cho slam_toolbox dùng `mapper_params_handheld.yaml`, giống như chế độ vẽ cầm tay:

* tự tìm vị trí bằng cách so khớp từng vòng quét LiDAR;
* xử lý vòng quét theo thời gian, không chờ odom báo đã đi bao xa.

Mẹo lái để bản đồ đẹp (quan trọng hơn bình thường):

* Đi **chậm**: dưới 0.15 m/s, quay dưới 0.5 rad/s.
* **Quay tại chỗ thật chậm** (`turn` khoảng 0.2–0.3). Quay nhanh là kiểu chuyển động dễ làm SLAM lạc nhất. Sau mỗi lần rẽ, dừng khoảng 2 giây.
* Tường bắt đầu **tách đôi** thì dừng ngay, lùi chậm về chỗ cũ. SLAM thường tự khớp lại.
* Đi dọc tường, tránh khoảng trống rộng không có vật để LiDAR bám.

Lưu bản đồ khi **SLAM còn đang chạy**, ở terminal mới:

```bash
ros2 run amr_bringup save_map
```

Lệnh tạo 4 file trong `~/maps/`:

* `amr_map.pgm` + `amr_map.yaml`: ảnh bản đồ như Buổi 10;
* `amr_map.posegraph` + `amr_map.data`: bản đồ dạng slam_toolbox, để **dùng lại khi không encoder** (A.7).

Muốn đặt tên khác: `ros2 run amr_bringup save_map ~/maps/phong_khach`.

### A.6. Tự dẫn đường (Nav2) không encoder

AMCL (Buổi 11) cần odom để biết xe đã di chuyển nên không dùng được. Thay vào đó, **slam_toolbox vừa vẽ
bản đồ vừa định vị** trong lúc Nav2 dẫn đường:

```bash
ros2 launch amr_bringup navigation.launch.py encoders:=false
```

Lệnh này chạy bringup, slam_toolbox (`encoders:=false`), Nav2 và RViz. Nav2 dùng `nav2_params.yaml` có
**ghép đè** `config/nav2_params_no_encoder.yaml`:

| Thay đổi | Vì sao |
|---|---|
| Costmap cục bộ, quay/lùi (behavior) đo trong khung `map` thay cho `odom` | odom đứng yên, đo trong `odom` thì xe như không bao giờ nhúc nhích |
| Tốc độ 0.10 m/s, quay 0.3 rad/s | LiDAR chỉ định vị khoảng 3 lần/giây, đi nhanh là lạc |
| Tắt tính năng dựa vào vận tốc đo, nới dung sai TF và đích | `/odom` vận tốc luôn 0, vị trí cập nhật giật cục |

Cách chạy:

1. Đặt xe ở chỗ xuất phát, bấm **EN** trên ESP32, chạy lệnh trên. Chờ `agent=ON`.
2. **Bản đồ bắt đầu trống:** lái tay bằng teleop một vòng ngắn quanh khu vực muốn đi để có bản đồ
   (như A.5). Muốn khỏi vẽ lại mỗi lần, lưu lại rồi dùng lại theo A.7.
3. Tắt teleop (Ctrl+C) để nó không gửi `/cmd_vel` tranh với Nav2.
4. RViz: **2D Goal Pose**, bấm vào chỗ **đã có bản đồ** (vùng xám trắng), kéo để chọn hướng.
   **Không cần** 2D Pose Estimate.
5. Xe đi chậm, có lúc dừng lại xoay tìm hướng: bình thường. Đứng gần, sẵn sàng tắt pin.

Khó khăn hay gặp:

| Hiện tượng | Lý do | Làm |
|---|---|---|
| Xe đứng im, Nav2 báo `Failed to make progress` | `OPENLOOP_MIN_DUTY` thấp: lệnh 0.10 m/s không đủ làm bánh lăn | Tăng `OPENLOOP_MIN_DUTY` 0.05 (A.3) |
| Đường đi (màu xanh) vẽ xuyên qua vùng chưa có bản đồ rồi xe dừng | Planner cho đi qua vùng chưa biết | Lái tay vẽ thêm bản đồ vùng đó trước |
| Vị trí xe trên bản đồ nhảy, tường tách đôi | SLAM lạc (phòng trống, hành lang dài) | Dừng, lái tay chậm về chỗ nhiều đồ vật, đợi khớp lại |

### A.7. Dùng lại bản đồ đã lưu

Vẽ một lần (A.5 hoặc A.6), lưu bằng `ros2 run amr_bringup save_map`. Lần sau:

```bash
ros2 launch amr_bringup navigation.launch.py encoders:=false posegraph:=~/maps/amr_map
```

slam_toolbox chạy chế độ **localization**: nạp `amr_map.posegraph`, **không vẽ thêm**, chỉ so khớp LiDAR
với bản đồ cũ để biết xe ở đâu. Chỉ chạy SLAM để xem (không Nav2) thì dùng
`slam.launch.py encoders:=false posegraph:=~/maps/amr_map`.

1. **Đặt xe đúng chỗ bắt đầu vẽ** bản đồ đó, quay đầu như lúc vẽ. Xe sẽ hiện ngay đúng chỗ.
2. Đặt xe chỗ khác: RViz **2D Pose Estimate**, bấm vào chỗ xe đứng thật, kéo theo hướng đầu xe.
   Chờ vài giây cho các chấm đỏ (LiDAR) nằm khớp lên tường.
3. Khớp rồi thì **2D Goal Pose** như A.6.

| Hiện tượng | Làm |
|---|---|
| Launch tắt ngay, báo `Không thấy ….posegraph` | Chưa lưu bằng `save_map` (lệnh `map_saver_cli` chỉ tạo `.pgm/.yaml`), hoặc sai tên |
| Chấm đỏ lệch tường, xe hiện sai chỗ | 2D Pose Estimate lại, cẩn thận hướng đầu xe |
| Đồ đạc trong phòng đã đổi nhiều | Vẽ lại bản đồ mới |

### A.8. Giới hạn

* Nav2 chạy được nhưng **chậm, hay khựng**, dễ lạc ở chỗ trống. Đủ để trình diễn ngắn trong phòng nhiều đồ. Chạy tốt thì cần encoder (Phần B).
* Không có báo kẹt bánh: luôn đứng gần, sẵn sàng **tắt công tắc pin**.

---

## Phần B. Sửa encoder khi có đồng hồ vạn năng

### B.1. Kết quả đo motor của xe (12/12)

Motor tháo từ máy ATM (thân in `5510000036`), mạch encoder tròn in `3732 ENC`, hàng 6 chân hàn có số `1`
ở một đầu. Đã đo bằng đồng hồ (Ω, diode, thông mạch):

| Chân hàn | Chức năng | Bằng chứng |
|---|---|---|
| 1, 2 | Motor | 2–20 Ω giữa hai chân, nối 2 cục hàn to ở mép mạch |
| **3** | **VCC encoder** | Nối với cả 2 điện trở kéo lên 10 kΩ (3–5 = 3–6 = 9,9 kΩ) |
| **4** | **GND encoder** | Diode: đỏ ở 4, đen ở 3 hoặc 5 → 0,56–0,57 (diode bảo vệ của chip) |
| 5 | Kênh A (chip Hall H1) | 5–6 = 20 kΩ (qua 2 điện trở kéo lên) |
| 6 | Kênh B (chip Hall H2) | Thông mạch với chân H2 |

⚠️ Lúc đầu đã **đoán ngược 3 và 4** (cấp nguồn ngược) nên encoder không bao giờ ra xung. Dây được nối dài
qua co nhiệt và **đổi màu**: luôn theo **số chân trên mạch**.

Cách tự tìm chân trên một encoder lạ (tắt điện, thang Ω): đo 6 cặp giữa 4 chân không phải motor. Chân có
**2 cặp cùng giá trị** (giá trị điện trở kéo lên) là **VCC**; 2 chân đó là **A, B** (giữa chúng ra gấp đôi);
chân còn lại là **GND**. Kiểm tra bằng thang diode: đỏ ở GND, đen ở VCC ra 0,5–0,7.

### B.2. Đấu và thử

Điện trở kéo lên trên mạch nối lên **chân 3**, nên cấp **3V3** thì tín hiệu A, B chỉ 0–3,3 V: cắm thẳng vào
ESP32, không cần điện trở.

| Chân hàn | Nối vào |
|---|---|
| 3 (VCC) | **3V3** của ESP32 (cột V của đế mở rộng không có điện) |
| 4 (GND) | **G** / GND |
| 5 (A) | S hàng D18 (bánh trái) / D16 (bánh phải) |
| 6 (B) | S hàng D19 (bánh trái) / D17 (bánh phải) |

Thử: bật điện, Serial Monitor, xoay bánh chậm: `pin=L..` / `pin=R..` nhảy và `tick` tăng giảm. Đo bằng
đồng hồ (que đen GND, que đỏ ở chân tín hiệu, **nhích bánh khẽ**): kênh tốt nhảy 0 ↔ 3,3 V; quay đều thì
đồng hồ chỉ ~1,6 V (trung bình). Kênh luôn đứng một số là kênh hỏng.

**Xe này:** bánh trái đủ 2 kênh; bánh phải **kênh B (chân 6) hỏng** (luôn 3,3 V, kể cả khi rút khỏi ESP32).
Firmware đặt `ENCODER_RIGHT_SINGLE_CHANNEL 1`: chỉ đếm kênh A, mỗi cạnh tính 2 tick (đơn vị tick/vòng giữ
nguyên), chiều quay lấy theo dấu lệnh motor. Bánh phải bị đẩy ngược bằng tay lúc không có lệnh sẽ đếm sai
chiều; xe chạy bình thường thì không ảnh hưởng.

### B.3. Bật lại encoder

1. Đếm **tick cho 1 vòng bánh**, mỗi bánh: bấm **EN**, xoay đúng 1 vòng **về phía trước**, đọc `tick`.
   Đặt `ENCODER_PPR` = số đó ÷ 4. Motor ATM có tỉ số truyền riêng, không phải 374. Hai bánh phải ra gần
   bằng nhau (bánh phải một kênh vẫn ra cùng đơn vị).
2. Đặt `#define USE_WHEEL_ENCODERS 1`, rồi Build và Upload.
3. Làm lại Buổi 05 (chiều quay: bánh trái chỉnh `ENCODER_LEFT_INVERTED`; bánh phải một kênh không cần),
   06 (PID), 08 (hiệu chỉnh odometry).
4. Vẽ bản đồ bằng lệnh bình thường (bỏ `encoders:=false`).
