# Buổi 11 — Nav2: robot tự dẫn đường, tránh vật cản

## 1. Mục tiêu

* Hiểu Nav2 gồm những bộ phận nào: **định vị**, **bản đồ chi phí**, **lập kế hoạch đường đi**, **bám
  đường**.
* Bấm một điểm trên bản đồ, robot tự đi tới, tự vòng qua vật cản. **Đây là đích cuối của dự án.**
* Biết chỉnh những tham số chính khi robot chạy chưa ưng ý.

## 2. Chuẩn bị

* Xong Buổi 10: có `~/maps/amr_map.yaml` và `.pgm`.
* Vạch xuất phát trên sàn còn nguyên.
* Pin đầy, sàn thoáng, một hộp giấy để thử tránh vật cản.

## 3. Hiểu dự án

### 3.1. Nav2 trả lời 3 câu hỏi

```
 "Tôi đang ở đâu?"            "Đi đường nào?"                 "Lái thế nào để bám đường?"
 ┌────────────────┐           ┌──────────────────┐            ┌──────────────────────────┐
 │ AMCL           │  map →    │ Planner (NavFn)  │ đường đi   │ Controller (Regulated    │  /cmd_vel
 │ so khớp /scan  │  odom ──► │ trên global      │ ─────────► │ Pure Pursuit) trên       │ ─────────►
 │ với bản đồ đã  │           │ costmap          │            │ local costmap            │  velocity
 │ lưu            │           └──────────────────┘            └──────────────────────────┘  smoother
 └────────────────┘                                                                          → ESP32
```

| Bộ phận | Làm gì | Chú ý |
|---|---|---|
| **map_server** | đọc file bản đồ, phát `/map` | |
| **AMCL** | định vị: so vòng quét LiDAR với bản đồ đã lưu, phát `map → odom` (thay slam_toolbox của Buổi 10) | `set_initial_pose: true`: lúc bật, coi xe đang ở **gốc bản đồ** = điểm xuất phát Buổi 10 |
| **Global costmap** | bản đồ "chi phí" toàn phòng: tường + vùng đệm quanh tường | cập nhật 1 lần/giây |
| **Local costmap** | bản đồ chi phí 3 × 3 m quanh xe, lấy vật cản **mới** từ `/scan` | cập nhật 5 lần/giây |
| **Planner** (NavFn) | tìm đường **ngắn nhất, an toàn** từ xe tới đích trên global costmap | tính lại khoảng 1 lần/giây |
| **Controller** (Regulated Pure Pursuit) | chọn một điểm phía trước trên đường, ra `/cmd_vel` để lái tới đó | 10 lần/giây |
| **Velocity smoother** | làm mượt `/cmd_vel`, gửi đều 20 lần/giây | nhờ vậy không dính timeout 0,5 s của ESP32 |

### 3.2. Costmap: vì sao robot không đi sát tường

Mỗi ô bản đồ có một **chi phí**:

```
  tường ███ │ chắc chắn va chạm │ vùng đệm (inflation): chi phí giảm dần │ trống
            │ (footprint)       │ (inflation_radius 0,20 m)              │
```

* `footprint`: xe là **hình chữ nhật** đúng thân xe, khoảng 31 × 24 cm tính cả bánh (Buổi 07). Thân xe
  chạm vào tường là va chạm. Nav2 tự kiểm tra cả lúc quay tại chỗ (đầu xe quét bán kính ~27 cm).
* `inflation_radius: 0.20`: ngoài vùng đó, chi phí vẫn cao rồi giảm dần, nên planner thích đi **giữa
  lối** hơn là sát tường.

Trên RViz bạn sẽ thấy costmap là các vùng **màu** quanh tường.

### 3.3. File của dự án dùng trong buổi này

**`ros2_ws/src/amr_bringup/launch/navigation.launch.py`**:

```
navigation.launch.py  (map:=~/maps/amr_map.yaml mặc định)
├── bringup.launch.py         Agent, LiDAR, URDF
├── Định vị:  map_server + AMCL           (mặc định)
│         hoặc slam_toolbox               (slam:=true: vừa vẽ vừa đi)
├── Nav2: planner, controller, costmap, behavior, velocity smoother
└── RViz (navigation.rviz)
```

**`ros2_ws/src/amr_bringup/config/nav2_params.yaml`**: các tham số đáng biết:

| Tham số | Giá trị | Ý nghĩa | Chỉnh khi |
|---|---|---|---|
| `transform_tolerance` | 0.5 | chờ TF trễ tới 0,5 s (Wi-Fi) | Nav2 báo lỗi TF liên tục → tăng |
| `desired_linear_vel` | 0.25 | tốc độ đi thẳng (m/s) | muốn nhanh/chậm hơn |
| `rotate_to_heading_min_angle` | 0.785 | lệch hướng > 45° thì quay tại chỗ trước | |
| `footprint` (2 chỗ) | chữ nhật x −0,065…0,245, y ±0,12 | kích thước xe | đổi thân xe |
| `inflation_radius` (2 chỗ) | 0.20 | vùng đệm quanh vật cản | xe không chịu qua cửa hẹp → giảm |
| `xy_goal_tolerance` | 0.15 | tới cách đích 15 cm là coi như tới | |
| `velocity_smoother` `max_velocity` | [0.30, 0.0, 1.5] | trần tốc độ cuối cùng gửi ESP32 | |

Sửa xong **không cần build lại** (đã `--symlink-install`), chỉ cần tắt và chạy lại launch.

## 4. Làm

### 4.1. Khởi động

Đặt xe **đúng vạch và đúng hướng xuất phát** của Buổi 10. Terminal 1:

```bash
ros2 launch amr_bringup navigation.launch.py
```

Vài giây sau RViz hiện bản đồ, xe, các chấm LiDAR đỏ, và costmap.

### 4.2. Kiểm tra định vị

Các **chấm đỏ LiDAR phải trùng với tường đen** trên bản đồ.

Nếu lệch (đặt xe chưa đúng vạch):

1. Bấm nút **2D Pose Estimate** trên thanh công cụ RViz.
2. Nhấn chuột tại vị trí **thật** của xe trên bản đồ, **giữ và kéo** theo hướng mũi xe, rồi thả.
3. Chấm đỏ nhảy về khớp tường. Lái nhẹ bằng teleop một chút, AMCL sẽ tự tinh chỉnh thêm.

### 4.3. Ra lệnh đi tới đích

1. Bấm **Nav2 Goal** (hoặc **2D Goal Pose**).
2. Nhấn chuột tại điểm đích trên bản đồ, **kéo** để chọn hướng xe khi tới nơi, rồi thả.
3. Nav2 vẽ **đường xanh** (kế hoạch), và xe bắt đầu chạy. Lệch hướng nhiều thì quay tại chỗ trước, rồi
   đi theo đường.

Panel **Navigation 2** ở góc RViz hiện trạng thái; nút **Cancel** để huỷ.

**Dừng khẩn cấp:** `Ctrl+C` ở terminal 1 (ESP32 tự dừng sau 0,5 s không có lệnh), hoặc tắt công tắc
pin.

### 4.4. Thử tránh vật cản

1. Ra lệnh đi tới một đích xa.
2. Khi xe đang chạy, đặt hộp giấy **chắn ngang** đường.
3. Quan sát: hộp hiện trên local costmap (vùng màu), đường xanh **tính lại** vòng qua hộp (khoảng 1
   giây). Vật quá gần thì xe dừng chờ, đường thông thì đi tiếp.

### 4.5. Vừa vẽ bản đồ vừa đi (tuỳ chọn)

Không cần bản đồ có sẵn; slam_toolbox thay cho map_server + AMCL:

```bash
ros2 launch amr_bringup navigation.launch.py slam:=true
```

Bấm Nav2 Goal vào vùng **đã thấy** trên bản đồ, robot vừa đi vừa vẽ tiếp.


### 4.6. Encoder chưa chạy

Firmware đang `USE_WHEEL_ENCODERS 0` thì AMCL không theo được xe. Dùng chế độ riêng: slam_toolbox định vị,
Nav2 chạy chậm trong khung `map`:

```bash
ros2 launch amr_bringup navigation.launch.py encoders:=false
```

Cách làm và giới hạn: [Phụ lục E, A.6](phu_luc_e_chay_khong_encoder.md#a6-tự-dẫn-đường-nav2-không-encoder).

## 5. Kiểm tra cuối buổi

- [ ] Chấm LiDAR trùng tường sau khi khởi động (hoặc sau 2D Pose Estimate)
- [ ] Xe tự đi tới đích, dừng cách đích dưới 15 cm, đúng hướng
- [ ] Xe vòng qua hộp giấy đặt giữa đường
- [ ] Giải thích được: AMCL, planner, controller mỗi cái làm gì; vì sao xe không đi sát tường

**Đạt hết các mục trên là bạn đã chạy được toàn bộ dự án.**

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| Báo `[LỖI] Không tìm thấy bản đồ ...` rồi tự tắt | Chưa có bản đồ ở `~/maps/amr_map.yaml`: làm Buổi 10 và lưu bản đồ; bản đồ ở chỗ khác thì thêm `map:=/đường/dẫn/ban_do.yaml` |
| Nav2 báo chờ TF `map`, không làm gì | AMCL chưa có vị trí: bấm **2D Pose Estimate**; kiểm tra `/scan` có dữ liệu |
| Có đường xanh nhưng xe không nhúc nhích | Log Serial: `state=FAILSAFE`/`FAULT`? Kiểm tra `ros2 topic echo /cmd_vel` có lệnh không |
| Xe quay vòng, lắc lư mãi gần đích | Định vị sai: 2D Pose Estimate lại; giảm `desired_linear_vel` |
| Không có đường tới đích (`Failed to create plan`) | Đích nằm trong vùng đệm hoặc vùng xám; lối đi hẹp hơn 2 × `inflation_radius` |
| Xe không chịu đi qua cửa | Giảm `inflation_radius` (0,20 → 0,15), không thu `footprint` nhỏ hơn thân xe thật |
| Đi một lúc thì định vị trôi, chấm đỏ lệch tường | Phòng thay đổi nhiều so với lúc vẽ; vẽ lại bản đồ; kiểm tra odometry |
| Lỗi `transform ... timeout` liên tục | Wi-Fi trễ: kiểm tra `link=` trong `[STAT]`, đưa laptop lại gần |

## 7. Ghi vào sổ tay

Các tham số Nav2 đã chỉnh (nếu có) và lý do.

**Buổi sau:** [Buổi 12 — Vận hành và trình bày](buoi12_van_hanh_va_trinh_bay.md)
