# Buổi 07 — Mô hình 3D của xe (URDF) và kích thước thật

## 1. Mục tiêu

* Hiểu file mô hình `amr_3wd.urdf.xacro`: nó mô tả gì, và **những con số nào quyết định robot chạy
  đúng hay sai**.
* Đo kích thước xe thật, so với số trong code, sửa nếu khác.
* (Tuỳ chọn) Vẽ xe bằng FreeCAD để RViz hiện đúng hình xe của bạn.

## 2. Chuẩn bị

* Xong Buổi 06 (xe lái được).
* Thước kẹp hoặc thước thẳng.

## 3. Hiểu dự án

### 3.1. URDF dùng để làm gì

URDF (file `ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro`) không chỉ để "vẽ cho đẹp".
Ba hệ thống phụ thuộc vào nó:

| Ai dùng | Dùng con số nào | Sai thì sao |
|---|---|---|
| **robot_state_publisher** | vị trí từng bộ phận | RViz vẽ sai chỗ |
| **slam_toolbox**, **Nav2** | vị trí `laser_frame` so với `base_link` | LiDAR đặt sai chỗ trong tính toán → bản đồ méo, tường "trượt" khi xe quay |
| **firmware** (phải khớp tay) | `wheel_radius`, `wheel_separation` | Odometry sai → xe tưởng đã đi 1 m nhưng thật ra 0,9 m |

### 3.2. Xacro: URDF có biến

File có đuôi `.xacro` vì dùng **xacro**: URDF có biến và phép tính. Thay vì gõ `0.055` ở 5 chỗ, file
khai báo một lần:

```xml
<xacro:arg name="wheel_radius" default="0.055"/>
```

rồi dùng `${wheel_radius}` ở mọi nơi, kể cả phép tính như `${caster_radius - wheel_radius}`. Đổi một
số, mọi chỗ liên quan tự đổi theo.

Các **tham số chính** nằm ở đầu file:

| Tham số | Mặc định | Nghĩa | Phải khớp với |
|---|---|---|---|
| `wheel_radius` | 0.055 | bán kính bánh chủ động (m) | `WHEEL_RADIUS_M` trong `robot_config.h` |
| `wheel_separation` | 0.200 | khoảng cách **tâm** 2 bánh (m) | `WHEEL_SEPARATION_M` |
| `lidar_height` | 0.1475 | độ cao **tia laser** so với sàn (m) | xe thật |
| `lidar_x` | 0.128 | LiDAR nằm trước trục bánh bao nhiêu (m) | xe thật |
| `lidar_yaw` | 0.0 | góc xoay khi lắp LiDAR (rad) | để 0; firmware bù góc (Buổi 09) |
| `use_meshes` | false | dùng hình STL từ FreeCAD | – |

Phía dưới là các `property` cho thân xe (`chassis_length`, `chassis_width`...) và bánh mắt trâu
(`caster_x`...). Các số này chỉ ảnh hưởng hình vẽ và khối lượng, không ảnh hưởng odometry.

### 3.3. Các link chính

```
base_footprint    điểm trên mặt đất dưới tâm trục bánh. Nav2 và SLAM coi đây là "vị trí xe"
└── base_link     tâm trục 2 bánh chủ động = tâm quay khi xe xoay tại chỗ
    ├── left_wheel_link / right_wheel_link   (continuous: quay theo /joint_states)
    ├── caster_wheel_link                    (fixed: bánh mắt trâu, 0,18 m phía trước)
    ├── chassis_frame_link                   (fixed: cột đồng + motor, chỉ để vẽ)
    └── laser_frame                          (fixed: tâm mặt phẳng quét LiDAR)
```

Muốn hiểu URDF từ con số 0: [hoc/bai10](../hoc/bai10_urdf/) (tự viết một URDF 3 link).

### 3.4. Một con số trong Nav2 cũng phụ thuộc kích thước xe

`ros2_ws/src/amr_bringup/config/nav2_params.yaml` có dòng `footprint` (xuất hiện **2 lần**: local
và global costmap):

```yaml
footprint: "[[0.245, 0.12], [0.245, -0.12], [-0.065, -0.12], [-0.065, 0.12]]"
```

Đây là 4 góc (mét) của một **hình chữ nhật** quanh `base_link` (tâm trục 2 bánh, +x về phía bánh mắt
trâu). Nav2 coi xe là hình chữ nhật này và không cho nó chạm vật cản. Hình phải phủ **thân xe và 2
bánh**, rộng thêm 1–2 cm: phía trước tới mép thân (0,232 m), phía sau tới mép bánh (0,055 m), hai bên
tới mép ngoài bánh (0,1075 m).

Nếu bạn sửa kích thước thân xe trong xacro (`chassis_length`, `chassis_width`, `chassis_x_offset`)
mà quên nới `footprint`, test `test_footprint_covers_robot_body` sẽ báo lỗi để nhắc.

### 3.5. Khi trình bày, bị hỏi "URDF viết thế nào?"

Trả lời theo 4 ý:

1. **Đo xe thật** bằng thước: bánh Ø110, tâm 2 bánh cách 200 mm, tầng 1 cao 75 mm, tầng 2 cao 130 mm,
   LiDAR nhô 30 mm, bánh mắt trâu 180 mm trước trục.
2. **Chọn gốc** `base_link` ở tâm trục 2 bánh (tâm quay của xe vi sai), `base_footprint` ngay dưới
   trên mặt sàn. Trục X hướng về mũi xe, Y sang trái, Z lên (quy ước ROS REP-103).
3. **Viết bằng xacro**: khai báo số đo một lần làm biến, mỗi bộ phận là một `link` (hình hộp, trụ,
   cầu), nối bằng `joint`: bánh là `continuous` (quay theo `/joint_states` từ ESP32), còn LiDAR, bánh
   mắt trâu là `fixed`.
4. **Kiểm tra**: xem trên RViz, và có test tự động so `wheel_radius`, `wheel_separation` trong URDF với
   firmware, để hai bên không bao giờ lệch nhau.

## 4. Làm

### 4.1. Xem mô hình hiện tại

```bash
ros2 launch amr_description display.launch.py preview:=true
```

Lệnh này mở **2 cửa sổ**:

* **RViz**: hiển thị xe 3D.
* **Joint State Publisher** (cửa sổ nhỏ, hay bị RViz che, tìm trên thanh tác vụ): 2 thanh trượt
  `left_wheel_joint`, `right_wheel_joint`. Kéo thanh trượt = giả vờ bánh quay một góc. Đây không phải
  rqt; nó do `preview:=true` bật lên, vì chưa có ESP32 gửi góc bánh thật.

Mô hình xe nằm ở `ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro` (file **xacro**: URDF có thêm
biến và phép tính). Muốn xem URDF thuần mà xacro sinh ra:

```bash
xacro ~/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro > /tmp/amr.urdf
```

Xoay góc nhìn: giữ chuột trái và kéo; lăn chuột để zoom. Trong bảng *Displays*, tích **TF** để thấy
trục các link: **đỏ = X = phía trước**, xanh lá = Y = bên trái, xanh dương = Z = lên.

### 4.2. Đo xe thật

| Đo | Cách đo | Ghi vào sổ tay |
|---|---|---|
| **Bán kính bánh** | Đo **đường kính** bánh (có lốp), chia 2 | xe dự án: 110 mm → 55 mm |
| **Khoảng cách 2 bánh** | Đo từ **giữa mặt lốp** bánh trái tới **giữa mặt lốp** bánh phải. Mẹo: đo mép ngoài–mép ngoài và mép trong–mép trong, rồi lấy trung bình | xe dự án: 200 mm |
| **Độ cao tia LiDAR** | Từ sàn tới **giữa phần đầu quay** của LiDAR (nơi phát tia) | xe dự án: ~147 mm |
| **LiDAR cách trục bánh** | Theo chiều dọc xe, từ trục bánh tới tâm LiDAR (về phía trước là dương) | ví dụ 60 mm |
| **Điểm xa nhất của thân** | Từ tâm trục bánh tới góc thân xe xa nhất | để kiểm tra `footprint` |

Số đo khớp xe dự án (bảng Buổi 02, 3.1) thì **bỏ qua mục 4.3**: code đã đúng sẵn.

### 4.3. Cập nhật mô hình

Trong VS Code: **File → Open Folder…** → `~/esp32-4wd-amr-ros2-humble` (thư mục gốc, để thấy cả
`ros2_ws` lẫn `firmware_esp32`). Explorer → `ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro`.

Sửa các `default="..."` của `wheel_radius`, `wheel_separation`, `lidar_height`, `lidar_x` (đơn vị
**mét**: 55 mm → `0.055`). **Ctrl+S**.

**Ngay sau đó** sửa `firmware_esp32/include/robot_config.h` cho cùng giá trị:

```c
#define WHEEL_RADIUS_M          0.055f
#define WHEEL_SEPARATION_M      0.200f
```

Nếu `footprint` cần đổi, sửa **cả 2 dòng** trong `nav2_params.yaml`.

Kiểm tra lại: xem mô hình (4.1) và chạy test để chắc hai bên khớp nhau:

```bash
cd ~/esp32-4wd-amr-ros2-humble/ros2_ws && colcon test --packages-select amr_description amr_bringup && colcon test-result
```

Test `test_matches_firmware` sẽ **báo lỗi** nếu URDF và `robot_config.h` lệch nhau. Đây là cố ý, để
bạn không quên sửa một bên.

Nạp lại firmware để ESP32 dùng số mới: mở lại thư mục `firmware_esp32` → **→ Upload**.

### 4.4. (Tuỳ chọn) Vẽ xe bằng FreeCAD

Làm theo [ros2_ws/docs/FREECAD_URDF.md](../ros2_ws/docs/FREECAD_URDF.md): vẽ 3 file STL (thân, bánh,
LiDAR), chép vào `meshes/`, kiểm tra bằng `stl_tool.py`, rồi xem:

```bash
ros2 launch amr_description display.launch.py preview:=true use_meshes:=true
```

Hình vẽ chỉ đổi phần **hiển thị**. Các con số ở mục 4.3 vẫn là thứ quyết định robot chạy đúng.

## 5. Kiểm tra cuối buổi

- [ ] Kích thước thật (hoặc dự kiến) đã ghi vào sổ tay
- [ ] `wheel_radius`, `wheel_separation` giống nhau ở xacro và `robot_config.h`
- [ ] `colcon test-result` không có lỗi
- [ ] Xem mô hình: bánh và bánh mắt trâu cùng chạm lưới; LiDAR đúng độ cao
- [ ] Giải thích được vì sao `wheel_radius` sai thì odometry sai

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| `display.launch.py` báo lỗi xacro | Sai cú pháp khi sửa: thiếu ngoặc kép, gõ dấu phẩy thay dấu chấm (`0,055`) |
| Xacro báo `ERROR_lidar_height_phai_cao_hon_noc_xe` | `lidar_height` thấp hơn nóc thân xe: kiểm tra lại số đo, đơn vị mét |
| `test_matches_firmware` lỗi | Hai file lệch nhau: sửa cho giống |

## 7. Ghi vào sổ tay

Bán kính bánh, khoảng cách 2 bánh, độ cao LiDAR, khoảng cách LiDAR tới trục bánh.

**Buổi sau:** [Buổi 08 — Hiệu chỉnh odometry](buoi08_hieu_chinh_odometry.md)
