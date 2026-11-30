# Bài 10 — Tự viết URDF và xem trên RViz

## 1. Mục tiêu

Tự viết một file **URDF** mô tả chiếc xe (thân + 2 bánh + bánh mắt trâu), rồi hiển thị nó trên
RViz **bằng tay**, từng bước. Bạn hiểu **link**, **joint**, **TF** và vì sao bánh 3D quay được
theo `/joint_states`.

## 2. Hiểu trước

**URDF** (Unified Robot Description Format) là file XML mô tả robot gồm **những bộ phận nào** và
**nối với nhau ra sao**.

| Khái niệm | Nghĩa | Trong file |
|---|---|---|
| **Link** | Một bộ phận cứng: thân xe, một bánh xe | `<link name="...">` + `<visual>` (hình để vẽ) |
| **Joint** | Mối nối giữa 2 link: cha (`parent`) và con (`child`) | `<joint name="..." type="...">` |
| `fixed` | Gắn cứng, không cử động | bánh mắt trâu |
| `continuous` | Quay tròn mãi không giới hạn | bánh xe |
| `origin xyz` | Con nằm ở đâu so với cha (mét) | bánh trái ở `0 0.09 0`: bên trái 9 cm |
| `origin rpy` | Xoay bao nhiêu (radian) quanh X, Y, Z | `1.5708 0 0` = xoay 90° quanh X |
| `axis` | Trục quay của joint | `0 1 0` = quay quanh trục Y |

**Trục toạ độ ROS:** **X** đỏ = phía trước, **Y** xanh lá = bên trái, **Z** xanh dương = lên trên.

**Chuỗi hoạt động khi hiển thị:**

```
 xe_don_gian.urdf ──► robot_state_publisher ──► /tf (vị trí từng link) ──► RViz vẽ xe
                              ▲
 /joint_states (góc mỗi bánh) ┘   ← thanh trượt (bài này)  hoặc  ESP32 (robot thật)
```

* **robot_state_publisher** đọc URDF và `/joint_states`, rồi tính ra vị trí từng link, phát lên
  **TF**.
* **TF** là "cây toạ độ": mỗi link nằm ở đâu, xoay thế nào so với link cha.
* Joint `continuous` **cần biết góc** mới vẽ được, nên phải có người phát `/joint_states`. Bài này
  dùng thanh trượt; robot thật dùng ESP32 đọc encoder (Bài 9).

## 3. Làm

### 3.1. Đọc và gõ lại URDF

```bash
mkdir -p ~/hoc_ros2/bai10 && cd ~/hoc_ros2/bai10
```

Gõ `xe_don_gian.urdf` theo [xe_don_gian.urdf](xe_don_gian.urdf). Gõ **từng link một**, đọc chú
thích. Để ý: bánh trái và bánh phải giống hệt nhau, chỉ khác **dấu của Y** trong `origin`.

### 3.2. Kiểm tra cú pháp

```bash
sudo apt install liburdfdom-tools
```

```bash
check_urdf xe_don_gian.urdf
```

Kết quả đúng là in ra cây:

```
robot name is: xe_don_gian
---------- Successfully Parsed XML ---------------
root Link: base_link has 3 child(ren)
    child(1):  caster_link
    child(2):  left_wheel_link
    child(3):  right_wheel_link
```

(Các link con được xếp theo thứ tự chữ cái, không theo thứ tự trong file.)

### 3.3. Chạy 3 node bằng tay

**Terminal 1** — robot_state_publisher, đọc file URDF (chạy trong thư mục chứa file):

```bash
cd ~/hoc_ros2/bai10 && ros2 run robot_state_publisher robot_state_publisher xe_don_gian.urdf
```

Kết quả đúng là các dòng `got segment base_link`, `got segment left_wheel_link`, ... (mỗi link một
dòng). Dòng cảnh báo `No robot_description parameter, but command-line argument available ...` là
**bình thường**: ROS 2 Humble vẫn nhận tên file theo cách cũ này, chỉ nhắc rằng cách chính thức là
đưa URDF vào tham số `robot_description`, việc mà launch file của dự án làm giúp bạn.

**Terminal 2** — thanh trượt giả lập góc bánh (phát `/joint_states`):

```bash
ros2 run joint_state_publisher_gui joint_state_publisher_gui
```

**Terminal 3** — RViz:

```bash
rviz2
```

### 3.4. Cấu hình RViz bằng tay

RViz mở ra trống trơn. Làm lần lượt:

1. Bảng **Displays** bên trái, mục **Global Options → Fixed Frame**: gõ `base_link`. Đây là khung
   toạ độ "đứng yên" mà mọi thứ được vẽ theo.
2. Bấm **Add** (góc dưới trái), chọn **RobotModel**, rồi **OK**.
3. Mở mục **RobotModel** vừa thêm, dòng **Description Topic**: chọn `/robot_description`. Xe hiện ra.
4. Bấm **Add** lần nữa, chọn **TF**, **OK**. Hiện các trục đỏ–xanh lá–xanh dương ở gốc mỗi link.
5. Kéo thanh trượt `left_wheel_joint` trong cửa sổ thanh trượt.

Muốn lần sau không phải làm lại: **File → Save Config As** → `xe.rviz`; lần sau chạy
`rviz2 -d xe.rviz`.

## 4. Kết quả đúng

* Xe xanh dương, 2 bánh đen hai bên, bánh mắt trâu bạc phía trước (phía trục X đỏ).
* Đáy bánh xe và đáy bánh mắt trâu **cùng một mặt phẳng** (cùng chạm đất).
* Lưới của RViz nằm ngang **tâm trục bánh**, không phải mặt đất, vì Fixed Frame là `base_link` và
  gốc của `base_link` ở tâm trục. Nửa dưới bánh nằm dưới lưới là **bình thường**. Dự án thêm link
  `base_footprint` đặt trên mặt đất để xe "đứng" đúng trên lưới.
* Kéo thanh trượt: trục TF của bánh trái **xoay** theo (bánh tròn nên nhìn hình khó thấy quay, phải
  nhìn trục TF).

Trong terminal thứ 4, xem TF bằng số:

```bash
ros2 run tf2_ros tf2_echo base_link left_wheel_link
```

In ra `Translation: [0.000, 0.090, 0.000]`, tức bánh trái nằm bên trái 9 cm. Kéo thanh trượt thì
phần `Rotation` thay đổi.

## 5. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| Terminal 1 báo `Couldn't parse parameter override rule` | Bạn đã thử `-p robot_description:="$(cat ...)"`: ROS đọc giá trị đó như YAML, và dấu `: ` trong chú thích của URDF làm hỏng. Dùng cách truyền tên file ở bước 3.3 |
| `check_urdf` báo lỗi XML | Thiếu thẻ đóng (`</link>`), thiếu `/` ở thẻ tự đóng (`<box .../>`), sai dấu ngoặc kép |
| RViz: RobotModel đỏ, `No transform from [left_wheel_link]` | Chưa chạy thanh trượt (terminal 2): joint `continuous` cần `/joint_states` |
| RViz: `Fixed Frame [map] does not exist` | Chưa đổi Fixed Frame thành `base_link` |
| Không thấy xe | Description Topic chưa chọn `/robot_description`; terminal 1 đã tắt |
| Bánh nằm ngang như cái đĩa | Thiếu `rpy="1.5708 0 0"` trong `<visual>` của bánh |

## 6. Tự thử

Sửa file, rồi **tắt terminal 1 (`Ctrl+C`) và chạy lại** để nạp URDF mới (RViz tự cập nhật).

1. Đổi bánh xe to gấp đôi (`radius="0.065"`). Xe trông sai chỗ nào? Phải sửa thêm những số nào để
   bánh mắt trâu vẫn chạm đất?
2. Thêm một **LiDAR**: link `laser_frame` hình trụ đỏ bán kính 3 cm, cao 2,5 cm, gắn `fixed` trên
   nóc xe, phía trước trục bánh 6 cm, mặt quét cao 14 cm so với **mặt đất**.
3. Đổi joint bánh trái từ `continuous` sang `fixed`. Thanh trượt `left_wheel_joint` còn không?

<details>
<summary>Gợi ý đáp án</summary>

1. Thân xe "chìm" vào bánh và bánh mắt trâu lơ lửng: `base_link` nằm ở tâm trục bánh, nên bánh to
   thì mặt đất thấp xuống. Phải sửa `z` của bánh mắt trâu thành `-(0.065 - 0.0125) = -0.0525`, và
   cân nhắc nâng thân xe. Nhiều số phụ thuộc một số khác: đó là lý do dự án dùng **xacro** (URDF có
   biến và phép tính, ví dụ `${wheel_radius - caster_radius}`).
2. ```xml
   <link name="laser_frame">
     <visual>
       <geometry><cylinder radius="0.03" length="0.025"/></geometry>
       <material name="do"/>   <!-- nhớ khai báo: <material name="do"><color rgba="0.85 0.1 0.1 1"/></material> -->
     </visual>
   </link>
   <joint name="laser_joint" type="fixed">
     <parent link="base_link"/>
     <child link="laser_frame"/>
     <!-- base_link cao 0.0325 m so với đất -> 0.14 - 0.0325 = 0.1075 -->
     <origin xyz="0.06 0 0.1075" rpy="0 0 0"/>
   </joint>
   ```
3. Không còn: joint `fixed` không cử động nên không cần góc. Thanh trượt chỉ hiện cho joint cử động
   được.
</details>

## 7. Liên hệ dự án

* `ros2_ws/src/amr_description/urdf/amr_3wd.urdf.xacro`: URDF đầy đủ của robot, viết bằng
  **xacro**. Bạn sẽ thấy đúng các link của bài này (`base_link`, `left_wheel_link`,
  `right_wheel_link`, `caster_wheel_link`, `laser_frame`) cùng tên joint `left_wheel_joint`,
  `right_wheel_joint`. **Tên joint phải trùng tên ESP32 gửi trong `/joint_states`** thì bánh 3D mới
  quay theo bánh thật.
* Dự án có thêm `base_footprint` (điểm trên mặt đất), các phần `<collision>` (hình va chạm) và
  `<inertial>` (khối lượng), vì Nav2 và mô phỏng cần.
* `ros2 launch amr_description display.launch.py preview:=true` làm **đúng 3 terminal** của bài này
  (robot_state_publisher, thanh trượt, RViz) trong một lệnh.
* Vẽ hình đẹp bằng FreeCAD thay cho hộp và trụ: [ros2_ws/docs/FREECAD_URDF.md](../../ros2_ws/docs/FREECAD_URDF.md).
