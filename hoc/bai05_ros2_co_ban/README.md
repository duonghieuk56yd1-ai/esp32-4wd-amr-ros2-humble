# Bài 5 — ROS 2 cơ bản: node, topic, message

## 1. Mục tiêu

Hiểu ba khái niệm nền tảng của ROS 2: **node**, **topic**, **message**. Bạn sẽ dùng chú rùa mô phỏng
(turtlesim) và các lệnh `ros2` để "nhìn vào bên trong". Bài này không cần ESP32.

## 2. Hiểu trước

**ROS 2 không phải một chương trình**, mà là cách để **nhiều chương trình nhỏ nói chuyện với nhau**.

| Khái niệm | Hiểu như | Ví dụ trong robot |
|---|---|---|
| **Node** | Một người làm một việc | ESP32 (điều khiển bánh), RViz (vẽ 3D), Nav2 (tìm đường) |
| **Topic** | Một kênh radio có tên | `/cmd_vel` (lệnh lái), `/odom` (vị trí), `/scan` (LiDAR) |
| **Message** | Mẫu "phiếu" cố định gửi trên kênh | `/cmd_vel` luôn dùng phiếu `Twist`: vận tốc tới + vận tốc quay |
| **Publish** | Phát lên kênh | Bàn phím phát lệnh lái lên `/cmd_vel` |
| **Subscribe** | Bật radio nghe kênh | ESP32 nghe `/cmd_vel` |

```
  [teleop: bàn phím] ──publish──► /cmd_vel ──subscribe──► [rùa / robot]
                                    (Twist)
  [rùa / robot]      ──publish──► /pose hoặc /odom ──subscribe──► [ai cần biết vị trí]
```

Điểm hay: **người phát không cần biết ai đang nghe**. Thay bàn phím bằng Nav2 thì robot vẫn chạy,
vì Nav2 cũng phát đúng loại phiếu `Twist` lên đúng kênh `/cmd_vel`.

## 3. Làm

Bài này dùng **4 terminal**. Mỗi terminal mới phải có môi trường ROS: nếu `printenv ROS_DISTRO`
không in `humble`, chạy `source /opt/ros/humble/setup.bash`.

### 3.1. Chạy hai node

**Terminal 1** — node rùa (cửa sổ xanh có con rùa):

```bash
ros2 run turtlesim turtlesim_node
```

**Terminal 2** — node bàn phím:

```bash
ros2 run turtlesim turtle_teleop_key
```

Bấm chuột vào terminal 2, dùng **phím mũi tên** để lái rùa. Phím `q` để thoát.

`ros2 run <gói> <chương trình>`: chạy một node có sẵn trong một gói ROS.

### 3.2. Nhìn vào bên trong (terminal 3)

**Có những node nào đang chạy?**

```bash
ros2 node list
```

Thấy `/turtlesim` và `/teleop_turtle`.

**Có những kênh nào?**

```bash
ros2 topic list
```

Thấy `/turtle1/cmd_vel`, `/turtle1/pose`, ...

**Ai phát, ai nghe kênh lệnh lái? Dùng loại phiếu gì?**

```bash
ros2 topic info /turtle1/cmd_vel
```

Kết quả: `Type: geometry_msgs/msg/Twist`, `Publisher count: 1` (bàn phím),
`Subscription count: 1` (rùa).

**Phiếu `Twist` gồm những ô nào?**

```bash
ros2 interface show geometry_msgs/msg/Twist
```

Kết quả:

```
Vector3  linear      ← vận tốc thẳng: x (tới/lùi, m/s), y, z
Vector3  angular     ← vận tốc quay: x, y, z (quanh trục đứng, rad/s)
```

Robot chạy trên sàn chỉ dùng **`linear.x`** (tới/lùi) và **`angular.z`** (xoay trái/phải).

**Nghe lén kênh lệnh lái** (rồi qua terminal 2 bấm phím mũi tên):

```bash
ros2 topic echo /turtle1/cmd_vel
```

Mỗi lần bấm phím hiện ra một phiếu, ví dụ `linear: x: 2.0 ... angular: z: 0.0`. Dừng bằng `Ctrl+C`.

**Rùa báo vị trí bao nhiêu lần mỗi giây?**

```bash
ros2 topic hz /turtle1/pose
```

Khoảng 62 Hz. Dừng bằng `Ctrl+C`.

### 3.3. Tự phát lệnh, không cần bàn phím

Ở **terminal 3**, phát **một lần** một phiếu "đi tới 2 m/s và quay 1,8 rad/s":

```bash
ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 1.8}}"
```

Rùa chạy một đường cong ngắn. Bây giờ phát **liên tục 1 lần/giây** (`-r 1`):

```bash
ros2 topic pub -r 1 /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 1.8}}"
```

Rùa chạy vòng tròn. Dừng bằng `Ctrl+C`.

### 3.4. Xem sơ đồ toàn hệ thống

**Terminal 4**:

```bash
rqt_graph
```

Cửa sổ vẽ các **node (hình bầu dục)** nối với nhau bằng **topic (mũi tên)**. Nếu thiếu, bấm nút
làm mới (biểu tượng mũi tên tròn) ở góc trái trên.

## 4. Kết quả đúng

* Lái được rùa bằng bàn phím và bằng lệnh `ros2 topic pub`.
* Trả lời được: kênh lệnh lái tên gì, dùng loại phiếu gì, ai phát, ai nghe.
* `rqt_graph` hiện `/teleop_turtle → /turtle1/cmd_vel → /turtlesim`.

## 5. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| `ros2: command not found` | `source /opt/ros/humble/setup.bash` (thêm vào `~/.bashrc` để khỏi gõ lại) |
| `Package 'turtlesim' not found` | `sudo apt install ros-humble-turtlesim` |
| Bấm phím mà rùa không đi | Phải bấm chuột vào **terminal 2** (teleop) trước khi bấm phím, không phải cửa sổ rùa |
| `ros2 topic pub` báo lỗi cú pháp | Giữ đúng dấu ngoặc kép bao ngoài, dấu `:` và **dấu cách sau dấu `:`** |
| `ros2 node list` trống dù node đang chạy | Hai terminal khác `ROS_DOMAIN_ID`: kiểm tra `printenv ROS_DOMAIN_ID` ở cả hai |

## 6. Tự thử

1. Lệnh `ros2 topic pub` nào làm rùa **quay tại chỗ**? Lệnh nào làm rùa **đi lùi**?
2. Đang chạy `ros2 topic pub -r 1 ...`, mở thêm `turtle_teleop_key` và lái. Chuyện gì xảy ra khi
   có **hai người** cùng phát lên một kênh?
3. Xem một phiếu vị trí: `ros2 topic echo /turtle1/pose --once`. Các ô `x`, `y`, `theta` nghĩa là gì?

<details>
<summary>Gợi ý đáp án</summary>

1. Quay tại chỗ: `"{linear: {x: 0.0}, angular: {z: 1.5}}"`. Đi lùi: `"{linear: {x: -1.0}}"`.
2. Rùa nhận **cả hai**, lệnh nào tới sau thì làm theo lệnh đó, nên rùa đi giật cục. ROS không ngăn
   chuyện này. Trên robot thật, chỉ nên có **một** nguồn lệnh `/cmd_vel` tại một thời điểm (hoặc bàn
   phím, hoặc Nav2).
3. `x`, `y`: vị trí rùa (đơn vị mô phỏng), `theta`: hướng mũi rùa (radian, 0 = hướng sang phải).
   Robot thật có phiếu tương tự là `/odom`, do ESP32 tự tính từ encoder.
</details>

## 7. Liên hệ dự án

Robot dùng **đúng** cách này, chỉ thay rùa bằng ESP32:

| Turtlesim | Robot thật |
|---|---|
| `/turtle1/cmd_vel` (Twist) | `/cmd_vel` (Twist): bàn phím hoặc Nav2 → ESP32 |
| `/turtle1/pose` | `/odom`: ESP32 → laptop |
| `turtle_teleop_key` | `teleop_twist_keyboard` |
| node `/turtlesim` | node `/esp32_base` (chạy trên ESP32, Bài 7) |

Các lệnh `ros2 topic list / echo / hz / info` là **công cụ dò lỗi chính** khi chạy robot: tài liệu
[giai đoạn 1](../../docs/GIAI_DOAN_1_ESP32_LAPTOP.md) Bước 6 dùng lại y nguyên.
