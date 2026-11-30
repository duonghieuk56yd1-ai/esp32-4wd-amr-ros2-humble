# Bài 6 — Tự viết node ROS 2 (Python)

## 1. Mục tiêu

Tự viết **hai node**: một node phát tin, một node nghe tin. Bạn hiểu ba thứ có trong **mọi** node
ROS 2: **publisher**, **subscriber/callback** và **timer**.

## 2. Hiểu trước

Bài 5 bạn dùng node có sẵn. Bài này bạn tự viết node. Mọi node ROS 2 đều có cùng bộ khung:

```python
rclpy.init()           # 1. khởi động ROS 2
node = MotNode()       # 2. tạo node: trong đó đăng ký publisher / subscriber / timer
rclpy.spin(node)       # 3. "quay": chờ sự kiện và gọi đúng hàm xử lý, mãi mãi
```

Ba "đồ nghề" của một node:

| Đồ nghề | Tạo bằng | Dùng để |
|---|---|---|
| **Publisher** (cái loa) | `create_publisher(Loại, 'topic', 10)` | phát phiếu lên topic: `.publish(phieu)` |
| **Subscriber** (cái radio) | `create_subscription(Loại, 'topic', ham, 10)` | khi có phiếu mới, ROS **tự gọi** `ham(phieu)` |
| **Timer** (đồng hồ hẹn giờ) | `create_timer(giây, ham)` | ROS tự gọi `ham()` đều đặn, giống `millis()` ở Bài 2 |

**Callback** là hàm bạn viết nhưng **ROS gọi giúp**: khi có tin tới, hoặc khi đến giờ. Vì vậy
không có `rclpy.spin()` thì callback không bao giờ chạy.

Số `10` là **độ sâu hàng đợi**: giữ tối đa 10 phiếu chưa kịp xử lý.

## 3. Làm

### 3.1. Đọc và gõ lại code

Tạo thư mục:

```bash
mkdir -p ~/hoc_ros2/bai06 && cd ~/hoc_ros2/bai06
```

Gõ tay 2 file `noi.py` và `nghe.py` theo [noi.py](noi.py) và [nghe.py](nghe.py), đọc kỹ chú thích.
So sánh hai file: chỗ nào giống, chỗ nào khác?

### 3.2. Chạy

**Terminal 1**:

```bash
cd ~/hoc_ros2/bai06 && python3 noi.py
```

**Terminal 2**:

```bash
cd ~/hoc_ros2/bai06 && python3 nghe.py
```

**Terminal 3**, kiểm tra bằng các lệnh của Bài 5:

```bash
ros2 node list
```

```bash
ros2 topic info /chao
```

```bash
ros2 topic echo /chao
```

## 4. Kết quả đúng

Terminal 1:

```
[INFO] [1732950000.123] [nguoi_noi]: Da phat: "Xin chao lan thu 1"
[INFO] [1732950001.123] [nguoi_noi]: Da phat: "Xin chao lan thu 2"
```

Terminal 2:

```
[INFO] [1732950000.124] [nguoi_nghe]: Nghe duoc: "Xin chao lan thu 1"
```

`ros2 node list` có `/nguoi_noi` và `/nguoi_nghe`. `ros2 topic info /chao` báo
`Publisher count: 1`, `Subscription count: 1`.

## 5. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| `ModuleNotFoundError: No module named 'rclpy'` | Terminal chưa nạp ROS: `source /opt/ros/humble/setup.bash` |
| Người nghe không in gì | Tên topic hai bên phải **giống hệt** (`chao`); loại phiếu phải giống nhau (`String`) |
| `IndentationError` | Python phân biệt khoảng trắng đầu dòng: thụt lề bằng 4 dấu cách, đều nhau |

## 6. Tự thử

1. Tắt người nói (`Ctrl+C` ở terminal 1), rồi bật lại. Người nghe có cần khởi động lại không?
2. Mở thêm một người nghe nữa ở terminal 4. Cả hai có cùng nhận được không? `ros2 topic info /chao`
   báo gì?
3. Viết node lái rùa turtlesim **chạy vòng tròn mãi mãi**, dùng phiếu `Twist` (Bài 5) phát 10 lần
   mỗi giây. Gợi ý: kết hợp `create_timer` của `noi.py` với `Twist` của Bài 5.

<details>
<summary>Gợi ý đáp án</summary>

1. Không cần: người nghe cứ chờ, người nói bật lại là nghe tiếp. Các node **độc lập** nhau. Robot
   cũng vậy: tắt RViz không làm ESP32 dừng.
2. Cả hai đều nhận; `Subscription count: 2`. Một topic có thể có nhiều người nghe: trên robot,
   `/odom` được cả RViz, SLAM lẫn Nav2 cùng nghe.
3. Xem [ve_tron.py](ve_tron.py). Chạy `ros2 run turtlesim turtlesim_node` trước, rồi
   `python3 ve_tron.py`.
</details>

## 7. Liên hệ dự án

* `ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py` là một node Python thật trong dự
  án. Mở ra, tìm `create_publisher(LaserScan, ...)` (phát `/scan`) và `create_timer(...)` (kiểm tra
  sức khoẻ kết nối định kỳ). Đó là đúng ba đồ nghề của bài này.
* `ros2_ws/src/amr_bringup/scripts/calibrate_odom.py`: node nghe `/odom` bằng
  `create_subscription(Odometry, 'odom', on_odom, 10)`, giống hệt `nghe.py`.
* Trên ESP32, Bài 7 và Bài 8 viết **đúng những thứ này bằng C**: publisher, subscriber, callback.
