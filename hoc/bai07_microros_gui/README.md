# Bài 7 — ESP32 gửi dữ liệu vào ROS 2 (micro-ROS)

## 1. Mục tiêu

ESP32 trở thành **một node ROS 2 thật**: nó phát một con số đếm lên topic `/esp32/dem`, và trên
laptop bạn đọc được bằng `ros2 topic echo`, y như node Python ở Bài 6. Bạn hiểu **micro-ROS Agent
để làm gì** và vì sao không có nó thì ESP32 "vô hình" với ROS 2.

## 2. Hiểu trước

**Vấn đề:** các node ROS 2 trên laptop nói chuyện bằng một giao thức khá nặng (DDS). ESP32 chỉ có
khoảng 320 KB RAM, không chạy nổi DDS.

**Giải pháp: micro-ROS + Agent**

```
  ESP32                                    Laptop
 ┌──────────────────┐   gói UDP gọn nhẹ   ┌────────────────────┐   DDS (ROS 2 thường)
 │ node esp32_bai7  │ ──────────────────► │  micro-ROS Agent   │ ─────────────────► /esp32/dem
 │ (micro-ROS)      │   cổng 8888 (Bài 4) │  "người phiên dịch"│                    ros2 topic echo
 └──────────────────┘                     └────────────────────┘
```

* **micro-ROS** là thư viện ROS 2 thu nhỏ chạy trên ESP32. Bạn vẫn viết publisher, subscriber như
  Bài 6, chỉ là bằng C.
* **Agent** là chương trình chạy trên laptop. Nó nhận gói UDP gọn nhẹ từ ESP32 (cổng 8888) rồi đóng
  vai "đại diện" của ESP32 trong ROS 2. Các node khác **tưởng** ESP32 là node bình thường.
* **Không chạy Agent = ESP32 không xuất hiện trong ROS 2**, dù Wi-Fi vẫn tốt.

**So sánh với Bài 6** (cùng một việc, hai ngôn ngữ):

| Python (Bài 6, laptop) | C micro-ROS (bài này, ESP32) |
|---|---|
| `rclpy.init()` | `rclc_support_init(&support, ...)`: mở phiên với Agent |
| `Node('nguoi_noi')` | `rclc_node_init_default(&node, "esp32_bai7", ...)` |
| `create_publisher(String, 'chao', 10)` | `rclc_publisher_init_default(&publisher, &node, ...Int32..., "esp32/dem")` |
| `self.loa.publish(phieu)` | `rcl_publish(&publisher, &phieu, NULL)` |
| `create_timer(1.0, ...)` | `if (millis() - lan_cuoi_gui >= 1000)` (Bài 2) |

**Phát hiện mất Agent:** UDP không báo khi bên kia biến mất (Bài 4). Vì vậy code tự **hỏi thăm**
(`rmw_uros_ping_agent`) mỗi 2 giây. Ba lần liên tiếp không trả lời thì coi như mất, và khởi động lại
để kết nối lại.

## 3. Làm

### 3.1. Có Agent trên laptop

Chọn **một** trong hai cách.

**Cách A: đã build workspace dự án** (README chính, mục 4.3). Kiểm tra:

```bash
ros2 pkg list | grep micro_ros_agent
```

Có dòng `micro_ros_agent` là dùng được.

**Cách B: dùng Docker** (khi chưa build được Agent):

```bash
sudo apt install docker.io
```

```bash
sudo usermod -aG docker $USER
```

Sau đó **đăng xuất rồi đăng nhập lại**.

### 3.2. Tạo dự án ESP32

```bash
mkdir -p ~/hoc_esp32/bai07/src ~/hoc_esp32/bai07/include && cd ~/hoc_esp32/bai07
```

```bash
cp ~/esp32-4wd-amr-ros2-humble/hoc/bai07_microros_gui/platformio.ini .
```

```bash
cp ~/esp32-4wd-amr-ros2-humble/hoc/wifi_local.h include/
```

Mở `platformio.ini` để đọc: có thêm 3 dòng micro-ROS (`board_microros_distro`,
`board_microros_transport`, `lib_deps`).

Gõ `src/main.cpp` theo [src/main.cpp](src/main.cpp). Đọc kỹ 3 phần trong `setup()`: **Wi-Fi → chờ
Agent → tạo node và publisher**.

### 3.3. Build (lần đầu rất lâu)

```bash
pio run
```

**Lần đầu mất 5–20 phút** (tuỳ tốc độ máy) và cần Internet: PlatformIO tải mã nguồn micro-ROS rồi biên dịch cả
thư viện ROS 2 thu nhỏ cho ESP32. Những lần sau chỉ vài giây. Cứ để nó chạy.

### 3.4. Chạy theo đúng thứ tự

**Terminal 1** — bật Agent trước:

Cách A:

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

Cách B:

```bash
docker run -it --rm --net=host microros/micro-ros-agent:humble udp4 --port 8888
```

`udp4 --port 8888` nghĩa là "nghe gói UDP ở cổng 8888". Nhớ mở tường lửa:
`sudo ufw allow 8888/udp`.

**Terminal 2** — nạp ESP32 và xem log:

```bash
cd ~/hoc_esp32/bai07 && pio run -t upload && pio device monitor
```

**Terminal 3** — nhìn từ phía ROS 2:

```bash
ros2 node list
```

```bash
ros2 topic echo /esp32/dem
```

## 4. Kết quả đúng

Terminal 2 (ESP32):

```
Dang vao Wi-Fi TenWiFi ...
Wi-Fi OK, IP ESP32: 192.168.1.123
Dang tim Agent tai 192.168.1.100:8888 . thay roi!
Da vao ROS 2: node /esp32_bai7, phat /esp32/dem moi giay
Phat /esp32/dem = 1
Phat /esp32/dem = 2
```

Terminal 1 (Agent) in các dòng như `create_client`, `session established`, `create_publisher` (thêm `-v6` vào cuối lệnh Agent nếu muốn xem chi tiết hơn).

Terminal 3: `ros2 node list` có **`/esp32_bai7`**. `ros2 topic echo` in `data: 1`, `data: 2`, ...

**Bạn vừa làm được điều cốt lõi của robot:** dữ liệu từ ESP32 xuất hiện trong ROS 2. Từ đây, ESP32
gửi `/odom` cũng y như vậy, chỉ là phiếu `Odometry` nhiều ô hơn.

## 5. Nếu sai

| Hiện tượng | Nguyên nhân / cách sửa |
|---|---|
| ESP32 in `Dang tim Agent ......` mãi | Agent chưa chạy; sai `LAPTOP_IP`; tường lửa chặn 8888 (Bài 4, mục 5) |
| Agent chạy nhưng `ros2 node list` không có `/esp32_bai7` | Đợi vài giây; `ROS_DOMAIN_ID` của terminal 3 phải là 0 (`printenv ROS_DOMAIN_ID` không in gì cũng được) |
| `pio run` báo lỗi khi tải micro-ROS (`git`, `network`) | Kiểm tra Internet; xoá `.pio` rồi build lại: `rm -rf .pio && pio run` |
| `LOI khi mo phien voi Agent` rồi khởi động lại liên tục | Agent khác bản ROS (phải là `humble`) |
| Docker báo `permission denied` | Chưa đăng xuất/đăng nhập lại sau `usermod -aG docker` |

## 6. Tự thử

1. Đang chạy, tắt Agent (`Ctrl+C` ở terminal 1). Sau bao lâu ESP32 phản ứng? Bật lại Agent thì sao?
2. Đổi tên topic thành `esp32/nhiet_do` và gửi `temperatureRead()` (nhiệt độ chip, °C, kiểu `float`).
   Cần đổi loại phiếu thành gì?
3. `ros2 topic hz /esp32/dem` báo bao nhiêu? Sửa để gửi 10 lần mỗi giây.

<details>
<summary>Gợi ý đáp án</summary>

1. Khoảng 4–6 giây: 3 lần hỏi thăm (mỗi 2 giây) không có trả lời, ESP32 in `Mat Agent` và khởi động
   lại, rồi đứng chờ Agent ở bước 2. Bật Agent lên là tự vào lại ROS 2. Dự án robot làm giống vậy
   nhưng kỹ hơn: phát hiện trong 1,5 giây và **ngắt motor** trước khi kết nối lại (FAILSAFE).
2. Dùng `std_msgs/msg/float32.h`, kiểu `std_msgs__msg__Float32`, và
   `ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32)`; gán `phieu.data = temperatureRead();`.
3. Khoảng 1 Hz. Đổi `>= 1000` thành `>= 100`.
</details>

## 7. Liên hệ dự án

* `firmware_esp32/src/microros_task.cpp` là **phiên bản đầy đủ** của bài này: cùng `rclc_support_init`,
  `rclc_node_init_default` (node `esp32_base`), nhưng tạo nhiều publisher (`/odom`, `/joint_states`,
  `/tf`), tự bật Wi-Fi rồi khai báo địa chỉ Agent cho transport Wi-Fi của thư viện (thay vì gọi
  `set_microros_wifi_transports`), **bọc hàm đọc UDP** để mọi gói nhận được từ Agent đều tính là
  "nhịp tim", và có máy trạng thái kết nối lại mà **không cần khởi động lại** ESP32. Đọc giải thích
  từng phần ở [Phụ lục C](../../buoi/phu_luc_c_doc_hieu_ma_nguon.md#srcmicroros_taskcpp--kết-nối-ros-2).
* `ros2 launch amr_bringup bringup.launch.py` tự chạy Agent giúp bạn: đó là lệnh của terminal 1 bài
  này, được gói vào launch file.
