# Phụ lục D — Từ điển thuật ngữ

Mỗi thuật ngữ: nghĩa ngắn gọn, và buổi giải thích kỹ hơn. Dùng `Ctrl+F` để tìm.

## D.1. ROS 2

| Thuật ngữ | Nghĩa | Buổi |
|---|---|---|
| **ROS 2** | Bộ phần mềm giúp nhiều chương trình nhỏ của robot nói chuyện với nhau. Dự án dùng bản **Humble** | 01 |
| **Node** | Một chương trình trong ROS 2, làm một việc (ví dụ `esp32_base`, `lidar_bridge`, `slam_toolbox`) | 04 |
| **Topic** | Kênh tin nhắn có tên (`/cmd_vel`, `/odom`, `/scan`). Node **publish** (phát) lên, node khác **subscribe** (nghe) | 04 |
| **Message** (phiếu) | Kiểu dữ liệu cố định trên một topic, ví dụ `geometry_msgs/Twist`, `nav_msgs/Odometry` | 04 |
| **Publisher / Subscriber** | Phía phát / phía nghe một topic | 04 |
| **Callback** | Hàm bạn viết nhưng ROS **gọi giúp** khi có tin mới hoặc khi tới giờ | 04 |
| **QoS: reliable / best effort** | Kiểu giao: **reliable** có xác nhận và gửi lại khi mất; **best effort** mất thì thôi. Hai phía phải tương thích | 03, Phụ lục C |
| **Launch file** | File Python khởi động nhiều node cùng lúc với tham số (`bringup.launch.py`...) | 04 |
| **Package** (gói) | Một thư mục chứa node, launch, cấu hình của một phần (`amr_bringup`...) | 01 |
| **Workspace** | Thư mục chứa nhiều gói (`ros2_ws`). Build bằng `colcon build` | 01 |
| **colcon** | Công cụ build và test các gói trong workspace | 01 |
| **rosdep** | Công cụ tự cài các thư viện mà gói cần | 01 |
| **`source`** | Nạp môi trường ROS vào terminal hiện tại | 01, Phụ lục B |
| **`ROS_DOMAIN_ID`** | Số "kênh" của ROS 2; máy nào cùng số mới thấy nhau. Mặc định 0 | 04 |
| **TF** | Cây toạ độ: mỗi bộ phận nằm ở đâu, xoay thế nào so với bộ phận cha, theo thời gian | 04 |
| **Frame** | Một hệ toạ độ trong cây TF: `map`, `odom`, `base_footprint`, `base_link`, `laser_frame`... | 04 |
| **`map`** | Khung toạ độ cố định của bản đồ | 10 |
| **`odom`** | Khung toạ độ tại chỗ xe bắt đầu; mượt nhưng trôi dần | 04, 08 |
| **`base_footprint`** | Điểm trên mặt đất ngay dưới tâm trục bánh: "vị trí xe" | 07 |
| **`base_link`** | Tâm trục 2 bánh chủ động; xe quay tại chỗ quanh điểm này | 07 |
| **URDF** | File XML mô tả robot: các bộ phận (link) và mối nối (joint) | 07 |
| **xacro** | URDF có biến và phép tính; được chuyển thành URDF khi chạy | 07 |
| **Link / Joint** | Bộ phận cứng / mối nối giữa hai bộ phận (`fixed`, `continuous`...) | 07 |
| **robot_state_publisher** | Node đọc URDF + `/joint_states`, phát TF cho từng bộ phận | 04 |
| **`/joint_states`** | Góc (và tốc độ) hiện tại của các joint, ở đây là 2 bánh | 04 |
| **RViz** | Cửa sổ 3D để xem robot, LiDAR, bản đồ, đường đi | 04 |
| **Fixed Frame** | Khung toạ độ "đứng yên" mà RViz vẽ mọi thứ theo | 04 |
| **teleop** | Lái bằng tay; `teleop_twist_keyboard` biến phím thành `/cmd_vel` | 06 |
| **micro-ROS** | ROS 2 thu nhỏ chạy trên vi điều khiển (ESP32) | 03, 04 |
| **micro-ROS Agent** | Chương trình trên laptop "phiên dịch" giữa ESP32 và ROS 2 (UDP 8888) | 04 |
| **DDS** | Giao thức ROS 2 dùng bên dưới để các node trên laptop nói chuyện; quá nặng cho ESP32 | 04 |

## D.2. Robot tự hành

| Thuật ngữ | Nghĩa | Buổi |
|---|---|---|
| **Robot vi sai** (differential drive) | Hai bánh điều khiển riêng; rẽ bằng cách cho hai bánh quay khác tốc độ | 06 |
| **Động học** (kinematics) | Công thức đổi (tiến, quay) ↔ tốc độ từng bánh | 06 |
| **`v`, `ω`** | Tốc độ tiến (m/s), tốc độ quay (rad/s; dương = quay trái) | 06 |
| **Odometry** | Tự tính vị trí bằng cách cộng dồn quãng đường bánh đã lăn | 08 |
| **Trôi odometry** (drift) | Sai số odometry tích luỹ dần theo thời gian | 10 |
| **Hiệu chỉnh** (calibration) | Đo thật để sửa `r`, `L` cho odometry đúng | 08 |
| **LiDAR** | Cảm biến quay tròn, bắn laser đo khoảng cách theo mọi hướng | 09 |
| **LDS-006** | LiDAR của robot hút bụi Ecovacs Deebot, dùng trong dự án; gói 22 byte, cần lệnh `startlds$` và ESP32 điều tốc motor quét | 09 |
| **Vòng quét / LaserScan** | Một vòng 360° gồm khoảng cách theo từng góc; topic `/scan` | 09 |
| **SLAM** | Vừa vẽ bản đồ vừa định vị (slam_toolbox) | 10 |
| **So khớp vòng quét** (scan matching) | Tìm vị trí sao cho vòng quét mới trùng nhất với bản đồ đã có. Cách SLAM tự biết mình đã di chuyển khi chưa có bánh xe | 10 |
| **SLAM cầm tay** | Vẽ bản đồ bằng cách cầm LiDAR đi quanh phòng, không cần odometry (`slam_handheld.launch.py`) | 10 |
| **Đóng vòng** (loop closure) | SLAM nhận ra chỗ cũ và kéo bản đồ cho khớp | 10 |
| **Bản đồ chiếm chỗ** (occupancy grid) | Bản đồ ô vuông: trắng = trống, đen = vật cản, xám = chưa biết. Lưu ra `.pgm` + `.yaml` | 10 |
| **Nav2** | Bộ phần mềm tự dẫn đường của ROS 2 | 11 |
| **AMCL** | Định vị trên bản đồ có sẵn bằng cách so LiDAR với bản đồ | 11 |
| **2D Pose Estimate** | Nút trong RViz để báo cho AMCL vị trí ban đầu của xe | 11 |
| **Costmap** | Bản đồ "chi phí": vật cản và vùng đệm quanh vật cản | 11 |
| **Inflation** (vùng đệm) | Vùng chi phí cao quanh vật cản, giữ xe xa tường | 11 |
| **`footprint`** | Hình (ở đây là chữ nhật) Nav2 coi là kích thước xe, cho bằng 4 góc | 07, 11 |
| **Planner** | Tìm đường từ xe tới đích (NavFn) | 11 |
| **Controller** | Bám theo đường, ra lệnh `/cmd_vel` (Regulated Pure Pursuit) | 11 |
| **Velocity smoother** | Làm mượt và gửi đều `/cmd_vel` | 11 |
| **Waypoint** | Điểm trung gian trên lộ trình | 12 |

## D.3. Điều khiển và firmware

| Thuật ngữ | Nghĩa | Buổi |
|---|---|---|
| **Firmware** | Chương trình chạy trên ESP32 | 03 |
| **PlatformIO** (`pio`) | Công cụ biên dịch và nạp firmware | 01, 03 |
| **Nạp** (upload/flash) | Ghi firmware vào ESP32 qua cáp USB | 03 |
| **Serial Monitor** | Cửa sổ xem chữ ESP32 in ra qua USB | 03 |
| **FreeRTOS / task** | Hệ điều hành mini của ESP32; mỗi task là một vòng lặp chạy song song | 03 |
| **Lõi** (core) | ESP32 có 2 lõi CPU (0 và 1) | 03 |
| **Ngắt** (interrupt) | Phần cứng dừng việc đang làm để chạy ngay một hàm ngắn khi có sự kiện | 07, hoc/bai09 |
| **PWM / duty** | Bật–tắt nguồn rất nhanh; duty = tỉ lệ thời gian bật (0–1), quyết định tốc độ motor | 05, 09 |
| **PID** | Bộ điều khiển so tốc độ đặt và đo, chỉnh công suất: tỉ lệ (P), tích phân (I), vi phân (D) | 06 |
| **Anti-windup** | Chống phần I tích luỹ quá đà khi motor đã chạy hết công suất | 06 |
| **eFuse** | "Cầu chì" trong chip ESP32, ghi một lần không xoá được (ví dụ khoá điện áp flash 3,3 V) | 09 |
| **Encoder quadrature** | Cảm biến 2 kênh A/B lệch pha, cho biết cả quãng đường lẫn chiều quay | 05 |
| **Tick / giải mã ×4** | Một lần đổi mức của A hoặc B; đếm cả 4 cạnh mỗi xung. 1496 tick/vòng bánh | 05 |
| **FAILSAFE** | Trạng thái khoá motor khi mất liên lạc laptop quá 0,5 s | 04 |
| **FAULT** | Trạng thái ngắt motor khi phát hiện kẹt bánh hoặc motor/encoder lệch chiều | 04, 05 |
| **`CMD_VEL_TIMEOUT_MS`** | Quá thời gian này không có lệnh mới thì xe tự dừng | 04 |
| **Nhịp tim** (heartbeat) | Bằng chứng laptop còn liên lạc: mọi gói nhận được từ Agent | 03, Phụ lục C |
| **Brownout** | ESP32 tự khởi động lại do điện áp tụt | 02 |

## D.4. Điện tử

| Thuật ngữ | Nghĩa | Buổi |
|---|---|---|
| **GPIO** | Chân vào/ra đa năng của ESP32 (3,3 V) | 03 |
| **VIN / 3V3 / GND** | Chân cấp 5 V vào ESP32 / chân 3,3 V / mass | 02 |
| **Pin 3S** | Pin lithium 3 cell nối tiếp: 11,1 V danh định, 12,6 V đầy, 9,9 V cạn | 02 |
| **Sạc cân bằng / dây cân bằng** | Sạc giữ các cell bằng áp nhau / dây nhỏ nối vào từng cell | 02 |
| **C** (hệ số xả) | Dòng xả tối đa = C × dung lượng | Phụ lục A |
| **Mạch hạ áp (buck)** | Hạ 12 V xuống 5 V hoặc 3,3 V, hiệu suất cao, ít nóng | 02 |
| **Cầu chì** | Đứt khi dòng quá lớn, bảo vệ pin và dây | 02 |
| **Tụ hoá / tụ gốm** | Kho điện nhỏ bù lúc dòng vọt / lọc nhiễu tần số cao | 09 |
| **GND chung** | Mọi khối (pin, L298N, buck, ESP32, LiDAR, encoder) nối chung một mức 0 V, để tín hiệu giữa chúng có chung mốc | 02 |
| **Driver motor (L298N)** | Mạch nhận tín hiệu nhỏ từ ESP32, đóng cắt dòng lớn cho motor. Dự án giữ jumper ENA/ENB, băm PWM trên chân IN | 05 |
| **Strapping (chân)** | Chân ESP32 được đọc **đúng lúc khởi động** để chọn chế độ (GPIO 0, 2, 5, 12, 15). GPIO 12 bị kéo cao lúc đó thì ESP32 không lên, nên dự án không dùng GPIO 12 | 09 |
| **Jumper** | Mẩu nhựa có lõi kim loại cắm nối 2 chân. Trên L298N: 5V-EN, ENA, ENB; trên đế ESP32: chọn cột V là 3.3V hay 5V | 02 |
| **Phanh ngắn mạch / thả trôi** | Nối tắt 2 đầu motor để dừng nhanh / ngắt hẳn cho motor tự quay chậm lại | 05 |
| **Điện trở kéo lên** (pull-up) | Giữ chân ở mức 1 khi không có gì kéo xuống | 07, hoc/bai02 |
| **Checksum** (tổng kiểm) | Con số gửi kèm gói tin để bên nhận kiểm tra gói có bị hỏng trên đường truyền không | 09 |
| **UART** | Cổng nối tiếp (LiDAR → ESP32 qua GPIO 13) | 09 |
| **Baud** | Tốc độ cổng nối tiếp (115200 bit/giây) | 03, 09 |

## D.5. Mạng

| Thuật ngữ | Nghĩa | Buổi |
|---|---|---|
| **Địa chỉ IP** | "Số nhà" của thiết bị trong mạng (laptop, ESP32) | 03 |
| **Cổng** (port) | "Số phòng" trên một máy: 8888 (Agent), 8889 (LiDAR) | 04, 09 |
| **UDP** | Cách gửi gói tin nhanh, không có xác nhận đã nhận | 03, hoc/bai04 |
| **Tường lửa** (`ufw`) | Chặn gói tin lạ đi vào laptop; phải mở cổng 8888, 8889 | 01 |
| **RSSI** | Độ mạnh sóng Wi-Fi (dBm, số âm; càng gần 0 càng mạnh) | 03 |
| **Ping** | Lệnh thử xem máy kia có trả lời không, mất bao lâu | 03 |
| **DHCP reservation** | Cài trong router để một máy luôn nhận cùng một IP | 03 |
| **2,4 GHz / 5 GHz** | Hai băng tần Wi-Fi; ESP32 chỉ dùng 2,4 GHz | 03 |
| **Tiết kiệm điện Wi-Fi** | Card Wi-Fi "ngủ" giữa các gói, làm gói tới trễ; dự án tắt ở cả ESP32 lẫn laptop | 01 |
