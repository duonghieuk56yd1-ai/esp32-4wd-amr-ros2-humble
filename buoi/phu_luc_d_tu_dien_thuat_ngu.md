# Phụ lục D — Từ điển thuật ngữ

Mỗi thuật ngữ: nghĩa ngắn gọn, và buổi giải thích kỹ hơn. Dùng `Ctrl+F` để tìm.

## D.1. ROS 2

| Thuật ngữ | Nghĩa | Buổi |
|---|---|---|
| **ROS 2** | Bộ phần mềm giúp nhiều chương trình nhỏ của robot nói chuyện với nhau. Dự án dùng bản **Humble** | 01 |
| **Node** | Một chương trình trong ROS 2, làm một việc (ví dụ `esp32_base`, `lidar_bridge`, `slam_toolbox`) | 03 |
| **Topic** | Kênh tin nhắn có tên (`/cmd_vel`, `/odom`, `/scan`). Node **publish** (phát) lên, node khác **subscribe** (nghe) | 03 |
| **Message** (phiếu) | Kiểu dữ liệu cố định trên một topic, ví dụ `geometry_msgs/Twist`, `nav_msgs/Odometry` | 03 |
| **Publisher / Subscriber** | Phía phát / phía nghe một topic | 03 |
| **Callback** | Hàm bạn viết nhưng ROS **gọi giúp** khi có tin mới hoặc khi tới giờ | 03 |
| **QoS: reliable / best effort** | Kiểu giao: **reliable** có xác nhận và gửi lại khi mất; **best effort** mất thì thôi. Hai phía phải tương thích | 03, Phụ lục C |
| **Launch file** | File Python khởi động nhiều node cùng lúc với tham số (`bringup.launch.py`...) | 03 |
| **Package** (gói) | Một thư mục chứa node, launch, cấu hình của một phần (`amr_bringup`...) | 01 |
| **Workspace** | Thư mục chứa nhiều gói (`ros2_ws`). Build bằng `colcon build` | 01 |
| **colcon** | Công cụ build và test các gói trong workspace | 01 |
| **rosdep** | Công cụ tự cài các thư viện mà gói cần | 01 |
| **`source`** | Nạp môi trường ROS vào terminal hiện tại | 01, Phụ lục B |
| **`ROS_DOMAIN_ID`** | Số "kênh" của ROS 2; máy nào cùng số mới thấy nhau. Mặc định 0 | 03 |
| **TF** | Cây toạ độ: mỗi bộ phận nằm ở đâu, xoay thế nào so với bộ phận cha, theo thời gian | 03 |
| **Frame** | Một hệ toạ độ trong cây TF: `map`, `odom`, `base_footprint`, `base_link`, `laser_frame`... | 03 |
| **`map`** | Khung toạ độ cố định của bản đồ | 06 |
| **`odom`** | Khung toạ độ tại chỗ xe bắt đầu; mượt nhưng trôi dần | 03, 11 |
| **`base_footprint`** | Điểm trên mặt đất ngay dưới tâm trục bánh: "vị trí xe" | 04 |
| **`base_link`** | Tâm trục 2 bánh chủ động; xe quay tại chỗ quanh điểm này | 04 |
| **URDF** | File XML mô tả robot: các bộ phận (link) và mối nối (joint) | 04 |
| **xacro** | URDF có biến và phép tính; được chuyển thành URDF khi chạy | 04 |
| **Link / Joint** | Bộ phận cứng / mối nối giữa hai bộ phận (`fixed`, `continuous`...) | 04 |
| **robot_state_publisher** | Node đọc URDF + `/joint_states`, phát TF cho từng bộ phận | 03 |
| **`/joint_states`** | Góc (và tốc độ) hiện tại của các joint, ở đây là 2 bánh | 03 |
| **RViz** | Cửa sổ 3D để xem robot, LiDAR, bản đồ, đường đi | 03 |
| **Fixed Frame** | Khung toạ độ "đứng yên" mà RViz vẽ mọi thứ theo | 03 |
| **teleop** | Lái bằng tay; `teleop_twist_keyboard` biến phím thành `/cmd_vel` | 10 |
| **micro-ROS** | ROS 2 thu nhỏ chạy trên vi điều khiển (ESP32) | 02, 03 |
| **micro-ROS Agent** | Chương trình trên laptop "phiên dịch" giữa ESP32 và ROS 2 (UDP 8888) | 03 |
| **DDS** | Giao thức ROS 2 dùng bên dưới để các node trên laptop nói chuyện; quá nặng cho ESP32 | 03 |

## D.2. Robot tự hành

| Thuật ngữ | Nghĩa | Buổi |
|---|---|---|
| **Robot vi sai** (differential drive) | Hai bánh điều khiển riêng; rẽ bằng cách cho hai bánh quay khác tốc độ | 10 |
| **Động học** (kinematics) | Công thức đổi (tiến, quay) ↔ tốc độ từng bánh | 10 |
| **`v`, `ω`** | Tốc độ tiến (m/s), tốc độ quay (rad/s; dương = quay trái) | 10 |
| **Odometry** | Tự tính vị trí bằng cách cộng dồn quãng đường bánh đã lăn | 11 |
| **Trôi odometry** (drift) | Sai số odometry tích luỹ dần theo thời gian | 06 |
| **Hiệu chỉnh** (calibration) | Đo thật để sửa `r`, `L` cho odometry đúng | 11 |
| **LiDAR** | Cảm biến quay tròn, bắn laser đo khoảng cách theo mọi hướng | 05 |
| **LDS-006** | LiDAR của robot hút bụi Ecovacs Deebot, dùng trong dự án; gói 22 byte, cần lệnh `startlds$` và ESP32 điều tốc motor quét | 05 |
| **Vòng quét / LaserScan** | Một vòng 360° gồm khoảng cách theo từng góc; topic `/scan` | 05 |
| **SLAM** | Vừa vẽ bản đồ vừa định vị (slam_toolbox) | 06 |
| **So khớp vòng quét** (scan matching) | Tìm vị trí sao cho vòng quét mới trùng nhất với bản đồ đã có. Cách SLAM tự biết mình đã di chuyển khi chưa có bánh xe | 06 |
| **SLAM cầm tay** | Vẽ bản đồ bằng cách cầm LiDAR đi quanh phòng, không cần odometry (`slam_handheld.launch.py`) | 06 |
| **Đóng vòng** (loop closure) | SLAM nhận ra chỗ cũ và kéo bản đồ cho khớp | 06 |
| **Bản đồ chiếm chỗ** (occupancy grid) | Bản đồ ô vuông: trắng = trống, đen = vật cản, xám = chưa biết. Lưu ra `.pgm` + `.yaml` | 06 |
| **Nav2** | Bộ phần mềm tự dẫn đường của ROS 2 | 14 |
| **AMCL** | Định vị trên bản đồ có sẵn bằng cách so LiDAR với bản đồ | 14 |
| **2D Pose Estimate** | Nút trong RViz để báo cho AMCL vị trí ban đầu của xe | 14 |
| **Costmap** | Bản đồ "chi phí": vật cản và vùng đệm quanh vật cản | 14 |
| **Inflation** (vùng đệm) | Vùng chi phí cao quanh vật cản, giữ xe xa tường | 14 |
| **`robot_radius`** | Bán kính hình tròn Nav2 coi là kích thước xe | 04, 14 |
| **Planner** | Tìm đường từ xe tới đích (NavFn) | 14 |
| **Controller** | Bám theo đường, ra lệnh `/cmd_vel` (Regulated Pure Pursuit) | 14 |
| **Velocity smoother** | Làm mượt và gửi đều `/cmd_vel` | 14 |
| **Waypoint** | Điểm trung gian trên lộ trình | 15 |

## D.3. Điều khiển và firmware

| Thuật ngữ | Nghĩa | Buổi |
|---|---|---|
| **Firmware** | Chương trình chạy trên ESP32 | 02 |
| **PlatformIO** (`pio`) | Công cụ biên dịch và nạp firmware | 01, 02 |
| **Nạp** (upload/flash) | Ghi firmware vào ESP32 qua cáp USB | 02 |
| **Serial Monitor** | Cửa sổ xem chữ ESP32 in ra qua USB | 02 |
| **FreeRTOS / task** | Hệ điều hành mini của ESP32; mỗi task là một vòng lặp chạy song song | 02 |
| **Lõi** (core) | ESP32 có 2 lõi CPU (0 và 1) | 02 |
| **Ngắt** (interrupt) | Phần cứng dừng việc đang làm để chạy ngay một hàm ngắn khi có sự kiện | 07, hoc/bai09 |
| **PWM / duty** | Bật–tắt nguồn rất nhanh; duty = tỉ lệ thời gian bật (0–1), quyết định tốc độ motor | 05, 09 |
| **PID** | Bộ điều khiển so tốc độ đặt và đo, chỉnh công suất: tỉ lệ (P), tích phân (I), vi phân (D) | 10 |
| **Anti-windup** | Chống phần I tích luỹ quá đà khi motor đã chạy hết công suất | 10 |
| **eFuse** | "Cầu chì" trong chip ESP32, ghi một lần không xoá được (ví dụ khoá điện áp flash 3,3 V) | 05 |
| **Encoder quadrature** | Cảm biến 2 kênh A/B lệch pha, cho biết cả quãng đường lẫn chiều quay | 09 |
| **Tick / giải mã ×4** | Một lần đổi mức của A hoặc B; đếm cả 4 cạnh mỗi xung. 1496 tick/vòng bánh | 09 |
| **FAILSAFE** | Trạng thái khoá motor khi mất liên lạc laptop quá 0,5 s | 03 |
| **FAULT** | Trạng thái ngắt motor khi phát hiện kẹt bánh hoặc motor/encoder lệch chiều | 03, 09 |
| **`CMD_VEL_TIMEOUT_MS`** | Quá thời gian này không có lệnh mới thì xe tự dừng | 03 |
| **Nhịp tim** (heartbeat) | Bằng chứng laptop còn liên lạc: mọi gói nhận được từ Agent | 03, Phụ lục C |
| **Brownout** | ESP32 tự khởi động lại do điện áp tụt | 08 |

## D.4. Điện tử

| Thuật ngữ | Nghĩa | Buổi |
|---|---|---|
| **GPIO** | Chân vào/ra đa năng của ESP32 (3,3 V) | 02 |
| **VIN / 3V3 / GND** | Chân cấp 5 V vào ESP32 / chân 3,3 V / mass | 08 |
| **LiPo 3S** | Pin lithium-polymer 3 cell nối tiếp: 11,1 V danh định, 12,6 V đầy, 9,9 V cạn | 08 |
| **Sạc cân bằng / dây cân bằng** | Sạc giữ các cell bằng áp nhau / dây nhỏ nối vào từng cell | 08 |
| **C** (hệ số xả) | Dòng xả tối đa = C × dung lượng | Phụ lục A |
| **Mạch hạ áp (buck)** | Hạ 12 V xuống 5 V hoặc 3,3 V, hiệu suất cao, ít nóng | 08 |
| **Cầu chì** | Đứt khi dòng quá lớn, bảo vệ pin và dây | 08 |
| **Tụ hoá / tụ gốm** | Kho điện nhỏ bù lúc dòng vọt / lọc nhiễu tần số cao | 08, 09 |
| **GND hình sao** | Mọi dây GND đi riêng về một điểm, để dòng motor không chạy chung dây với ESP32 | 08 |
| **Driver motor (TB6612FNG)** | Mạch nhận tín hiệu nhỏ từ ESP32, đóng cắt dòng lớn cho motor | 09 |
| **Strapping (chân)** | Chân ESP32 được đọc **đúng lúc khởi động** để chọn chế độ (GPIO 0, 2, 5, 12, 15). GPIO 12 bị kéo cao lúc đó thì ESP32 không lên, nên dự án không dùng GPIO 12 | 05 |
| **STBY** | Chân "nghỉ" của TB6612: mức 0 thì cả 2 motor thả trôi | 09 |
| **Phanh ngắn mạch / thả trôi** | Nối tắt 2 đầu motor để dừng nhanh / ngắt hẳn cho motor tự quay chậm lại | 09 |
| **Điện trở kéo lên** (pull-up) | Giữ chân ở mức 1 khi không có gì kéo xuống | 07, hoc/bai02 |
| **MOSFET** | "Công tắc điện tử": chân G nhận tín hiệu nhỏ từ ESP32, đóng cắt dòng lớn qua 2 chân D–S. Loại **logic-level** mở hoàn toàn ở 3,3 V | 05 |
| **Checksum** (tổng kiểm) | Con số gửi kèm gói tin để bên nhận kiểm tra gói có bị hỏng trên đường truyền không | 05 |
| **UART** | Cổng nối tiếp (LiDAR → ESP32 qua GPIO 13) | 05 |
| **Baud** | Tốc độ cổng nối tiếp (115200 bit/giây) | 02, 05 |

## D.5. Mạng

| Thuật ngữ | Nghĩa | Buổi |
|---|---|---|
| **Địa chỉ IP** | "Số nhà" của thiết bị trong mạng (laptop, ESP32) | 02 |
| **Cổng** (port) | "Số phòng" trên một máy: 8888 (Agent), 8889 (LiDAR) | 03, 05 |
| **UDP** | Cách gửi gói tin nhanh, không có xác nhận đã nhận | 03, hoc/bai04 |
| **Tường lửa** (`ufw`) | Chặn gói tin lạ đi vào laptop; phải mở cổng 8888, 8889 | 01 |
| **RSSI** | Độ mạnh sóng Wi-Fi (dBm, số âm; càng gần 0 càng mạnh) | 02 |
| **Ping** | Lệnh thử xem máy kia có trả lời không, mất bao lâu | 02 |
| **DHCP reservation** | Cài trong router để một máy luôn nhận cùng một IP | 02 |
| **2,4 GHz / 5 GHz** | Hai băng tần Wi-Fi; ESP32 chỉ dùng 2,4 GHz | 02 |
| **Tiết kiệm điện Wi-Fi** | Card Wi-Fi "ngủ" giữa các gói, làm gói tới trễ; dự án tắt ở cả ESP32 lẫn laptop | 01 |
