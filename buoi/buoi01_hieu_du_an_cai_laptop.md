# Buổi 01 — Hiểu tổng thể dự án và cài đặt laptop

## 1. Mục tiêu

* Nắm được robot gồm những phần nào, dữ liệu chạy từ đâu tới đâu.
* Biết mỗi thư mục trong repo làm gì.
* Laptop cài đủ phần mềm, build được workspace, và **87 test tự động đều qua**. Tức là phần mềm trên
  máy bạn giống hệt bản đã kiểm tra.

## 2. Chuẩn bị

* Laptop **Ubuntu 22.04** (cài thật, không phải máy ảo; máy ảo hay gặp lỗi mạng với ESP32).
* Internet ổn định. Tổng tải về khoảng 3–4 GB.
* Khoảng 2–3 giờ, phần lớn là thời gian chờ cài đặt.

## 3. Hiểu dự án

### 3.1. Robot gồm hai "bộ não"

```
        ROBOT: ESP32                                   LAPTOP: Ubuntu + ROS 2 Humble
 ┌───────────────────────────────┐    Wi-Fi     ┌─────────────────────────────────────────┐
 │ Đọc encoder 2 bánh            │   2.4 GHz    │ micro-ROS Agent  (cổng UDP 8888)        │
 │ PID giữ tốc độ bánh           │ ◄──────────► │ LiDAR bridge     (cổng UDP 8889)        │
 │ Tính odometry (xe đang ở đâu) │              │ RViz: hiển thị 3D                       │
 │ Đọc LiDAR, gửi qua Wi-Fi      │              │ slam_toolbox: vẽ bản đồ                 │
 └───────────────────────────────┘              │ Nav2: tìm đường, ra lệnh lái            │
                                                └─────────────────────────────────────────┘
```

**Vì sao chia hai?** ESP32 rẻ, phản ứng nhanh (tính PID 50 lần/giây), nhưng yếu, không vẽ nổi bản
đồ. Laptop mạnh nhưng không điều khiển trực tiếp motor được. Nên:

* **ESP32 lo việc "tay chân"** cần nhanh và đều đặn: bánh xe, encoder, an toàn.
* **Laptop lo việc "suy nghĩ"**: bản đồ, tìm đường.
* Hai bên nói chuyện **không dây qua Wi-Fi**, nên robot không phải kéo dây theo laptop.

### 3.2. Các "kênh tin nhắn" (topic) chính

ROS 2 cho các chương trình nói chuyện qua những kênh có tên, gọi là **topic**. Robot dùng:

| Topic | Nội dung | Chiều |
|---|---|---|
| `/cmd_vel` | lệnh lái: tốc độ tới (m/s), tốc độ quay (rad/s) | laptop → ESP32 |
| `/odom` | vị trí và vận tốc xe do ESP32 tự tính từ encoder | ESP32 → laptop |
| `/joint_states` | góc quay của từng bánh | ESP32 → laptop |
| `/tf` | cây toạ độ: các bộ phận nằm ở đâu so với nhau | ESP32 và laptop |
| `/scan` | một vòng quét LiDAR: khoảng cách 360 hướng | ESP32 → bridge → laptop |
| `/map` | bản đồ phòng | slam_toolbox → Nav2, RViz |

Bạn sẽ gặp lại từng topic này ở các buổi sau, và tự kiểm tra nó bằng lệnh.

### 3.3. Đi một vòng repo

```
esp32-4wd-amr-ros2-humble/
├── firmware_esp32/            ← CHẠY TRÊN ESP32 (Buổi 02, 03, 05, 09, 10)
│   ├── platformio.ini            cấu hình build: board, thư viện micro-ROS, LiDAR
│   ├── include/                  3 file cấu hình bạn sẽ sửa:
│   │   ├── secrets.h               Wi-Fi, IP laptop (điền vào secrets_local.h)
│   │   ├── pinout.h                chân ESP32 nối với gì
│   │   └── robot_config.h          kích thước bánh, PID, giới hạn tốc độ, LiDAR...
│   ├── src/                      chương trình chính, chia 3 "task" chạy song song
│   └── lib/amr_core/             toán thuần: PID, động học, giải mã encoder, LiDAR LDS-006 (có test trên PC)
│
├── ros2_ws/                   ← CHẠY TRÊN LAPTOP ("workspace" ROS 2)
│   └── src/
│       ├── amr_description/      mô hình 3D của xe (URDF) + cấu hình RViz     (Buổi 04)
│       ├── amr_lidar_bridge/     nhận gói LiDAR UDP 8889, phát ra /scan        (Buổi 05)
│       └── amr_bringup/          các lệnh khởi động + cấu hình SLAM, Nav2      (Buổi 03, 06, 13, 14)
│
├── buoi/                      ← lộ trình bạn đang đọc + 4 phụ lục (mua linh kiện, kỹ năng,
│                                 đọc hiểu mã nguồn, từ điển thuật ngữ)
├── hoc/                       ← bài tập nhỏ tách rời (tuỳ chọn)
└── README.md                  ← cẩm nang tra cứu đầy đủ
```

**Workspace ROS 2 là gì?** Một thư mục chứa các **gói** (package) ROS. Lệnh `colcon build` biên dịch
các gói trong `src/` vào thư mục `install/`. Lệnh `source install/setup.bash` báo cho terminal biết
các gói đó ở đâu, để `ros2 launch amr_bringup ...` tìm thấy chúng.

### 3.4. Các phần mềm sắp cài, mỗi cái để làm gì

| Phần mềm | Vai trò trong dự án |
|---|---|
| **ROS 2 Humble Desktop** | nền tảng: topic, TF, RViz, các công cụ `ros2 ...` |
| **slam_toolbox**, **Nav2** | vẽ bản đồ (cầm tay Buổi 06, trên xe Buổi 13); tự dẫn đường (Buổi 14) |
| **teleop_twist_keyboard** | lái robot bằng bàn phím |
| **xacro**, **joint_state_publisher_gui** | dựng và xem mô hình 3D |
| **micro-ROS Agent** | "phiên dịch" để ESP32 tham gia ROS 2. Không có gói cài sẵn cho Humble, nên build từ mã nguồn trong workspace |
| **PlatformIO** | biên dịch và nạp firmware vào ESP32 |
| **ufw** (tường lửa) | phải **mở cổng 8888 và 8889** để gói tin từ ESP32 vào được laptop |

## 4. Làm

Mọi lệnh dưới đây chạy trong **terminal** (`Ctrl+Alt+T`). Mỗi khối là **một lệnh**: chép, dán
(`Ctrl+Shift+V`), Enter, chờ chạy xong rồi mới sang khối tiếp theo. Lệnh có `sudo` sẽ hỏi mật khẩu
của bạn; **khi gõ mật khẩu không hiện dấu gì**, cứ gõ rồi Enter. Hỏi `[Y/n]` thì gõ `Y` rồi Enter.

Chưa quen terminal: đọc [Phụ lục B, mục B.1](phu_luc_b_ky_nang_co_ban.md#b1-terminal-linux) trước.

### 4.1. Cài ROS 2 Humble

**a) Bật bảng mã UTF-8.** ROS cần hệ thống hiểu ký tự Unicode.

```bash
sudo apt update && sudo apt install locales
```

```bash
sudo locale-gen en_US en_US.UTF-8
```

```bash
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
```

```bash
export LANG=en_US.UTF-8
```

**b) Thêm kho phần mềm của ROS.** Ubuntu mặc định không biết tải ROS ở đâu. Gói `ros2-apt-source` thêm
địa chỉ kho và khoá xác thực.

```bash
sudo apt install software-properties-common
```

```bash
sudo add-apt-repository universe
```

```bash
sudo apt update && sudo apt install curl -y
```

Ba lệnh sau phải chạy **trong cùng một terminal**: lệnh đầu lưu số phiên bản vào một biến, hai lệnh
sau dùng biến đó.

```bash
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
```

```bash
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
```

```bash
sudo dpkg -i /tmp/ros2-apt-source.deb
```

**c) Cập nhật hệ thống rồi cài ROS 2.** **Bắt buộc `upgrade` trước**: trên Ubuntu 22.04 mới cài, bỏ
bước này có thể làm hệ thống gỡ nhầm gói quan trọng (`systemd`, `udev`).

```bash
sudo apt update
```

```bash
sudo apt upgrade
```

`ros-humble-desktop` gồm ROS 2, RViz và các công cụ cơ bản; `ros-dev-tools` gồm `colcon`, `rosdep`,
`vcs`. Khoảng 2–3 GB, mất 10–30 phút tuỳ mạng:

```bash
sudo apt install ros-humble-desktop ros-dev-tools
```

**d) Cho mọi terminal mới tự nạp ROS.** Lệnh đầu thêm một dòng vào cuối file `~/.bashrc` (file tự chạy
mỗi khi mở terminal); lệnh sau nạp ngay cho terminal hiện tại.

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
```

```bash
source ~/.bashrc
```

**Kiểm tra** (mở một terminal **mới**):

```bash
printenv ROS_DISTRO
```

Phải in `humble`. Thử thêm ROS chạy được chưa: `ros2 run demo_nodes_cpp talker` in
`Publishing: 'Hello World: 1'`... (dừng bằng `Ctrl+C`).

### 4.2. Cài Nav2, SLAM và công cụ

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-teleop-twist-keyboard ros-humble-xacro ros-humble-joint-state-publisher-gui ros-humble-tf2-tools git
```

| Gói | Dùng ở |
|---|---|
| `ros-humble-navigation2`, `ros-humble-nav2-bringup` | Nav2 tự dẫn đường (Buổi 14) |
| `ros-humble-slam-toolbox` | vẽ bản đồ (Buổi 06, 13) |
| `ros-humble-teleop-twist-keyboard` | lái bằng bàn phím (Buổi 03, 10) |
| `ros-humble-xacro`, `ros-humble-joint-state-publisher-gui` | dựng và xem mô hình 3D (Buổi 04) |
| `ros-humble-tf2-tools` | vẽ cây TF ra file PDF (Buổi 03) |
| `git` | tải mã nguồn |

### 4.3. Tải dự án và build workspace

**a) Tải mã nguồn** về thư mục nhà:

```bash
cd ~
```

```bash
git clone -b claude/sweet-einstein-i4f24j https://github.com/duonghieuk56yd1-ai/esp32-4wd-amr-ros2-humble.git
```

`-b claude/sweet-einstein-i4f24j` chọn đúng nhánh có đủ tài liệu này. Đã clone từ trước thì thay hai
lệnh trên bằng `cd ~/esp32-4wd-amr-ros2-humble && git pull`.

```bash
cd ~/esp32-4wd-amr-ros2-humble/ros2_ws
```

**b) Tải mã nguồn micro-ROS Agent** vào `src/`. Humble không có gói Agent cài sẵn, nên phải build từ mã
nguồn. File `micro_ros_agent.repos` ghi sẵn cần tải những gì:

```bash
vcs import src < micro_ros_agent.repos
```

**c) Cài thư viện còn thiếu.** **rosdep** đọc file `package.xml` của mọi gói, tìm xem còn thiếu thư viện
nào rồi cài giúp.

```bash
sudo rosdep init
```

(Báo `already exists` là đã làm rồi, bỏ qua.)

```bash
rosdep update
```

```bash
rosdep install --from-paths src --ignore-src -r -y
```

**d) Build.** Lần đầu 3–5 phút, chủ yếu do build micro-ROS Agent:

```bash
colcon build --symlink-install
```

`--symlink-install`: file Python, launch và cấu hình được **liên kết** thay vì sao chép, nên sau này sửa
chúng không cần build lại.

Kết quả đúng: `Summary: N packages finished`. Dòng `1 package had stderr output: amr_lidar_bridge`
là cảnh báo vô hại của công cụ đóng gói Python, không phải lỗi.

**e) Cho mọi terminal mới tự nạp workspace:**

```bash
echo "source ~/esp32-4wd-amr-ros2-humble/ros2_ws/install/setup.bash" >> ~/.bashrc
```

```bash
source ~/.bashrc
```

**Kiểm tra:**

```bash
ros2 pkg list | grep -E "amr_|micro_ros_agent"
```

Phải in đủ 4 dòng: `amr_bringup`, `amr_description`, `amr_lidar_bridge`, `micro_ros_agent`.

> Build micro-ROS Agent lỗi mãi? Có thể dùng **Docker** thay thế: `sudo apt install docker.io`, rồi
> `sudo usermod -aG docker $USER`, đăng xuất và đăng nhập lại. `bringup.launch.py` tự chạy Agent bằng
> Docker khi không tìm thấy gói `micro_ros_agent`.

### 4.4. Mở tường lửa cho cổng 8888 và 8889

```bash
sudo ufw allow 8888/udp comment 'micro-ROS agent'
```

```bash
sudo ufw allow 8889/udp comment 'AMR LiDAR'
```

```bash
sudo ufw status
```

Vì sao: ESP32 **tự gửi tới** laptop. Tường lửa chặn gói tin lạ đi vào; khi đó ESP32 vẫn tưởng đã gửi
xong (UDP không báo nhận), còn laptop không thấy gì. `ufw status` báo `inactive` (tường lửa đang tắt)
thì luật chỉ được lưu lại; vẫn nên chạy, để sau này bật tường lửa không bị chặn.

### 4.5. Wi-Fi cho robot

**Quy tắc chọn mạng:**

* ESP32 chỉ dùng Wi-Fi **2,4 GHz**.
* Không dùng mạng **"Khách/Guest"** hay mạng có trang đăng nhập (quán cà phê, trường học): chúng chặn
  các thiết bị nói chuyện với nhau.
* Laptop và ESP32 phải ở **cùng một mạng**.

**Tắt tiết kiệm điện Wi-Fi của laptop.** Khi bật, card Wi-Fi "ngủ" giữa các gói, làm gói tin tới trễ
100–300 ms. ESP32 coi im lặng quá 0,5 giây là mất kết nối và **ngắt motor**, nên robot sẽ chạy giật cục.

Cài công cụ `iw` (Ubuntu cài mặc định có thể chưa có, báo `iw: command not found`):

```bash
sudo apt install iw
```

Xem tên card Wi-Fi (dòng có `TYPE` là `wifi`, thường là `wlo1` hoặc `wlp2s0`):

```bash
nmcli device
```

Tắt ngay (thay `wlo1` bằng tên card của bạn):

```bash
sudo iw dev wlo1 set power_save off
```

Tắt vĩnh viễn (giữ nguyên sau khi khởi động lại máy):

```bash
printf '[connection]\nwifi.powersave = 2\n' | sudo tee /etc/NetworkManager/conf.d/wifi-powersave-off.conf
```

```bash
sudo systemctl restart NetworkManager
```

Kiểm tra: `iw dev wlo1 get power_save` phải in `Power save: off`.

**Không có router?** Cho laptop phát Wi-Fi 2,4 GHz (`band bg`). Khi đó IP của laptop là **10.42.0.1**
(dùng làm `AGENT_IP` ở Buổi 02), và card Wi-Fi thường không vừa phát vừa bắt mạng khác:

```bash
nmcli device wifi hotspot ifname wlo1 band bg ssid AMR-NET password amr12345
```

**Dùng 4G phát từ điện thoại?** Được. Điện thoại làm cục phát Wi-Fi, ESP32 và laptop cùng vào mạng
đó. Dữ liệu robot (`/odom`, `/cmd_vel`, LiDAR) chỉ đi **ESP32 ↔ điện thoại ↔ laptop**, không ra
Internet, nên **gần như không tốn dung lượng 4G**. Cần làm đủ 5 việc:

1. **Bật băng tần 2,4 GHz** (ESP32 không thấy 5 GHz).
   * iPhone: Cài đặt → Điểm truy cập cá nhân → bật **Tối đa hoá tương thích**.
   * Android: Điểm phát sóng → Băng tần AP → **2,4 GHz** (tên mục khác nhau tuỳ hãng).
2. **Đặt tên Wi-Fi không dấu, không khoảng trắng**, ví dụ `robot01`. iPhone lấy tên máy làm tên Wi-Fi
   (kiểu `iPhone của Hiếu`, có dấu và dấu nháy cong), rất dễ gõ sai. Đổi ở Cài đặt → Cài đặt chung →
   Giới thiệu → Tên.
3. **Cho laptop vào Wi-Fi điện thoại rồi mới xem IP laptop** (Buổi 02, mục lấy IP). Đổi mạng là IP đổi
   theo. Dải thường gặp: Android `192.168.43.x` hoặc `10.x.x.x`; iPhone `172.20.10.x`. Điền tên Wi-Fi,
   mật khẩu, IP này vào `secrets_local.h` (Buổi 02), rồi **nạp lại firmware** mỗi khi đổi mạng.
4. **Giữ điểm phát luôn bật**: iPhone hay tự tắt điểm phát khi khoá màn hình lâu, nên lúc chạy robot
   để mở sẵn màn hình Điểm truy cập cá nhân. Cắm sạc điện thoại, và để điện thoại **gần chỗ robot chạy**
   (sóng điện thoại yếu hơn router).
5. **Vẫn tắt tiết kiệm điện Wi-Fi của laptop** như trên.

> **Đừng cài phần mềm qua 4G.** Buổi này tải vài GB (ROS 2, Nav2, micro-ROS, PlatformIO). Cài bằng
> Wi-Fi nhà/trường; chỉ dùng 4G lúc chạy robot.

Một số máy Android bật **cách ly thiết bị**: các máy cùng vào điểm phát không thấy nhau. Dấu hiệu:
ESP32 có `Wi-Fi OK` nhưng chờ Agent mãi, dù IP đúng và tường lửa đã mở. Thử từ laptop (IP ESP32 lấy
trong log Serial ở Buổi 02):

```bash
ping IP-cua-ESP32
```

Không có trả lời thì đổi sang điện thoại khác hoặc dùng router.

### 4.6. Cài PlatformIO (biên dịch và nạp firmware)

Cách 1: cài **VS Code** và extension **PlatformIO IDE** (có giao diện). Cách 2: dòng lệnh như dưới đây.
Tài liệu này dùng dòng lệnh.

> **Đã cài VS Code + extension PlatformIO IDE?** Extension đã cài PlatformIO vào `~/.platformio/penv`,
> nên **bỏ qua** 2 lệnh tải và chạy `get-platformio.py`. Vẫn làm **mọi bước còn lại** (thêm PATH, luật
> udev, nhóm `dialout`, gỡ `brltty`, đăng xuất/đăng nhập). Trong VS Code, mở thư mục
> `firmware_esp32` (File → Open Folder); các nút ✓ Build, → Upload, 🔌 Serial Monitor ở thanh dưới
> cùng tương đương `pio run`, `pio run -t upload`, `pio device monitor`.

Công cụ cần thiết:

```bash
sudo apt install -y python3-venv python3-pip git cmake curl
```

Tải và chạy bộ cài chính thức của PlatformIO:

```bash
curl -fsSL -o /tmp/get-platformio.py https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py
```

```bash
python3 /tmp/get-platformio.py
```

Cho terminal biết lệnh `pio` nằm ở đâu:

```bash
echo 'export PATH="$PATH:$HOME/.platformio/penv/bin"' >> ~/.bashrc
```

```bash
source ~/.bashrc
```

**Quyền dùng cổng USB.** Ubuntu mặc định không cho người dùng thường ghi vào cổng USB-Serial của ESP32.
Lệnh đầu cài luật udev của PlatformIO; lệnh sau nạp lại luật:

```bash
curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core/develop/platformio/assets/system/99-platformio-udev.rules | sudo tee /etc/udev/rules.d/99-platformio-udev.rules
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Thêm bạn vào nhóm được dùng cổng USB:

```bash
sudo usermod -a -G dialout,plugdev $USER
```

Gỡ `brltty` (phần mềm hỗ trợ khiếm thị của Ubuntu 22.04, hay "chiếm" cổng USB của các board dùng chip
CH340):

```bash
sudo apt remove -y brltty
```

**Đăng xuất rồi đăng nhập lại** (hoặc khởi động lại máy) để quyền mới có hiệu lực.

**Kiểm tra:**

```bash
pio --version
```

```bash
groups
```

`pio --version` in số phiên bản; `groups` có chữ `dialout`.

### 4.7. Chạy 87 test tự động

```bash
cd ~/esp32-4wd-amr-ros2-humble/ros2_ws
```

```bash
colcon test --packages-select amr_description amr_lidar_bridge amr_bringup
```

```bash
colcon test-result --verbose
```

Các test kiểm tra: mô hình 3D đúng, giải mã gói LiDAR đúng, **tên topic và frame thống nhất** giữa
firmware ↔ URDF ↔ SLAM ↔ Nav2, kích thước bánh trong firmware khớp URDF... Sau này bạn sửa cấu hình
mà lỡ làm lệch, test sẽ báo.

Firmware cũng có test chạy ngay trên laptop (PID, động học, giải mã encoder, gói LiDAR):

```bash
cd ~/esp32-4wd-amr-ros2-humble/firmware_esp32
```

```bash
pio test -e native
```

## 5. Kiểm tra cuối buổi

- [ ] `printenv ROS_DISTRO` in `humble` ở terminal mới
- [ ] `ros2 pkg list | grep -E "amr_|micro_ros_agent"` in đủ 4 dòng: `amr_bringup`,
      `amr_description`, `amr_lidar_bridge`, `micro_ros_agent`
- [ ] `colcon test-result` báo `0 errors, 0 failures` (tổng số nó đếm hơi lớn hơn 87 vì tính cả
      vài mục kiểm tra phụ; vài mục `skipped` là bình thường)
- [ ] `pio test -e native` báo 54 test `PASSED`
- [ ] `sudo ufw status` có `8888/udp` và `8889/udp` (hoặc ufw đang `inactive`)
- [ ] Xem thử mô hình xe: `ros2 launch amr_description display.launch.py preview:=true`. Hiện xe
      3D, kéo thanh trượt thì bánh quay. Thanh trượt **không phải rqt**: lệnh này tự mở 2 cửa sổ,
      RViz (xe 3D) và một cửa sổ nhỏ **Joint State Publisher** có 2 thanh `left_wheel_joint`,
      `right_wheel_joint` (cửa sổ nhỏ hay bị RViz che, tìm trên thanh tác vụ). Bánh tròn nên khó
      thấy quay; tích **TF** trong RViz để thấy trục của bánh xoay theo.

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| `apt` báo `Unable to locate package ros-humble-...` | Chưa thêm kho ROS (mục 4.1 b) hoặc chưa `sudo apt update` |
| `rosdep install` báo thiếu khoá | Chạy lại `rosdep update` |
| `colcon build` lỗi ở `micro_ros_agent` | Thiếu Internet khi build (nó tải thêm Micro-XRCE-DDS); chạy lại `colcon build`. Không được thì dùng Docker cho Agent (ghi chú cuối mục 4.3) |
| `ros2 launch amr_bringup ...` báo `package not found` | Terminal chưa `source install/setup.bash` |
| `pio: command not found` | Chưa thêm PATH ở 4.6; mở terminal mới |
| Dùng 4G điện thoại: ESP32 không thấy Wi-Fi | Điểm phát đang ở 5 GHz: bật **Tối đa hoá tương thích** (iPhone) / băng tần **2,4 GHz** (Android) |
| Dùng 4G điện thoại: có `Wi-Fi OK` nhưng chờ Agent mãi | IP laptop đã đổi (xem lại, nạp lại firmware); hoặc điện thoại cách ly thiết bị (`ping` IP ESP32 không trả lời) |

## 7. Ghi vào sổ tay

Chưa có số nào. Ghi lại thời gian build để lần sau biết chờ bao lâu.

**Buổi sau:** [Buổi 02 — Firmware: nạp và đọc log](buoi02_firmware_nap_va_doc_log.md)
