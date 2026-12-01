# Buổi 05 — LiDAR LDS-006: đấu nối, điều tốc motor quét, thấy `/scan` trên RViz

## 1. Mục tiêu

* Hiểu LiDAR đo khoảng cách thế nào, và dữ liệu đi từ LiDAR → ESP32 → Wi-Fi → laptop → `/scan` ra
  sao.
* Đấu LDS-006 vào ESP32, kể cả mạch **MOSFET** để ESP32 tự giữ tốc độ quay của LiDAR.
* Thấy các chấm đỏ của LiDAR trên RViz, **khớp với căn phòng thật**: đúng hướng, đúng khoảng cách.

Buổi này **chưa cần** khung xe, motor bánh hay pin. Chỉ cần ESP32 + LiDAR + vài linh kiện nhỏ.

## 2. Chuẩn bị

| Món | Ghi chú |
|---|---|
| ESP32 đã chạy được Buổi 02–03 | |
| LiDAR **LDS-006** | LiDAR tháo từ robot hút bụi Ecovacs Deebot |
| **MOSFET kênh N loại "logic-level"** | **IRLZ44N** (chân cắm, dễ hàn) hoặc module MOSFET **D4184 / AOD4184** ghi "3.3V". **Không** dùng module IRF520: ở 3,3 V nó gần như không dẫn |
| Điện trở **10 kΩ** ×1, **220 Ω** ×1, **1 kΩ** ×2 | 1 kΩ nối nối tiếp trên 2 dây tín hiệu, để bảo vệ nếu lỡ cắm nhầm |
| Diode **1N5819** (hoặc 1N4007) | chống xung ngược của motor |
| Breadboard + dây cắm đực-cái | |
| Đồng hồ vạn năng | [Phụ lục B](phu_luc_b_ky_nang_co_ban.md) |
| Sạc dự phòng USB (khuyên có) | để mang cụm ESP32 + LiDAR đi vẽ bản đồ ở Buổi 06 |

## 3. Hiểu dự án

### 3.1. LiDAR đo thế nào

Đầu LiDAR có một tia laser và một cảm biến, **quay tròn** khoảng 4–5 vòng mỗi giây nhờ một motor nhỏ
và dây curoa. Ở mỗi góc, nó đo xem tia laser chạm vật cản cách bao xa. Sau một vòng, ta có
**360 khoảng cách**, mỗi độ một số. Vẽ 360 điểm đó quanh LiDAR là thấy hình dáng căn phòng.

### 3.2. LDS-006 khác các LiDAR khác ở đâu

LDS-006 được làm cho robot hút bụi, **không có tài liệu chính thức**. Mọi thông tin dưới đây là do
cộng đồng tự đo và dịch ngược. Firmware của dự án viết theo đúng những thông tin đó:

| Đặc điểm | LDS-006 | Firmware xử lý ở đâu |
|---|---|---|
| Cổng nối tiếp | UART **115200** baud | `lidar_task.cpp`, `driverInit()` |
| Bật gửi dữ liệu | Phải nhận chuỗi lệnh **`startlds$`** | ESP32 tự gửi lúc khởi động, và gửi lại mỗi 2 giây cho tới khi có dữ liệu |
| Motor quét | **Không tự giữ tốc độ**: cấp điện thẳng thì quay quá nhanh, LiDAR không gửi điểm đo | ESP32 băm xung PWM qua **MOSFET** và tự giữ tốc độ (mục 3.4) |
| Dữ liệu | Gói **22 byte**, mỗi gói 4 điểm đo cách nhau 1°, 90 gói một vòng | `lib/amr_core/src/amr_lds006.cpp` (8 test tự động) |

**Cấu tạo một gói 22 byte:**

```
 byte:  0     1        2-3     4-7      8-11     12-15    16-19    20-21
       FA  | chỉ số | tốc độ | điểm 1 | điểm 2 | điểm 3 | điểm 4 | tổng kiểm
             A0..F9            (mỗi điểm: 2 byte khoảng cách mm + 2 byte độ phản xạ)
```

* **Chỉ số** `A0` → góc 0°, `A1` → 4°, ..., `F9` → 356°. Chỉ số `FB` nghĩa là "motor đang quay sai tốc
  độ", gói đó không có điểm đo.
* **Tổng kiểm (checksum):** cộng 20 byte đầu lại, phải bằng 2 byte cuối. Không bằng thì dây nhiễu
  làm hỏng gói, firmware bỏ gói đó và đếm vào `decErr`.
* Khoảng cách **0, 0x7777, 0x8888, 0x9999** nghĩa là tia đó không đo được: quá xa, gặp kính, đồ đen bóng.

### 3.3. Hành trình của dữ liệu

```
 LDS-006 ──UART──► ESP32 lidar_task (lõi 0)                        Laptop
                   │ Lds006Parser: ghép byte thành gói 22 byte,
                   │   kiểm tra tổng kiểm
                   │ ScanAssembler: gom 1 vòng → 360 tia (1°/tia)
                   │ đóng gói nhị phân "AMRL"                        amr_lidar_bridge
                   └──── 1 gói UDP / vòng, cổng 8889 ──── Wi-Fi ──►  giải mã → /scan
                                                                     (frame laser_frame)
```

| Phần | File |
|---|---|
| Giải mã gói LDS-006, bộ điều tốc | `firmware_esp32/lib/amr_core/src/amr_lds006.cpp` |
| Đọc UART, gửi `startlds$`, băm PWM motor | `firmware_esp32/src/lidar_task.cpp` |
| Gom vòng quét, đóng gói UDP | `firmware_esp32/lib/amr_core/src/amr_scan_packet.cpp` |
| Giải mã gói UDP, phát `/scan` | `ros2_ws/src/amr_lidar_bridge/` |

**Vì sao LiDAR không đi qua micro-ROS như `/odom`?** Một vòng quét khoảng 1 KB, vài lần mỗi giây.
Gửi thẳng một gói UDP thì nhẹ và nhanh hơn nhiều. Bonus: LiDAR **chạy được cả khi không có micro-ROS
Agent**, đây là điều Buổi 06 tận dụng.

### 3.4. Vì sao cần MOSFET, và ESP32 giữ tốc độ thế nào

ESP32 chỉ cho ra vài mA ở 3,3 V, không đủ quay motor. **MOSFET** là một "công tắc điện tử": chân G
(gate) nhận tín hiệu 3,3 V từ ESP32, còn dòng lớn chạy qua hai chân D–S tới motor.

ESP32 bật tắt công tắc đó **20 000 lần mỗi giây** (PWM). Tỉ lệ thời gian bật gọi là **duty**. Duty
0,30 nghĩa là bật 30% thời gian, motor nhận trung bình khoảng 30% của 5 V.

Trong mỗi gói, LDS-006 báo **tốc độ quay của chính nó** (byte 2–3). Firmware dùng con số này để tự
chỉnh duty (bộ điều khiển PI, giống PID ở Buổi 10 nhưng đơn giản hơn):

* quay **chậm** hơn đích (`LDS006_TARGET_SPEED 22600`) → tăng duty;
* quay **nhanh** hơn → giảm duty;
* chưa có dữ liệu → giữ duty khởi động **0,35** để motor bắt đầu quay.

Cộng đồng đo được LDS-006 chỉ gửi điểm đo khi tốc độ nằm khoảng **21500–23750**, nên đích đặt ở giữa.

### 3.5. Cấu hình trong `robot_config.h`

```c
#define LIDAR_LDS006            // ← đã bật sẵn
// #define LIDAR_YDLIDAR_X2
// #define LIDAR_CAMSENSE_X1
...
#elif defined(LIDAR_LDS006)
#define LIDAR_RANGE_MIN_M       0.12f     // bỏ điểm gần hơn 12 cm
#define LIDAR_RANGE_MAX_M       8.0f
#define LIDAR_ANGLE_CLOCKWISE   1         // KIỂM TRA ở mục 4.6
#define LDS006_MOTOR_CONTROL    1         // 1 = ESP32 điều tốc qua MOSFET
#define LDS006_TARGET_SPEED     22600
```

## 4. Làm

### 4.1. Nhận dạng dây của LDS-006

Lật LiDAR lên. Thường có **2 cụm dây**:

| Cụm | Số dây | Đi tới đâu |
|---|---|---|
| **Motor** | 2 dây | Lần theo dây: đi thẳng vào **motor nhỏ** cạnh dây curoa |
| **Dữ liệu** | 4 dây | Đi vào **mạch điện** của LiDAR: 5V, GND, TX (LiDAR gửi), RX (LiDAR nhận) |

Màu dây mỗi máy một khác. Một số máy: **đỏ = 5V**, **đen = GND**. Hai dây còn lại là TX và RX.
**Không chắc thì hỏi lại kèm ảnh chụp rõ đầu dây và mạch.**

> **Không biết dây nào là TX, dây nào là RX?** Không sao. Mục 4.2 có điện trở 1 kΩ trên cả hai dây,
> nên cắm ngược cũng không hỏng gì. Mục 4.5 sẽ thử: không có dữ liệu thì **đổi chỗ 2 dây** này.

### 4.2. Đấu nối (rút USB ESP32 ra trước)

```
                 ESP32 DevKit
                ┌───────────┐
   LiDAR TX ─1k─┤ GPIO 16   │
   LiDAR RX ─1k─┤ GPIO 17   │
                │           │
                │ GPIO 15 ──┼─220Ω─┬──► G  (MOSFET)
                │           │     10k
                │       GND ┼──────┴──► S  (MOSFET)
                │           │
                │  VIN (5V) ┼───┬──► LiDAR 5V
                │           │   └──► Motor dây 1 ──┐
                │       GND ┼──► LiDAR GND         │  diode 1N5819:
                └───────────┘   Motor dây 2 ──► D  │  vạch trắng (catốt) về phía 5V,
                                (MOSFET)           │  nối song song với motor
```

Từng dây:

| Từ | Tới | Ghi chú |
|---|---|---|
| LiDAR **5V** | ESP32 **VIN** | VIN là 5 V lấy từ cổng USB của ESP32 |
| LiDAR **GND** | ESP32 **GND** | |
| LiDAR **TX** | điện trở 1 kΩ → **GPIO 16** | ESP32 nghe |
| LiDAR **RX** | điện trở 1 kΩ → **GPIO 17** | ESP32 gửi `startlds$` |
| Motor dây 1 | ESP32 **VIN** (5 V) | |
| Motor dây 2 | MOSFET chân **D** (drain) | |
| MOSFET chân **S** (source) | ESP32 **GND** | |
| MOSFET chân **G** (gate) | điện trở 220 Ω → **GPIO 15** | |
| MOSFET chân **G** | điện trở 10 kΩ → **GND** | giữ motor **tắt** lúc ESP32 đang khởi động |
| Diode 1N5819 | song song với motor: **vạch trắng về phía 5 V** | |

**IRLZ44N nhìn từ mặt có chữ, chân chỉ xuống: trái → phải là G, D, S.** Module MOSFET thì đọc chữ in
trên module (thường ghi `PWM/SIG`, `VIN+/-`, `OUT+/-`). Khi đó chân PWM nối GPIO 15, OUT nối motor.

**Kiểm tra trước khi cắm USB** (đồng hồ ở thang thông mạch, [Phụ lục B](phu_luc_b_ky_nang_co_ban.md)):

- [ ] VIN và GND **không** kêu (không chập)
- [ ] GPIO 15 và GND **không** kêu

### 4.3. Nguồn: cắm USB vào đâu

* **Ngồi bàn, xem log:** cắm ESP32 vào laptop. Một số cổng USB laptop yếu: nếu ESP32 cứ khởi động lại
  khi LiDAR quay (log in lại `[MAIN] ESP32 2WD AMR ...`), cắm qua **hub USB có nguồn riêng**, hoặc
  dùng sạc dự phòng.
* **Đi vẽ bản đồ (Buổi 06):** cắm ESP32 vào **sạc dự phòng**. Cả cụm không cần dây nối laptop nữa,
  dữ liệu đi qua Wi-Fi.

### 4.4. Nạp firmware

`LIDAR_LDS006` đã bật sẵn trong `robot_config.h`. Lấy bản mới nhất rồi nạp như Buổi 02:

```bash
cd ~/esp32-4wd-amr-ros2-humble && git pull
```

```bash
cd firmware_esp32 && pio run -t upload && pio device monitor
```

Nhấn nút **EN** trên board để xem log từ đầu.

### 4.5. Đọc log: LiDAR có quay, có dữ liệu chưa

Lúc khởi động phải thấy:

```
[LIDAR] LDS-006 @ 115200 baud, gui "startlds$"; motor quet: ESP32 dieu toc qua MOSFET
[LIDAR] PWM motor GPIO15 20000 Hz, giu speed ~22600
```

Và **LiDAR bắt đầu quay**. Vài giây sau, dòng `[STAT]` thứ hai:

```
lidar=OK 4.3Hz valid=310 sent=52 sendErr=0 decErr=0 lspd=22580 lduty=0.31
```

| Mục | Nghĩa | Tốt |
|---|---|---|
| `lidar=OK` | đang nhận điểm đo | `OK` |
| `4.3Hz` | số vòng quét mỗi giây | khoảng 4–5 |
| `valid` | số tia (trên 360) đo được ở vòng gần nhất | vài trăm trong phòng |
| `decErr` | số gói hỏng (sai tổng kiểm) | tăng rất chậm hoặc đứng yên |
| `lspd` | tốc độ LiDAR tự báo | **21500–23750**, quanh 22600 |
| `lduty` | duty PWM ESP32 đang cấp cho motor | thường 0,25–0,45 |

Nếu chưa được, đi theo bảng dưới **từ trên xuống**:

| Thấy | Nghĩa là | Làm |
|---|---|---|
| LiDAR **không quay** | Motor không có điện | Kiểm tra dây motor, MOSFET (đúng chân G-D-S?), dây VIN |
| Quay, nhưng `lspd=0` và log báo `Chua nhan duoc du lieu` | ESP32 không nhận được byte nào | **Đổi chỗ 2 dây TX/RX** (mục 4.1). Vẫn không được: kiểm tra GND chung |
| `lspd` có số nhưng `lidar=--`, log báo `Motor quet sai toc do` | Có gói, nhưng toàn gói "sai tốc độ" | Xem `lduty`: kẹt ở **0,80** = motor yếu (dây curoa trượt, nguồn yếu). Kẹt ở **0,10** = quay quá nhanh ngay cả khi duty thấp, kiểm tra MOSFET có bị chập D–S không |
| `decErr` tăng nhanh (hàng trăm mỗi giây) | Nhiễu trên dây | Dây ngắn lại, xoắn TX với GND |

### 4.6. Xem trên RViz và kiểm tra hướng

Đặt LiDAR **nằm phẳng** trên bàn. Terminal 1:

```bash
ros2 launch amr_bringup bringup.launch.py
```

Log `lidar_bridge` phải có `Nhận LiDAR LDS-006 từ 192.168.x.x: 360 tia, 4.3 Hz`. RViz (Fixed Frame
`odom`) hiện xe 3D và **các chấm đỏ** bao quanh: đó là tường, đồ đạc trong phòng.

Mô hình xe trên RViz có **trục đỏ = phía trước**. Ta cần biết phía nào của LiDAR thật là "phía trước"
theo dữ liệu, rồi đánh dấu lại:

1. **Tìm phía trước:** đặt một hộp cách LiDAR khoảng 50 cm, xoay LiDAR (hoặc dời hộp) tới khi cụm chấm
   của hộp nằm **đúng trên trục đỏ**, phía trước xe 3D. Dán **mũi tên băng dính** trên LiDAR chỉ về
   phía hộp. Đó là **phía trước** của LiDAR từ giờ trở đi.
2. **Kiểm tra trái/phải:** dời hộp sang **bên trái** mũi tên (nhìn từ trên xuống, xoay 90° ngược
   chiều kim đồng hồ). Cụm chấm phải sang **bên trái** xe 3D (phía trục xanh lá).

| Thấy | Sửa |
|---|---|
| Hộp bên trái hiện bên **trái** | Đúng, không sửa gì |
| Hộp bên trái hiện bên **phải** | Bị lật gương: đổi `LIDAR_ANGLE_CLOCKWISE` từ `1` thành `0`, nạp lại, làm lại từ bước 1 |

3. **Khoảng cách:** đặt hộp cách tâm LiDAR **đúng 1 m** (đo bằng thước). Trên RViz bấm nút
   **Measure** trên thanh công cụ, nhấp từ tâm xe tới cụm chấm của hộp: phải khoảng **1 m**. Nếu ra
   khoảng **10 cm** hoặc **10 m**, đơn vị bị sai: gửi log cho mình.

> Lúc này **không cần** sửa `LIDAR_YAW_OFFSET_DEG`: mũi tên băng dính chính là phía trước. Khi lắp lên
> xe (Buổi 12), chỉ cần quay mũi tên về phía mũi xe.

### 4.7. Thử nghiệm nhỏ để hiểu

1. Đưa tay lại gần LiDAR: chấm đỏ của tay xuất hiện. Đưa gần hơn 12 cm: chấm biến mất, vì
   `LIDAR_RANGE_MIN_M = 0.12`.
2. Đặt một chiếc gương hoặc tấm kính: tia đi xuyên hoặc bật đi, chỗ đó **không có chấm**. SLAM cũng sẽ
   "không thấy" những vật này.
3. Lấy tay hãm nhẹ đầu quay: `lspd` tụt, `lduty` tăng lên để bù. Đó chính là bộ điều tốc đang làm
   việc.

## 5. Kiểm tra cuối buổi

- [ ] LiDAR quay đều; `[STAT]` có `lidar=OK`, `lspd` trong khoảng 21500–23750
- [ ] `ros2 topic hz /scan` khoảng 4–5 Hz
- [ ] Đã dán mũi tên "phía trước" trên LiDAR
- [ ] Vật bên **trái** mũi tên hiện bên **trái** xe 3D
- [ ] Khoảng cách 1 m đo trên RViz khớp thực tế
- [ ] Giải thích được: vì sao phải có MOSFET, và ESP32 dùng con số nào để giữ tốc độ quay

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| ESP32 khởi động lại liên tục khi LiDAR bắt đầu quay | Nguồn USB yếu: dùng hub có nguồn hoặc sạc dự phòng (mục 4.3) |
| MOSFET nóng | Dùng nhầm loại không phải logic-level (IRF520): đổi IRLZ44N / D4184 |
| LiDAR quay ngay cả khi rút GPIO 15 | Thiếu điện trở 10 kΩ G–GND, hoặc MOSFET chập |
| `lidar=OK` nhưng laptop không có `/scan` | Tường lửa: `sudo ufw allow 8889/udp` |
| Log bridge `Stamp ESP32 lệch ...` | Đồng hồ chưa đồng bộ xong, bridge tự dùng giờ laptop, vẫn chạy được |
| Scan nhấp nháy, nhiều tia trống | Kính, gương, đồ đen bóng: bình thường |
| Mọi thứ khớp nhưng hình bị **xoay** một góc | Mũi tên băng dính chưa đúng phía trước: làm lại 4.6 bước 1 |

> **Lưu ý trung thực:** LDS-006 không có tài liệu chính thức. Driver viết theo thông tin cộng đồng
> đã dịch ngược, và đã được kiểm tra bằng 8 test tự động với gói dữ liệu đúng định dạng đó, **nhưng
> chưa chạy trên một con LDS-006 thật**. Nếu máy bạn khác (không quay, không có dữ liệu sau khi đã đổi
> TX/RX), gửi mình **ảnh dây**, **log khởi động** và **2 dòng `[STAT]`**.

## 7. Ghi vào sổ tay

`LIDAR_ANGLE_CLOCKWISE` cuối cùng; `lspd` và `lduty` khi chạy ổn định; màu dây TX/RX/5V/GND và 2 dây
motor của LiDAR bạn.

**Buổi sau:** [Buổi 06 — Vẽ bản đồ cầm tay (SLAM, chưa cần động cơ)](buoi06_slam_cam_tay.md)
