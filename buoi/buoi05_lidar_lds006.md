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
| **Sạc dự phòng USB** (cổng ra ≥ 1 A) | **Bắt buộc**: nguồn 5 V riêng cho LiDAR (nhãn LiDAR ghi **5 V, 0,43–0,44 A**, cổng USB laptop không đủ cho cả ESP32 + LiDAR) |
| **Module USB ra chân** (USB-A đực có 2 chân +5V/GND), hoặc một cáp USB cũ cắt đầu | để lấy 5 V từ sạc dự phòng ra breadboard |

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
| Dữ liệu | Gói **22 byte**, mỗi gói 4 điểm đo cách nhau 1°, 90 gói một vòng | `lib/amr_core/src/amr_lds006.cpp` (10 test tự động) |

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

Lật LiDAR lên. Có **2 cụm dây**:

| Cụm | Số dây | Màu (LDS-006 thường gặp) | Đi tới đâu |
|---|---|---|---|
| **Motor** | 2 dây mảnh, tách riêng | **đỏ + đen** | Đi vào **motor nhỏ** ở phần đuôi, cạnh puly dây curoa |
| **Dữ liệu** | 4 dây xoắn vào nhau | **đỏ, đen, xanh lá, xanh dương** | Đi vào **mạch điện** của LiDAR |

Trong cụm 4 dây: **đỏ = 5V**, **đen = GND**, còn **xanh lá** và **xanh dương** là TX (LiDAR gửi) và RX
(LiDAR nhận), chưa biết dây nào là dây nào.

**Kiểm tra lại bằng đồng hồ vạn năng** (thang Ω, LiDAR chưa cấp điện): đo giữa đỏ và đen của **cụm
2 dây motor** phải ra **vài Ω tới vài chục Ω** (cuộn dây motor). Nếu ra vậy thì đúng là dây motor.

> **Không biết xanh lá hay xanh dương là TX?** Không sao. Mục 4.2 có điện trở 1 kΩ trên cả hai dây,
> nên cắm ngược cũng không hỏng gì. Mục 4.5 sẽ thử: không có dữ liệu thì **tắt điện, đổi chỗ 2 dây** này.
>
> Riêng với chân dự án dùng (GPIO 13 nghe, GPIO 12 gửi) có thêm một dấu hiệu: nếu cắm ngược, TX của
> LiDAR rơi vào **GPIO 12** và ESP32 thường **không khởi động** (log lặp `flash read err`). Không hỏng
> gì, chỉ cần đổi chỗ 2 dây xanh. Lý do ở mục 6.

### 4.2. Đấu nối (rút hết USB ra trước)

Ý tưởng: LiDAR ăn **0,44 A**, nên lấy điện từ **sạc dự phòng** qua một **thanh 5 V** trên breadboard.
ESP32 chỉ gửi/nhận tín hiệu và bật tắt MOSFET. **GND của tất cả phải nối chung.**

```
  Sạc dự phòng ──USB──► module USB ra chân
                          +5V ──────────► thanh (+) breadboard ── "5V"
                          GND ──────────► thanh (−) breadboard ── "GND chung"

  LiDAR cụm 4 dây:                      ESP32 DevKit
    đỏ   ─────────── 5V                ┌──────────────┐
    đen  ─────────── GND chung ────────┤ GND          │
    xanh lá  ── 1kΩ ───────────────────┤ GPIO 13 (D13)│  ESP32 nghe
    xanh dương ─ 1kΩ ──────────────────┤ GPIO 12 (D12)│  ESP32 gửi
                                       │              │
  LiDAR cụm 2 dây motor:               │ GPIO 15 ──220Ω──┬──► G ┐
    đỏ  ─────────── 5V                 └──────────────┘ 10kΩ    │ MOSFET
    đen ─────────────────────────────────────────────── │ ──► D ┤ IRLZ44N
                                       GND chung ───────┴──► S ┘

  Diode 1N5819 song song với motor: vạch trắng (catốt) về phía đỏ (5V), đầu kia về phía đen
```

Từng dây:

| Từ | Tới | Ghi chú |
|---|---|---|
| Module USB **+5V** | thanh **(+)** breadboard | từ đây gọi là "5V" |
| Module USB **GND** | thanh **(−)** breadboard | từ đây gọi là "GND chung" |
| ESP32 **GND** | GND chung | **bắt buộc**, thiếu dây này tín hiệu sai hết |
| Dữ liệu **đỏ** | 5V | |
| Dữ liệu **đen** | GND chung | |
| Dữ liệu **xanh lá** | điện trở 1 kΩ → **GPIO 13** (D13) | thử trước như TX của LiDAR: ESP32 nghe |
| Dữ liệu **xanh dương** | điện trở 1 kΩ → **GPIO 12** (D12) | thử trước như RX của LiDAR: ESP32 gửi `startlds$` |
| Motor **đỏ** | 5V | |
| Motor **đen** | MOSFET chân **D** (drain) | |
| MOSFET chân **S** (source) | GND chung | |
| MOSFET chân **G** (gate) | điện trở 220 Ω → **GPIO 15** | |
| MOSFET chân **G** | điện trở 10 kΩ → GND chung | giữ motor **tắt** lúc ESP32 đang khởi động |
| Diode 1N5819 | nối giữa motor đỏ và motor đen, **vạch trắng về phía đỏ** | chống xung ngược |

Trên DevKit 30 chân, **D12** và **D13** nằm cạnh nhau ở hàng chân bên có **D14**, gần đầu cổng USB. Luôn
đọc chữ in trên board. Muốn đổi sang chân khác: sửa `PIN_LIDAR_RX` / `PIN_LIDAR_TX` trong
`firmware_esp32/include/pinout.h` rồi nạp lại (UART của ESP32 gán được vào hầu hết các chân).

**IRLZ44N nhìn từ mặt có chữ, chân chỉ xuống: trái → phải là G, D, S.** Module MOSFET thì đọc chữ in
trên module (thường ghi `PWM/SIG`, `VIN+/-`, `OUT+/-`): chân PWM nối GPIO 15, VIN+/− nối 5V/GND chung,
OUT+/− nối motor đỏ/đen.

**Không** nối 5V của sạc dự phòng vào chân **3V3** của ESP32.

**Kiểm tra trước khi cắm điện** (đồng hồ ở thang thông mạch, [Phụ lục B](phu_luc_b_ky_nang_co_ban.md)):

- [ ] 5V và GND chung **không** kêu (không chập)
- [ ] GPIO 15 và GND chung **không** kêu
- [ ] GND của ESP32 và GND chung **có** kêu (đã nối chung)

#### Mới có ESP32 + LiDAR? Thử tạm, chưa cần MOSFET, điện trở, sạc dự phòng

Chỉ cần thêm **dây cắm (jumper) cái–cái** và cáp USB. Lấy điện từ laptop qua ESP32.

```
  LiDAR cụm 4 dây:                ESP32 DevKit
    đỏ ─────────────────────────── VIN   (5 V từ USB laptop)
    đen ────────────────────────── GND
    xanh lá ────────────────────── D13   (ESP32 nghe)
    xanh dương ─────────────────── D12   (ESP32 gửi)
  LiDAR cụm 2 dây motor:
    đen ────────────────────────── GND   (chân GND thứ hai, hoặc chung)
    đỏ  ───────── để TRỐNG lúc đầu, bước 3 mới cắm vào 3V3 rồi thử VIN
```

1. **Rút USB, đấu cụm 4 dây** như hình, **chưa** cắm dây đỏ của motor. Không có điện trở 1 kΩ thì nối
   thẳng: tín hiệu LDS-006 thường là 3,3 V. Có đồng hồ vạn năng thì đo trước: cấp điện đỏ/đen, đo xanh
   lá và xanh dương so với đen, **không** dây nào được quá 3,6 V.
2. **Cắm USB, nạp `lds006_test`** (cuối mục 4.5: PROJECT TASKS → lds006_test → Upload and Monitor).
   * ESP32 không khởi động (lặp `flash read err`) → 2 dây xanh bị ngược: rút USB, đổi chỗ xanh lá và
     xanh dương.
   * Bấm `$`. Thấy `Che do DUNG YEN ... khoang cach ... mm`, đưa tay trước LiDAR thì số thay đổi →
     **dây dữ liệu đã đúng**. (Có máy không hỗ trợ chế độ này: không thấy thì cứ sang bước 3.)
   * Bấm `s` mà vẫn `KHONG nhan duoc byte nao` → rút USB, đổi chỗ 2 dây xanh, thử lại.
3. **Thử cấp điện thẳng cho motor.** Rút USB, cắm dây **đỏ motor vào 3V3**, cắm USB lại, xem chữ sau
   `speed=`:
   * `vua` và `diem` vài trăm: **dùng được luôn**, sang bước 4.
   * `CHAM`: rút USB, chuyển dây đỏ motor sang **VIN** (5 V), thử lại.
   * 3V3 thì `CHAM` mà VIN thì `NHANH`: điện áp cố định không vừa, phải chờ MOSFET để ESP32 điều tốc.
   * ESP32 tự khởi động lại khi motor quay: motor ăn quá dòng của chân 3V3, chuyển sang VIN.
4. **Chạy firmware chính không MOSFET:** trong `firmware_esp32/include/robot_config.h` sửa
   `#define LDS006_MOTOR_CONTROL    1` thành `0`, rồi PROJECT TASKS → esp32dev → Upload and Monitor, và
   làm tiếp từ mục 4.5. Vẽ bản đồ cầm tay (Buổi 06) được luôn, ESP32 vẫn cắm USB vào laptop.

Cách này chỉ để **thử sớm**: không có điện trở bảo vệ, không giữ tốc độ khi pin/USB yếu đi, và cổng USB
laptop có thể không đủ dòng khi motor + Wi-Fi cùng chạy. Khi mua đủ linh kiện thì đấu lại theo đầu mục
4.2 và đặt lại `LDS006_MOTOR_CONTROL 1`.

### 4.3. Thứ tự cắm điện

* **Ngồi bàn, xem log:** cắm ESP32 vào **laptop** (để nạp và đọc log), cắm module USB vào **sạc dự
  phòng** (để nuôi LiDAR). Hai nguồn, chung GND.
* **Đi vẽ bản đồ (Buổi 06):** rút cáp laptop ra, nối thêm 1 dây từ **5V** breadboard sang chân **VIN**
  của ESP32. Cả cụm chạy bằng một sạc dự phòng, dữ liệu đi qua Wi-Fi. Đừng nối dây VIN khi đang cắm cáp
  laptop.

Nếu ESP32 cứ khởi động lại khi LiDAR bắt đầu quay (log in lại `[MAIN] ESP32 2WD AMR ...`), sạc dự
phòng yếu hoặc đang ở chế độ "dòng thấp": dùng cổng 2 A, hoặc cục sạc điện thoại 5 V/2 A.

### 4.4. Nạp firmware

`LIDAR_LDS006` đã bật sẵn trong `robot_config.h`. Lấy bản mới nhất: trong terminal của VS Code
(**Terminal → New Terminal**):

```bash
cd ~/esp32-4wd-amr-ros2-humble && git pull
```

**Nạp bằng VS Code** (đã cài extension PlatformIO IDE, Buổi 01 mục 4.6):

1. **File → Open Folder…** → chọn thư mục `firmware_esp32` (đúng thư mục có file `platformio.ini`,
   không phải thư mục cha). Lần đầu chờ PlatformIO tải xong (thanh dưới cùng hết chữ "Loading").
2. Bấm biểu tượng **đầu người ngoài hành tinh** (PlatformIO) ở thanh bên trái → mục **PROJECT TASKS**.
   Mỗi "env" trong `platformio.ini` là một thư mục:
   * **esp32dev**: firmware chính (Wi-Fi, micro-ROS, LiDAR);
   * **lds006_test**: chương trình thử riêng LiDAR (cuối mục 4.5);
   * **native**: unit test trên laptop.
3. Mở **esp32dev → General → Upload and Monitor**. Lúc nạp không mở Serial Monitor nào khác (cổng sẽ bị
   chiếm, nạp báo `FAILED`).
4. Log hiện trong khung **Terminal** ở dưới. Nhấn nút **EN** trên board để xem từ đầu. Thoát monitor:
   bấm vào khung terminal rồi **Ctrl+C**, hoặc biểu tượng thùng rác.

Dòng lệnh tương đương (nếu thích gõ):

```bash
cd firmware_esp32 && pio run -e esp32dev -t upload && pio device monitor
```

> **Nên làm một lần trước khi đấu dây: khoá điện áp flash 3,3 V.** GPIO 12 là chân "strapping" (mục 6):
> lúc bật nguồn, nếu nó bị kéo cao, ESP32 chọn nhầm điện áp flash và không khởi động. Ghi eFuse sau đây
> làm ESP32 **bỏ qua** GPIO 12 lúc khởi động, từ đó dùng GPIO 12 thoải mái.
>
> * Chỉ làm với board **ESP32-WROOM-32** (32, 32D, 32E, 32U: đọc chữ trên nắp kim loại). Các module này
>   dùng flash 3,3 V nên đây chính là giá trị đúng. **Không** làm với WROVER.
> * eFuse là "cầu chì" trong chip: **ghi một lần, không xoá được**. Board vẫn nạp và chạy mọi firmware
>   bình thường.
> * Rút hết dây LiDAR khỏi ESP32, chỉ cắm USB. Trong terminal VS Code (Linux; Windows thay
>   `/dev/ttyUSB0` bằng `COM3`... đúng cổng của bạn, `~/.platformio` bằng `%USERPROFILE%\.platformio`):
>
> ```bash
> ~/.platformio/penv/bin/python ~/.platformio/packages/tool-esptoolpy/espefuse.py --port /dev/ttyUSB0 summary
> ```
>
> Tìm dòng `Flash voltage (VDD_SDIO)`. Nếu đã ghi "3.3V ... set by efuse" thì thôi. Nếu chưa:
>
> ```bash
> ~/.platformio/penv/bin/python ~/.platformio/packages/tool-esptoolpy/espefuse.py --port /dev/ttyUSB0 set_flash_voltage 3.3V
> ```
>
> Chương trình hỏi lại: gõ đúng `BURN` (chữ in hoa) rồi Enter. Xong nạp firmware như trên.
>
> Không muốn ghi eFuse? Vẫn chạy được trong đa số trường hợp. Nếu ESP32 không khởi động khi đã cắm
> LiDAR, xem mục 6.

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
| LiDAR **không quay** | Motor không có điện | Sạc dự phòng có bật không; dây motor; MOSFET đúng chân G-D-S? Đo áp giữa 5V và GND chung: phải ~5 V |
| Quay, nhưng `lspd=0` và log báo `Chua nhan duoc du lieu` | ESP32 không nhận được byte nào | **Tắt điện, đổi chỗ 2 dây xanh** (mục 4.1). Vẫn không được: kiểm tra GND chung |
| `lspd` có số nhưng `lidar=--`, log báo `Motor quet sai toc do` | Có gói, nhưng toàn gói "sai tốc độ" | Xem `lduty`: kẹt ở **0,80** = motor yếu (dây curoa trượt, nguồn yếu). Kẹt ở **0,10** = quay quá nhanh ngay cả khi duty thấp, kiểm tra MOSFET có bị chập D–S không |
| `decErr` tăng nhanh (hàng trăm mỗi giây) | Nhiễu trên dây | Dây ngắn lại, xoắn TX với GND |

#### Vẫn chưa ra? Thử riêng LiDAR bằng chương trình test

Firmware chính làm nhiều việc cùng lúc (Wi-Fi, micro-ROS, LiDAR). Khi LiDAR không chạy, nên thử nó
**một mình**. Dự án có sẵn chương trình test chỉ dùng **ESP32 + LiDAR + MOSFET**: không Wi-Fi, không
laptop ROS. Nó được chuyển từ driver STM32 của
[Aluminum-z/Laser-Radar-LDS-006-Drive-Test](https://github.com/Aluminum-z/Laser-Radar-LDS-006-Drive-Test).
Bản gốc vẽ điểm lên màn LCD; bản ESP32 in số liệu ra Serial. Chân đấu **giữ nguyên** như mục 4.2.

Trong VS Code: thanh PlatformIO bên trái → **PROJECT TASKS → lds006_test → General → Upload and
Monitor**. Hoặc gõ trong terminal:

```bash
cd ~/esp32-4wd-amr-ros2-humble/firmware_esp32 && pio run -e lds006_test -t upload && pio device monitor
```

Mỗi giây in một dòng. Khi chạy tốt:

```
[TEST] speed=22610 vua (can 21500..23750) duty=0.33 tu | goi=390/s sai_toc=12 loi_cs=0 | vong=40 4.3Hz | diem=318/360 | 0:845 90:1210 180:2310 270:640 | gan nhat 402 mm @87
```

| Mục | Nghĩa |
|---|---|
| `speed`, `duty` | như `lspd`, `lduty` của firmware chính; `CHAM` / `vua` / `NHANH` so với khoảng LiDAR chịu gửi điểm đo; `tu` = ESP32 tự điều tốc, `tay` = duty đặt bằng phím. Chưa có MOSFET (`LDS006_MOTOR_CONTROL 0`) thì hiện `motor tu cap dien` |
| `goi=…/s` | số gói 22 byte nhận đúng mỗi giây (quay đều thì khoảng 350–450) |
| `sai_toc` | tổng số gói `FB` (motor sai tốc độ). Tăng mãi = tốc độ chưa ổn |
| `0:` `90:` `180:` `270:` | khoảng cách (mm) ở 4 góc đó; `0` = không đo được |
| `gan nhat … @87` | điểm gần nhất và góc của nó: **đưa tay lại gần LiDAR**, số này phải giảm và góc chỉ đúng phía tay |

Gõ phím trong cửa sổ monitor (trong VS Code: **bấm chuột vào khung Terminal** đang hiện log trước, rồi gõ;
không cần Enter):

| Phím | Làm gì |
|---|---|
| `+` / `-` | tăng / giảm duty 0,05 (tự chuyển sang đặt tay): tìm duty mà `speed` vào khoảng 21500–23750 |
| `a` | bật / tắt tự điều tốc |
| `0` | dừng motor |
| `s` | gửi lại `startlds$` |
| `$` | gửi riêng 1 byte `$`: lệnh khởi động của bản STM32 |
| `d` | in đủ 360 dòng `goc,mm,phan_xa` (chép vào Excel để vẽ) |
| `h` | in 64 byte thô nhận được: gói đúng bắt đầu bằng `FA` |

Dòng báo lỗi và cách hiểu:

| Dòng in ra | Nghĩa | Làm |
|---|---|---|
| `KHONG nhan duoc byte nao` | dây data chưa tới ESP32 | đảo 2 dây xanh (mục 4.1), kiểm tra GND chung, rồi bấm `s` |
| `Che do DUNG YEN (0x5A 0xA5): khoang cach … mm` | **đường truyền đã tốt**; LiDAR chưa quay nên chỉ đo 1 điểm phía trước | cho motor quay: bấm `a` hoặc `+` |
| `Nhan … byte/s nhung khong ra goi 22 byte` | có byte nhưng sai định dạng | bấm `h` xem byte thô; không thấy `FA` nào thì kiểm tra lại GND và dây |
| `speed` dưới 21500 dù `duty` đã 0,80 | motor yếu | nguồn 5 V của motor, dây curoa |

Ghi lại `duty` khi `speed` ổn định. Thử xong thì nạp lại firmware chính: **PROJECT TASKS → esp32dev →
Upload and Monitor**, hoặc:

```bash
pio run -e esp32dev -t upload
```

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
| **Cắm LiDAR vào thì ESP32 không khởi động**: log lặp `flash read err, 1000` / `ets_main.c 371`, hoặc không in gì; rút dây GPIO 12 thì chạy | **GPIO 12 bị kéo cao lúc bật nguồn.** ESP32 đọc chân này đúng lúc khởi động để chọn điện áp flash (chân *strapping*): thấp = 3,3 V (đúng), cao = 1,8 V (flash không chạy). Nguyên nhân: (1) cắm ngược, TX của LiDAR (luôn ở mức cao) đang vào GPIO 12 → tắt điện, đổi chỗ 2 dây xanh; (2) đã đúng dây nhưng chân RX của LiDAR có điện trở kéo lên → **ghi eFuse 3,3 V** (hộp ở mục 4.4), sửa dứt điểm. Tạm thời: rút dây ở GPIO 12, nhấn EN, cắm lại |
| Nạp firmware báo lỗi (`Failed to connect`, `flash read err`) khi đang cắm LiDAR | Cùng lý do trên: rút dây GPIO 12 khi nạp, hoặc ghi eFuse 3,3 V |
| ESP32 khởi động lại liên tục khi LiDAR bắt đầu quay | Đang nuôi LiDAR bằng cổng USB laptop/VIN khi cắm laptop: chuyển LiDAR sang sạc dự phòng (mục 4.2–4.3); sạc dự phòng yếu thì dùng cổng 2 A |
| MOSFET nóng | Dùng nhầm loại không phải logic-level (IRF520): đổi IRLZ44N / D4184 |
| LiDAR quay ngay cả khi rút GPIO 15 | Thiếu điện trở 10 kΩ G–GND, hoặc MOSFET chập |
| `lidar=OK` nhưng laptop không có `/scan` | Tường lửa: `sudo ufw allow 8889/udp` |
| Log bridge `Stamp ESP32 lệch ...` | Đồng hồ chưa đồng bộ xong, bridge tự dùng giờ laptop, vẫn chạy được |
| Scan nhấp nháy, nhiều tia trống | Kính, gương, đồ đen bóng: bình thường |
| Mọi thứ khớp nhưng hình bị **xoay** một góc | Mũi tên băng dính chưa đúng phía trước: làm lại 4.6 bước 1 |

> **Lưu ý trung thực:** LDS-006 không có tài liệu chính thức. Driver viết theo thông tin cộng đồng
> đã dịch ngược, và đã được kiểm tra bằng 10 test tự động với gói dữ liệu đúng định dạng đó, **nhưng
> chưa chạy trên một con LDS-006 thật**. Nếu máy bạn khác (không quay, không có dữ liệu sau khi đã đổi
> TX/RX), chạy chương trình test ở cuối mục 4.5 rồi gửi mình **ảnh dây**, **log khởi động**,
> **2 dòng `[STAT]`** và vài dòng `[TEST]`.

## 7. Ghi vào sổ tay

`LIDAR_ANGLE_CLOCKWISE` cuối cùng; `lspd` và `lduty` khi chạy ổn định; màu dây TX/RX/5V/GND và 2 dây
motor của LiDAR bạn.

**Buổi sau:** [Buổi 06 — Vẽ bản đồ cầm tay (SLAM, chưa cần động cơ)](buoi06_slam_cam_tay.md)
