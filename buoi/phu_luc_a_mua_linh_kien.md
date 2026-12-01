# Phụ lục A — Mua linh kiện

Đặt hàng **trong lúc làm Giai đoạn A** (Buổi 01–04), để khi xong Buổi 04 là có hàng cho Buổi 07.

Mỗi món ghi: **thông số bắt buộc**, **vì sao**, **dễ mua nhầm cái gì**, và **lỡ mua khác thì sửa ở
đâu**. Từ khoá trong ngoặc kép dùng để tìm trên các sàn thương mại điện tử hoặc cửa hàng linh kiện.

## A.1. Bảng tổng hợp

| # | Món | SL | Ghi chú nhanh |
|---|---|---|---|
| 1 | ESP32 DevKit V1 (ESP32-WROOM-32) | 1 (+1 dự phòng) | **không** mua WROVER, S2, S3, C3 |
| 2 | Motor JGA25-370 **12 V có encoder** | 2 | tỉ số 1:34; encoder Hall 11 xung, chạy được 3,3 V |
| 3 | Gá motor JGA25 | 2 | kèm ốc M3 ngắn |
| 4 | Bánh xe Ø65 mm + khớp nối cho trục 4 mm | 2 | |
| 5 | Bánh mắt trâu bi thép, loại thấp | 1 | kèm long đen hoặc cột ngắn để chêm |
| 6 | Module driver **TB6612FNG** | 1 (+1) | **không** dùng DRV8833 |
| 7 | LiDAR **LDS-006** (đã có) hoặc **YDLIDAR X2 / X2L** hoặc **Camsense X1** | 1 | **không** mua X3, X4, G2... LDS-006 cần thêm mục 7b |
| 7b | Cho LDS-006: MOSFET **IRLZ44N** (hoặc module D4184/AOD4184 ghi 3.3V); điện trở 220 Ω, 10 kΩ, 1 kΩ ×2; diode 1N5819; sạc dự phòng USB | mỗi thứ 1 (+1) | **không** dùng module IRF520 |
| 8 | Pin **LiPo 3S** 11,1 V 1500–2200 mAh, ≥ 20C | 1 | giắc XT60 |
| 9 | Sạc cân bằng cho LiPo 3S | 1 | |
| 10 | Còi báo pin yếu LiPo có màn hình | 1 | |
| 11 | Túi chống cháy LiPo | 1 | |
| 12 | Mạch hạ áp **LM2596** (chỉnh được) | 2 (+1) | một cái 5 V, một cái 3,3 V |
| 13 | Cầu chì 5 A + đế | 1 bộ (+ vài cầu chì dự phòng) | |
| 14 | Công tắc ≥ 5 A | 1 | |
| 15 | Giắc XT60 đực–cái | 2 cặp | 1 cặp để dùng, 1 cặp để giữ chân khi hàn |
| 16 | Cút nối nhanh Wago 221-5 (hoặc cầu đấu) | 4–6 | điểm +12 V và GND chung |
| 17 | Tụ hoá 470 µF/25 V, 1000 µF/10 V (hoặc 16 V), 100 µF/10 V; tụ gốm 100 nF | 1 + 1 + 1; 4 | |
| 18 | Dây silicone AWG18–20 đỏ, đen | mỗi màu 1–2 m | đường nguồn |
| 19 | Dây dupont đực–cái, cái–cái 20 cm | mỗi loại 1 bó | tín hiệu |
| 20 | Ống co nhiệt nhiều cỡ, dây rút, băng keo điện, băng dán gai (velcro) | 1 bộ | |
| 21 | Tấm mica/nhựa/gỗ ép 3–5 mm (hoặc khung 2 tầng cho motor 25 mm) | 2 tấm | |
| 22 | Cột đồng M3 cao 40–50 mm; cột ngắn 10 mm; hộp ốc + đai ốc + long đen M3 | 4–6; vài cái; 1 hộp | |
| 23 | Breadboard mini hoặc **đế mở rộng ESP32 30 chân** | 1 | giữ ESP32 chắc chắn |

Dụng cụ ở mục A.6.

## A.2. Mạch điều khiển

### ESP32 DevKit V1 — "ESP32 DevKit V1 ESP32-WROOM-32 30 chân"

* **Bắt buộc:** chip **ESP32** đời đầu (2 lõi), module **ESP32-WROOM-32** (hoặc 32D, 32E, 32U).
* **Không mua:**
  * **ESP32-WROVER**: module này dùng GPIO 16, 17 cho bộ nhớ PSRAM, **trùng chân PWMB, STBY** (GPIO 16, 17) của dự án.
  * **ESP32-S2, S3, C3, C6**: chip khác, chân khác; firmware được cấu hình cho `esp32dev`.
* Cổng USB micro hay USB-C đều được; chip USB **CP2102** hay **CH340** đều được (Ubuntu có sẵn driver).
* Bản 30 chân hay 38 chân đều có đủ các chân dự án dùng, nhưng **vị trí chân khác nhau**: luôn đọc
  nhãn in trên board (D18, D19...) khi cắm dây.
* Mua **2 cái**: một cái dự phòng, rất có ích khi nghi board hỏng.

### Driver motor TB6612FNG — "module điều khiển động cơ TB6612FNG"

* 2 kênh, mỗi kênh **1,2 A liên tục**, 3,2 A đỉnh. Điện áp motor VM hoạt động tới **13,5 V**: pin 3S
  đầy 12,6 V vẫn trong giới hạn.
* Có chân **STBY** (dự án dùng GPIO 17).
* Module thường **chưa hàn chân header**: tự hàn (Phụ lục B).
* **Không mua DRV8833**: chỉ chịu tới 10,8 V, nhỏ hơn áp pin 3S.
* **Không khuyến khích L298N**: sụt áp khoảng 2 V, toả nhiệt nhiều. Dự án viết và thử cho TB6612.

## A.3. Truyền động

### Motor — "động cơ JGA25-370 12V có encoder"

* **Bắt buộc:**
  * điện áp **12 V** (khớp pin 3S);
  * **có encoder Hall** (6 dây: 2 dây motor + 4 dây encoder), **11 xung mỗi vòng motor**;
  * encoder chạy được ở **3,3 V** (hỏi người bán: "encoder cấp 3.3V được không?"). Chân ESP32 chỉ chịu
    3,3 V; encoder chỉ chạy 5 V thì phải thêm mạch chuyển mức, dự án không hướng dẫn phần đó.
* **Tỉ số truyền nên chọn 1:34** (khoảng 190 vòng/phút ở 12 V, không tải). Đây là số dự án dùng mặc định.
* **Lỡ mua tỉ số khác** (người bán ghi "1:21.3", "1:46.8"... hoặc "280 RPM", "130 RPM"), sửa trong
  `firmware_esp32/include/robot_config.h`:

  | Tham số | Công thức | Ví dụ tỉ số 1:34, 190 vòng/phút |
  |---|---|---|
  | `ENCODER_PPR` | 11 × tỉ số, làm tròn | 11 × 34 = **374** |
  | `MAX_WHEEL_SPEED_RAD_S` | 0,75 × (vòng/phút × 2π ÷ 60) | 0,75 × 19,9 ≈ **15** |

  Sai số nhỏ do làm tròn `ENCODER_PPR` sẽ được bù khi hiệu chỉnh bán kính bánh ở Buổi 11.
* **Motor 6 V**: dùng được với pin 3S nếu đặt `MOTOR_MAX_DUTY 0.5f` (chỉ cho tối đa 50% điện áp), nhưng
  nên mua đúng 12 V.

### Gá motor — "gá động cơ JGA25" / "giá đỡ motor 25mm"

Gá chữ L bắt vào mặt hộp số bằng ốc M3. Dùng **ốc ngắn đi kèm**: ốc dài có thể đâm vào bánh răng.

### Bánh xe và khớp nối — "bánh xe 65mm khớp nối lục giác trục 4mm"

* Trục ra của JGA25-370 là trục **4 mm có mặt vát (hình chữ D)**. Mua **khớp nối đúng 4 mm** và bánh
  lắp vừa khớp nối đó. Dễ nhất là mua **cùng bộ** với motor, hoặc hỏi người bán "bánh nào lắp vừa motor
  JGA25".
* Đường kính 65 mm là số mặc định của dự án (bán kính 32,5 mm). Bánh khác cỡ vẫn dùng được: đo và sửa
  `WHEEL_RADIUS_M` (Buổi 07).
* Lốp cao su, **2 bánh giống hệt nhau**.

### Bánh mắt trâu — "bánh xe mắt trâu bi thép"

* Loại **thấp** (tổng chiều cao khoảng 15–20 mm), bi thép (lăn trơn hơn bi nhựa).
* Mua kèm vài **long đen** và **cột đồng ngắn** để chêm cho xe nằm ngang (Buổi 07, mục 4.5).

## A.4. LiDAR — "LDS-006" / "YDLIDAR X2" / "Camsense X1"

| Loại | Ghi chú |
|---|---|
| **LDS-006** | LiDAR của robot hút bụi Ecovacs Deebot, rất rẻ (hàng tháo máy); khoảng 4–5 vòng/giây. **Không có tài liệu hãng**: firmware viết theo giao thức cộng đồng dịch ngược. Motor quét cần **MOSFET** để ESP32 điều tốc (Buổi 05). Mặc định của dự án |
| **YDLIDAR X2** hoặc **X2L** | hàng mới, dễ mua; khoảng 7 vòng/giây; tầm 0,1–8 m |
| **Camsense X1** | thường là linh kiện thay thế của robot hút bụi; rẻ hơn; khoảng 5 vòng/giây |

* Firmware chỉ được cấu hình sẵn cho **3 loại này** (chọn trong `robot_config.h`, Buổi 02).
* **MOSFET cho LDS-006:** phải là loại **logic-level** (mở hoàn toàn ở 3,3 V): IRLZ44N (chân cắm
  TO-220, dễ hàn) hoặc module "D4184 / AOD4184 MOSFET" có ghi hỗ trợ 3,3 V. Module **IRF520** bán rất
  nhiều nhưng cần 10 V ở chân G, với ESP32 nó gần như không dẫn.
* **Không mua** YDLIDAR X3, X4, G2, RPLIDAR... nếu không định tự sửa firmware: giao thức và tốc độ
  truyền khác.
* Cả ba loại chạy **5 V** (lấy từ mạch hạ áp 5 V) và gửi dữ liệu mức **3,3 V**. Với LDS-006 vẫn nối
  qua điện trở 1 kΩ cho an toàn, vì chưa có tài liệu khẳng định mức điện áp.

## A.5. Nguồn

### Pin — "pin LiPo 3S 2200mAh 20C XT60"

* **3S** (3 cell, danh định 11,1 V, đầy 12,6 V). **Không** dùng 4S (16,8 V vượt giới hạn TB6612).
* Dung lượng **1500–2200 mAh**: lớn hơn thì chạy lâu hơn nhưng nặng, to hơn. Kiểm tra kích thước vừa
  tầng dưới (Buổi 07).
* Hệ số xả **≥ 20C**, giắc nguồn **XT60**, dây cân bằng (đầu nhỏ 4 sợi cho 3S).

### Sạc — "sạc cân bằng LiPo 3S" (loại B3 đơn giản, hoặc loại có màn hình như iMAX B6)

**Bắt buộc là sạc cân bằng** (cắm vào dây cân bằng của pin). Sạc thường cho pin LiPo có thể gây cháy.

### Còi báo pin yếu — "còi báo pin LiPo 1-8S có màn hình"

Cắm vào dây cân bằng: hiển thị áp từng cell, kêu khi pin yếu. Đặt ngưỡng kêu **3,5 V/cell**.

### Túi chống cháy LiPo

Cất và sạc pin trong túi này.

### Mạch hạ áp — "mạch hạ áp LM2596 3A"

* Mua **2–3 module LM2596 chỉnh được**: một chỉnh ra **5,0 V** (ESP32 + LiDAR), một chỉnh ra **3,3 V**
  (encoder + logic TB6612). Bản **có màn hình hiển thị áp** thì tiện chỉnh hơn.
* README chính có nhắc Mini-360 cho 3,3 V; dùng 2 module LM2596 cho đồng bộ cũng được.
* **Không** dùng IC ổn áp tuyến tính (7805, AMS1117) để hạ trực tiếp từ 12 V: toả nhiệt rất lớn.
* Mạch mới mua thường để sẵn **áp cao**: **phải chỉnh trước** khi nối tải (Buổi 08).

### Cầu chì, công tắc, giắc

* **Cầu chì 5 A** + đế (loại ống 5×20 mm có đế bắt vít, hoặc loại lưỡi ô tô có đế). Mua thêm vài cầu
  chì dự phòng.
* **Công tắc** chịu **≥ 5 A** (công tắc bập bênh hoặc gạt).
* **Giắc XT60**: 2 cặp đực–cái. Giắc trên xe phải **khớp** giắc có sẵn trên pin (giắc trên pin thường
  là loại cái).

### Tụ điện

| Tụ | Đặt ở | Ghi chú |
|---|---|---|
| Hoá 470 µF, **≥ 25 V** | sát chân VM–GND của TB6612 | điện áp chịu đựng phải lớn hơn 12,6 V nhiều |
| Hoá 1000 µF, ≥ 10 V | đầu ra 5 V | |
| Hoá 100 µF, ≥ 10 V | đầu ra 3,3 V | |
| Gốm 100 nF (mã "104") | hàn giữa 2 cực **mỗi** motor | mua dư |

## A.6. Cơ khí và phụ kiện

* **Tấm đế:** 2 tấm mica 3–5 mm (nhiều cửa hàng cắt laser theo kích thước), hoặc gỗ ép, nhựa PVC. Hoặc
  mua khung xe 2 tầng **dành cho motor 25 mm** (khung cho motor TT màu vàng không vừa JGA25).
* **Cột đồng M3** cao 40–50 mm (4–6 cái), vài cột ngắn 10 mm, **hộp ốc M3** các cỡ 6–16 mm kèm đai ốc
  và long đen.
* **Đế mở rộng ESP32 30 chân** (có hàng chân hoặc cầu đấu vít): giữ ESP32 chắc, đấu dây gọn hơn
  breadboard. Phải khớp **đúng số chân và khoảng cách hàng chân** của board ESP32 bạn mua.
* Dây dupont, ống co nhiệt, dây rút, băng keo điện, **băng dán gai** (giữ pin).

## A.7. Dụng cụ

| Dụng cụ | Bắt buộc? | Dùng để |
|---|---|---|
| **Đồng hồ vạn năng số** | **Có** | Đo áp, kiểm tra chập (Buổi 07–09) |
| Mỏ hàn chỉnh nhiệt (≥ 60 W), thiếc có lõi nhựa thông, nhựa thông, giá đỡ | Có | Hàn giắc XT60, chân header |
| Kìm tuốt dây, kìm cắt, kìm mũi nhọn | Có | |
| Bộ tua vít nhỏ | Có | Chỉnh biến trở mạch hạ áp, bắt ốc |
| Thước kẹp, thước dây ≥ 1,5 m | Có | Đo kích thước (Buổi 07), hiệu chỉnh odometry (Buổi 11) |
| Súng bắn keo nến | Nên có | Giữ dây dupont khỏi tuột |
| Khoan + mũi 3–3,5 mm | Nếu tự làm tấm đế | |
| Bật lửa hoặc máy khò nhỏ | Nên có | Co ống co nhiệt |

## A.8. Laptop

* **Ubuntu 22.04 cài thật** (cài song song Windows cũng được). Máy ảo thường gặp lỗi mạng với ESP32.
  WSL2 chạy được nhưng phải bật chế độ mạng `mirrored`, không khuyến khích cho người mới.
* CPU x86-64 (Intel/AMD); RAM **≥ 8 GB** (RViz + Nav2 khá nặng); trống **≥ 30 GB** ổ đĩa; có Wi-Fi.

## A.9. Khi nhận hàng

Kiểm tra từng món theo [Buổi 07, mục 4.1](buoi07_lap_khung_xe.md#41-kiểm-tra-linh-kiện-khi-nhận),
**trước khi** hàn hay khoan bất cứ thứ gì. Món lỗi thì chụp ảnh, liên hệ người bán ngay.
