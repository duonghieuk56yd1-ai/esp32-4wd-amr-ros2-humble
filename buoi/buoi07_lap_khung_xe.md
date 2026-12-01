# Buổi 07 — Nhận hàng, kiểm tra linh kiện và lắp khung xe

## 1. Mục tiêu

* Kiểm tra **từng linh kiện còn tốt** trước khi lắp. Phát hiện hàng lỗi lúc này thì đổi trả dễ; lắp
  xong mới biết thì phải tháo ra.
* Lắp phần **cơ khí**: tấm đế, motor, bánh, bánh mắt trâu, các tầng, chỗ đặt pin, mạch và LiDAR.
* Đạt **3 điều kiện hình học** mà phần mềm cần: hai bánh **đồng trục và song song**, thân xe **nằm
  ngang**, LiDAR **cao nhất và thoáng 360°**.
* Đo kích thước thật, cập nhật vào cấu hình.

Buổi này **chưa đấu điện** (trừ vài phép thử nhanh). Đấu nguồn ở Buổi 08, motor và encoder ở Buổi 09.

## 2. Chuẩn bị

* Toàn bộ linh kiện theo [Phụ lục A — Mua linh kiện](phu_luc_a_mua_linh_kien.md).
* Dụng cụ: tua vít nhỏ, kìm mũi nhọn (giữ đai ốc), thước kẹp, thước thẳng, bút lông, băng dính giấy,
  súng bắn keo nến, dây rút. Tự làm tấm đế thì cần thêm khoan và mũi 3–3,5 mm.
* Điện thoại có ứng dụng **thước thuỷ** (tìm "bubble level"; iPhone có sẵn trong app "Đo").
* 2 quả pin AA (thử motor), ESP32 đã nạp firmware ở Buổi 02, 4 dây cắm (thử encoder).
* Mặt bàn phẳng.

## 3. Hiểu dự án: cơ khí ảnh hưởng tới phần mềm thế nào

### 3.1. Ba điều kiện hình học

| Điều kiện | Vì sao phần mềm cần | Sai thì sao |
|---|---|---|
| **Hai bánh đồng trục, song song** | Công thức động học và odometry (Buổi 10, 11) giả định 2 bánh lăn trên **một trục chung**, và xe quay quanh **điểm giữa trục** (`base_link`) | Ra lệnh đi thẳng mà xe đi cong; quay tại chỗ mà xe trôi; odometry sai, hiệu chỉnh mãi không hết |
| **Thân xe nằm ngang** | LiDAR quét một **mặt phẳng ngang**; SLAM và Nav2 tin rằng mọi tia song song mặt sàn | Nghiêng 2° thì ở xa 4 m tia lệch lên/xuống 14 cm: quét trúng sàn (hiện "tường giả"), hoặc lọt qua trên đầu vật thấp |
| **LiDAR cao nhất, thoáng 360°** | Mọi thứ nhô lên ngang mặt quét đều chắn tia | Bản đồ có "vật cản" bám theo xe; mất một góc nhìn |

### 3.2. Bố cục đề xuất (khớp số mặc định trong URDF)

Nhìn từ **bên hông** (đầu xe bên phải):

```
              ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─ ─   mặt quét LiDAR: cao ~140 mm so với sàn
                              ┌─────────┐
                              │  LiDAR  │               tâm LiDAR ~60 mm trước trục bánh
        ┌─────────────────────┴─────────┴──────────┐    TẦNG TRÊN: ESP32, driver TB6612
        │ ║                                     ║  │
        │ ║  cột đồng M3 cao 40–50 mm           ║  │
        ├──────────────────────────────────────────┤    TẦNG DƯỚI: pin, cầu chì, công tắc,
     ┌──┴──┐ motor ở mặt dưới tầng dưới          (o)      2 mạch hạ áp, điểm GND chung
     │ (+) │ bánh chủ động Ø65                    ▲
     └─────┘                                      bánh mắt trâu ~140 mm trước trục
  ═══════════════════════════════════════════════════   sàn
     SAU ◄──                                   ──► TRƯỚC
```

Nhìn **từ trên xuống** (tầng dưới):

```
                        TRƯỚC (+X)
              ┌──────────────────────────────┐   mép trước ~170 mm trước trục
              │              (o)             │   bánh mắt trâu, chính giữa
              │                              │
              │  [ mạch hạ áp ]  [ hạ áp ]   │
              │  [cầu chì][công tắc] [GND ●] │
              │       [    pin LiPo    ]     │   pin: sát phía TRƯỚC trục bánh
   ┌────┐     │                              │     ┌────┐
   │bánh│═════╪══[motor trái][motor phải]════╪═════│bánh│   ← trục bánh (x = 0)
   │TRÁI│     │                              │     │PHẢI│
   └────┘     └──────────────────────────────┘     └────┘   mép sau ~50 mm sau trục
                         SAU
```

Bánh **trái** nằm bên trái khi đứng sau xe nhìn về phía trước (phía +Y trong ROS).

### 3.3. Trọng tâm và độ bám

* Bánh chủ động phải gánh **đủ trọng lượng** mới không trượt. Đặt vật nặng nhất (pin, khoảng
  150–200 g) **ngay trước trục bánh**.
* Trọng tâm nên nằm **giữa trục bánh và bánh mắt trâu, gần trục bánh hơn** (khoảng 1/3 quãng).
* **Không** để trọng tâm nằm **sau** trục bánh: phía sau không có điểm tựa, xe sẽ ngửa ra sau khi
  tăng tốc.

### 3.4. Sóng Wi-Fi và dây điện

* **Anten của ESP32** là phần mạch in hình răng cưa ở đầu module, phía **xa cổng USB**. Để đầu này
  thò ra mép xe, không có pin, motor hay tấm kim loại phía trên hoặc dưới. Che anten thì RSSI tụt
  10–20 dBm.
* Dây motor (dòng lớn, nhiễu) đi **xa** dây encoder (tín hiệu nhỏ). Xoắn đôi 2 dây của mỗi motor.
* Chừa **cổng USB** của ESP32 ra mép để nạp code; **công tắc** ở chỗ dễ với tay; **pin** tháo ra
  sạc được.

## 4. Làm

### 4.1. Kiểm tra linh kiện khi nhận

| Linh kiện | Cách kiểm tra | Đạt khi |
|---|---|---|
| **2 motor** | Chạm 2 dây motor (thường đỏ và trắng) vào 2 cực của **2 pin AA nối tiếp** (3 V) | Motor quay chậm, êm; đảo dây thì quay ngược; không kêu lạch cạch |
| **2 encoder** | Mục 4.2 | Số `tick` thay đổi khi xoay trục |
| **Pin LiPo** | Cắm **còi báo pin** vào dây cân bằng (đầu nhỏ, nhiều sợi), đọc áp từng cell | Mỗi cell 3,7–3,9 V (pin mới xuất xưởng ở mức lưu trữ), các cell chênh nhau < 0,05 V, vỏ không phồng, không móp |
| **Sạc cân bằng** | Đọc hướng dẫn; sạc thử lần đầu khi có người trông | Sạc xong mỗi cell 4,20 V |
| **Mạch hạ áp** | Để Buổi 08 (chỉnh áp) | – |
| **TB6612** | Nhìn: chip không nứt; chân đã hàn hay phải tự hàn | – |
| **LiDAR** | Xoay nhẹ đầu quét bằng tay | Trơn, không kẹt |
| **Bánh + khớp nối** | Lắp thử khớp nối vào trục motor | Vừa khít, ốc khoá tì được vào mặt vát của trục |

Pin AA chỉ cho 3 V nên motor 12 V quay chậm. Như vậy là đúng, và an toàn.

### 4.2. Thử nhanh encoder bằng firmware của dự án

Không cần motor chạy, chỉ cần **xoay tay** bánh hoặc trục.

1. Nối **tạm** encoder của một motor vào ESP32 (ESP32 cắm USB laptop):

   | Dây encoder | ESP32 |
   |---|---|
   | VCC (thường xanh dương) | chân **3V3** của ESP32 (chỉ để thử trên bàn) |
   | GND (thường đen) | GND |
   | A / C1 (thường vàng) | D18 |
   | B / C2 (thường xanh lá) | D19 |

   Màu dây tuỳ người bán. Xem nhãn hoặc hỏi người bán trước khi cắm. **Không** nối dây motor (đỏ,
   trắng) vào ESP32.
2. Mở log: `cd ~/esp32-4wd-amr-ros2-humble/firmware_esp32 && pio device monitor`
3. Xoay bánh đúng **1 vòng** (đánh dấu bằng băng dính). `tick` bên trái phải thay đổi khoảng
   **1496**. `encErr` đứng yên ở 0.
4. Làm tương tự với motor thứ hai (dùng lại D18, D19 cũng được).

Lắp hoàn chỉnh thì encoder lấy điện **3,3 V từ mạch hạ áp** (Buổi 08–09), không lấy từ ESP32.

> * `tick` **giảm** khoảng 1496 thay vì tăng: vẫn tốt, chiều đếm sẽ chỉnh ở Buổi 09.
> * Xoay mãi mà `tick` chỉ **nhảy qua lại ±1** quanh một số: một trong hai kênh A/B chưa nối hoặc đứt
>   dây (thiếu một kênh thì bộ giải mã cộng rồi lại trừ, tổng gần như không đổi).
> * `tick` thay đổi đều nhưng khác hẳn 1496: motor có tỉ số truyền khác, xem Phụ lục A (cách tính
>   `ENCODER_PPR`).

### 4.3. Chuẩn bị tấm đế

**Cách A: khung mua sẵn** (mica 2 tầng cho motor 25 mm). Lắp theo hướng dẫn kèm theo, rồi kiểm tra 3
điều kiện ở mục 3.1.

**Cách B: tự làm** từ 2 tấm mica, nhựa hoặc gỗ ép dày 3–5 mm:

| Tấm | Kích thước gợi ý | Ghi chú |
|---|---|---|
| Tầng dưới | dài 220 mm, rộng ≈ (khoảng cách mép trong 2 bánh − 10 mm) | trục bánh cách **mép sau 50 mm**. Với bánh rộng 26 mm, 2 bánh cách tâm 180 mm: rộng khoảng 140 mm |
| Tầng trên | bằng hoặc nhỏ hơn tầng dưới | |

Đánh dấu rồi khoan lỗ:

* Lỗ bắt gá motor (theo gá), lỗ bắt bánh mắt trâu (theo bánh), 4 lỗ cột ở 4 góc.
* Lỗ Ø10–15 mm để luồn dây giữa 2 tầng (gần trục bánh và gần chỗ đặt mạch).
* Lỗ bắt LiDAR (theo đế LiDAR) ở tầng trên, **chính giữa theo chiều ngang**.

Mẹo: in sơ đồ khoan ra giấy tỉ lệ 1:1, dán lên tấm rồi khoan theo.

### 4.4. Lắp motor và bánh

1. Bắt motor vào **gá** (bracket) bằng ốc M3 vào mặt hộp số. **Dùng ốc ngắn đi kèm gá**: ốc quá dài
   có thể đâm vào bánh răng bên trong hộp số làm kẹt.
2. Bắt 2 gá vào **mặt dưới** tầng dưới. Hai motor **đối lưng nhau**, trục ra hai bên, và **trên cùng
   một đường thẳng**. Đặt một thước thẳng dọc theo 2 trục để căn.
3. Lắp khớp nối và bánh. Siết ốc khoá **tì vào mặt vát** (mặt phẳng) trên trục motor.
4. Kiểm tra song song: đo khoảng cách giữa **mép trước** 2 lốp và giữa **mép sau** 2 lốp (ngang tâm
   trục). Hai số phải bằng nhau, sai lệch **dưới 1 mm**. Lệch thì nới ốc gá, căn lại, siết lại.
5. Luồn dây motor và encoder lên trên qua lỗ. **Dán nhãn TRÁI/PHẢI** bằng băng dính ngay bây giờ.

### 4.5. Lắp bánh mắt trâu và cân bằng xe

1. Đặt xe (đã có 2 bánh) lên bàn. Kê đầu trước bằng sách hoặc hộp sao cho **tấm đế nằm ngang**: đặt
   điện thoại lên tấm đế, app thước thuỷ chỉ **0°**.
2. Đo khoảng cách từ **mặt dưới tấm đế** tại chỗ sẽ gắn bánh mắt trâu xuống mặt bàn. Gọi là **h**.
3. Bánh mắt trâu (tính từ mặt bắt vít tới đáy viên bi) phải cao **đúng h**. Thấp hơn thì **chêm** bằng
   cột đồng ngắn hoặc long đen. Cao hơn h thì đổi loại thấp hơn.
4. Bắt bánh mắt trâu **chính giữa** theo chiều ngang, phía trước (gợi ý: cách trục bánh 140 mm).
5. Bỏ vật kê, đặt xe lên bàn. Kiểm tra lại bằng app: nghiêng **dưới 0,5°** theo cả chiều dọc lẫn
   chiều ngang.
6. Đẩy nhẹ xe bằng tay trên sàn: xe lăn thẳng, bánh mắt trâu xoay tự do theo mọi hướng.

### 4.6. Gắn đồ ở tầng dưới (chưa đấu dây)

* **Pin:** ngay trước trục bánh, chính giữa. Giữ bằng **băng dán gai (velcro)** để tháo ra sạc. Không
  siết dây rút chặt lên pin LiPo (làm móp pin).
* **Cầu chì, công tắc:** ở mép xe, gần pin. Công tắc phải bật tắt được khi xe đã lắp đủ 2 tầng.
* **2 mạch hạ áp**, **thanh đấu GND chung** (điểm "hình sao"): giữa xe, gần pin.
* Tấm đế bằng kim loại thì dán **băng keo điện** dưới mọi mạch để chống chập.

Đấu điện các thứ này ở **Buổi 08**.

### 4.7. Tầng trên: ESP32, driver và LiDAR

1. Bắt **4 cột đồng** M3 cao 40–50 mm ở 4 góc tầng dưới. Phải đủ cao cho pin và bó dây.
2. Bắt tầng trên.
3. **ESP32**: cắm trên breadboard mini hoặc đế mở rộng, dán hoặc bắt vít vào tầng trên. **Cổng USB
   quay ra mép**, **đầu anten** (xa cổng USB) thò ra ngoài, không có kim loại che.
4. **TB6612**: đặt gần lỗ luồn dây motor để dây motor ngắn.
5. **LiDAR**: chính giữa theo chiều ngang. Tâm LiDAR cách trục bánh khoảng 60 mm về phía trước
   (giống `lidar_x` mặc định), hoặc ghi lại vị trí thật. **Mũi tên băng dính "phía trước"** dán ở
   Buổi 05 quay về **phía trước xe**. Lệch một chút không sao, Buổi 12 sẽ đo rồi bù bằng phần mềm.
   Chừa chỗ cho mạch MOSFET của motor quét (Buổi 05) cạnh ESP32.
6. Không có gì (cột, dây, anten) **cao hơn mặt quét** trong vòng tròn quanh LiDAR. Cần nâng LiDAR thì
   kê bằng cột đồng. Gắn **thật chắc**: LiDAR rung thì vòng quét bị nhiễu.

> **Giới hạn của LiDAR 2D:** nó chỉ thấy vật **cắt ngang mặt quét** (cao khoảng 14 cm). Vật thấp hơn
> (dép, dây điện, chân ghế ngang) Nav2 **không thấy**. Khi chạy tự động ở Buổi 14, dọn sàn trước.

### 4.8. Đo kích thước thật và cập nhật cấu hình

| Đo | Cách đo | Sửa ở đâu |
|---|---|---|
| **Bán kính bánh** | Đường kính lốp ÷ 2 | `wheel_radius` (xacro) và `WHEEL_RADIUS_M` (`robot_config.h`) |
| **Khoảng cách tâm 2 bánh** | Đo mép **ngoài**–mép **ngoài** 2 lốp (A) và mép **trong**–mép **trong** (B). Lấy (A + B) ÷ 2 | `wheel_separation` và `WHEEL_SEPARATION_M` |
| **Độ cao mặt quét LiDAR** | Từ sàn tới giữa phần đầu quay của LiDAR | `lidar_height` |
| **Vị trí LiDAR** | Theo chiều dọc xe, từ trục bánh tới tâm LiDAR (về phía trước là dương) | `lidar_x` |
| **Kích thước thân** | Dài, rộng tầng dưới; tâm thân cách trục bao nhiêu; khoảng sáng gầm | `chassis_length`, `chassis_width`, `chassis_x_offset`, `chassis_clearance` (chỉ ảnh hưởng hình vẽ và va chạm) |
| **Bánh mắt trâu** | Khoảng cách tới trục bánh; bán kính viên bi | `caster_x`, `caster_radius` |
| **Bán kính bao xe** | Từ **điểm giữa trục bánh** tới điểm xa nhất của xe, **tính cả mép ngoài bánh xe**, cộng 1–2 cm | `robot_radius` (**2 chỗ** trong `nav2_params.yaml`) |

Các bước sửa file và chạy test: làm như [Buổi 04, mục 4.3](buoi04_mo_hinh_xe.md#43-cập-nhật-mô-hình).
Mở mô hình 3D, so với xe thật: bánh, LiDAR, bánh mắt trâu ở đúng chỗ.

## 5. Kiểm tra cuối buổi

- [ ] Mọi linh kiện đã kiểm tra; ghi lại cái nào lỗi để đổi
- [ ] 2 bánh đồng trục và song song (lệch dưới 1 mm)
- [ ] Đặt trên sàn, tấm đế nghiêng dưới 0,5° theo cả hai chiều
- [ ] Đẩy tay, xe lăn thẳng; bánh mắt trâu xoay tự do
- [ ] LiDAR cao nhất, thoáng 360°, gắn chắc
- [ ] Cắm được USB vào ESP32; với tới công tắc; tháo được pin
- [ ] Số đo thật đã vào sổ tay, xacro, `robot_config.h`, `nav2_params.yaml`; `colcon test` không lỗi

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| Hai bánh không song song | Gá motor lệch: nới ốc, căn bằng thước, siết lại. Khoan lỗ hơi to (3,5 mm) để có chỗ tinh chỉnh |
| Bánh lắc (đảo) khi quay | Khớp nối lắp lệch; ốc khoá chưa tì vào mặt vát |
| Motor kêu lạch cạch sau khi bắt vào gá | Ốc bắt hộp số quá dài: thay ốc ngắn hơn |
| Xe nghiêng về trước hoặc sau | Chiều cao bánh mắt trâu sai: chêm thêm hoặc đổi loại |
| Xe nghiêng sang một bên | Hai bánh khác cỡ, lốp lắp lệch; gá motor bắt không phẳng |
| Bánh mắt trâu kẹt | Bi bẩn hoặc gắn lệch, ốc siết vênh vỏ |
| Sau khi lắp, RSSI Wi-Fi tụt hẳn | Anten ESP32 bị pin hoặc kim loại che: xoay ESP32 cho đầu anten ra mép |

## 7. Ghi vào sổ tay

Bán kính bánh, khoảng cách 2 bánh, độ cao và vị trí LiDAR, kích thước thân, `robot_radius`; linh kiện
lỗi (nếu có).

**Buổi sau:** [Buổi 08 — Nguồn điện](buoi08_nguon_dien.md)
