# Buổi 08 — Hệ thống nguồn an toàn

## 1. Mục tiêu

* Hiểu **vì sao** robot cần sơ đồ nguồn đặc biệt (2 mạch hạ áp, nối đất hình sao, tụ dự trữ).
* Làm xong phần nguồn: pin → cầu chì → công tắc → 3 nhánh; chỉnh 2 mạch hạ áp đúng 5,0 V và 3,3 V.
* ESP32 chạy bằng **pin** (không cần USB), vẫn kết nối laptop bình thường.

> Đây là buổi **dễ làm hỏng linh kiện nhất**. Làm chậm, đo trước khi cắm, mỗi bước kiểm tra lại.

## 2. Chuẩn bị

* Xong Buổi 07: khung xe đã lắp, pin và các mạch đã có chỗ đặt.
* Pin LiPo 3S + **sạc cân bằng** (đã sạc đầy), còi báo pin yếu
* 2 mạch Buck (hạ áp), cầu chì 5 A + đế, công tắc ≥ 5 A, giắc XT60 khớp với giắc của pin
* 4 cút nối nhanh **Wago 221-5** (5 lỗ) hoặc cầu đấu vít nhiều cực
* Tụ hoá 470 µF/25 V, 1000 µF/10 V, 100 µF/10 V
* Dây silicone AWG18–20 đỏ và đen (đường nguồn), dây dupont (tín hiệu), ống co nhiệt
* **Đồng hồ vạn năng** (bắt buộc), mỏ hàn (nên ≥ 60 W cho giắc XT60). Chưa quen đo và hàn: đọc
  [Phụ lục B](phu_luc_b_ky_nang_co_ban.md) trước.
* **Chưa** nối driver, motor, encoder, LiDAR trong buổi này

## 3. Hiểu dự án

### 3.1. Vì sao không cấp điện "kiểu đơn giản"

Lỗi hay gặp nhất của robot ESP32: **ESP32 tự khởi động lại khi motor chạy** (log báo
`Brownout detector was triggered`).

Nguyên nhân: lúc motor khởi động hoặc đảo chiều, nó kéo dòng **vài ampe** trong tích tắc, làm áp pin
sụt và dây đất "nảy". Cùng lúc, Wi-Fi của ESP32 phát sóng cũng kéo ~0,5 A. Nếu ESP32 lấy điện chung
đường với motor, áp 3,3 V trên chip tụt dưới ~2,5 V, chip tự reset để bảo vệ. Robot mất kết nối giữa
chừng.

**Cách chữa của dự án:** mỗi khối một đường nguồn riêng đi thẳng từ pin, có tụ dự trữ:

```
                  Cầu chì 5 A     Công tắc
 LiPo 3S (+) ───────[ ~ ]────────[ / ]──────●── (A) ────────────────► TB6612  VM  (motor, 12 V)
 11,1–12,6 V                                │                  tụ 470 µF sát chân VM–GND
                                            ├── (B) ► Buck #1 ► 5,0 V ──●──► ESP32 VIN
                                            │                           └──► LiDAR 5V
                                            │                  tụ 1000 µF
                                            └── (C) ► Buck #2 ► 3,3 V ──●──► 2 encoder VCC
                                                                        └──► TB6612 VCC (logic)
                                                               tụ 100 µF
 LiPo 3S (−) ──────────── ● ĐIỂM GND CHUNG (hình sao): mọi GND về một điểm
```

| Thành phần | Để làm gì |
|---|---|
| **Cầu chì 5 A** | Chập mạch → cầu chì đứt, thay vì pin LiPo cháy |
| **Buck #1 5 V** | Hạ 12 V xuống 5 V cho ESP32 và LiDAR. Dùng mạch hạ áp xung, không dùng IC 7805 (7805 sẽ toả rất nóng) |
| **Buck #2 3,3 V** | Cho encoder. **Chân ESP32 chỉ chịu 3,3 V**: encoder cấp 5 V sẽ trả tín hiệu 5 V, làm hỏng chân |
| **Tụ hoá** | "Bình chứa" điện nhỏ, bù lúc dòng vọt lên |
| **GND hình sao** | Dòng lớn của motor không chạy qua dây đất của ESP32 |

### 3.2. Pin LiPo: mạnh nhưng phải cẩn thận

* 3S = 3 cell nối tiếp: **đầy 12,6 V**, danh định 11,1 V, **cạn 9,9 V** (3,3 V/cell).
* Xả dưới 3,0 V/cell sẽ hỏng pin vĩnh viễn. **Còi báo pin yếu** cắm vào dây cân bằng sẽ kêu khi
  xuống ~3,5 V/cell.
* Chỉ sạc bằng **sạc cân bằng**, có người trông. Pin phồng, móp thì **bỏ**, không dùng tiếp.

## 4. Làm

### 4.1. Làm đường nguồn chính (chưa nối tải)

**Luôn rút pin ra khi hàn hoặc đấu dây.** Trong buổi này, pin chỉ cắm vào ở bước 4.1.7.

Sơ đồ đi dây thực tế:

```
 PIN ══XT60══ đỏ ──[cầu chì 5 A]──[công tắc]── đỏ ──► ┌ cút +12 V ┐──► (A) để sẵn cho TB6612 VM
                                                      │  Wago 5   │──► (B) Buck #1 IN+
                                                      └───────────┘──► (C) Buck #2 IN+
           ══XT60══ đen ────────────────────────────► ┌ cút GND   ┐──► Buck #1 IN−
                                                      │  2 Wago 5 │──► Buck #2 IN−
                                                      │ nối nhau  │──► để sẵn: TB6612 GND,
                                                      └───────────┘    ESP32 GND, LiDAR GND, 2 encoder GND
```

1. **Hàn giắc XT60** (phía xe, khớp với giắc của pin). Đọc ký hiệu **+** và **−** đúc trên nhựa giắc:
   dây **đỏ** vào cực **+**, dây **đen** vào cực **−**.
   * Luồn **ống co nhiệt vào dây trước** khi hàn.
   * Trong lúc hàn, cắm giắc đang hàn vào một giắc XT60 **rời, không nối gì** (mua dư một cặp): nhựa
     nóng mềm ra, có giắc đối diện giữ thì chân không bị lệch. **Không** dùng giắc trên pin cho việc
     này: dây đang hàn sẽ có điện, chạm nhau là chập pin.
   * Mỏ hàn khoảng 350–380 °C: chân XT60 to, hút nhiệt nhiều.
2. **Dây đỏ** đi qua **đế cầu chì** rồi tới **công tắc**, sau đó vào **cút +12 V** (1 cút Wago 5 lỗ).
   Lắp cầu chì 5 A vào đế.
3. **Dây đen** đi thẳng tới **cút GND**: 2 cút Wago 5 lỗ nối với nhau bằng một đoạn dây đen ngắn, cho
   đủ chỗ cắm. Đây là **điểm GND chung "hình sao"**: mọi dây GND của mọi khối đều đi **riêng một sợi**
   về đây, không nối nối tiếp từ khối này sang khối khác.
4. Từ cút +12 V kéo **3 dây đỏ riêng**: (A) để sẵn tới chỗ đặt TB6612 (nối ở Buổi 09), (B) tới **IN+**
   của Buck #1, (C) tới **IN+** của Buck #2.
5. Từ cút GND kéo dây đen tới **IN−** của Buck #1 và **IN−** của Buck #2.
6. **Kiểm tra trước khi cắm pin** (đồng hồ vạn năng, thang **thông mạch**, có tiếng "bíp"):

   | Đo giữa | Công tắc | Phải |
   |---|---|---|
   | Chân + của XT60 và cút +12 V | BẬT | **Bíp** (thông) |
   | Chân + của XT60 và cút +12 V | TẮT | **Không** bíp |
   | Cút +12 V và cút GND | BẬT | **Không** bíp. Bíp là đang **chập**: tìm và sửa trước khi đi tiếp |
   | Chân − của XT60 và cút GND | bất kỳ | **Bíp** |

7. Tắt công tắc, cắm pin. Đo áp (thang **V DC**) giữa cút +12 V và cút GND: **0 V**. Bật công tắc:
   **11,1–12,6 V** (đúng bằng áp pin). Tắt công tắc.

Đầu ra của mỗi mạch Buck có OUT+ và OUT−. Trên các mạch hạ áp thông dụng (LM2596, Mini-360), **OUT−
và IN− là một** (nối sẵn trên mạch); kiểm tra bằng thang thông mạch: đo giữa IN− và OUT− phải **bíp**. Các khối dùng 5 V và 3,3 V lấy dây GND ở **OUT− của mạch cấp điện
cho nó**, và dòng của chúng tự về điểm chung qua dây IN−. Còn dây GND của **motor** (TB6612) thì đi
thẳng về cút GND. Như vậy **dòng lớn của motor không chạy chung dây** với ESP32.

### 4.2. Chỉnh 2 mạch Buck (CHƯA nối ESP32)

1. Cắm pin, bật công tắc.
2. Đo đầu ra Buck #1. Dùng tua vít nhỏ vặn biến trở trên mạch tới **5,0–5,1 V**.
3. Đo đầu ra Buck #2. Vặn tới **3,30 V** (không vượt 3,4 V).
4. Tắt công tắc, rồi bật lại, đo lại cả hai (một số mạch lệch một chút sau khi tắt/bật).
5. Tắt công tắc.

**Ghi vào sổ tay:** áp Buck #1, Buck #2, áp pin.

> Mạch Buck mới mua thường để sẵn **áp cao** (có khi bằng áp vào, 12 V). Cắm thẳng vào ESP32 mà
> chưa chỉnh là **cháy ESP32 ngay**.

### 4.3. Hàn tụ

* 1000 µF/10 V ở đầu ra Buck #1 (chân **dài** là +, vạch trắng trên thân là −)
* 100 µF/10 V ở đầu ra Buck #2
* 470 µF/25 V để dành cho chân VM của driver (Buổi 09)

Tụ hoá cắm **ngược cực** có thể phồng hoặc nổ. Kiểm tra kỹ.

### 4.4. Cấp nguồn cho ESP32 bằng pin

1. Nối **OUT+** của Buck #1 (5 V) → chân **VIN** của ESP32, **OUT−** của Buck #1 → chân **GND** của
   ESP32 (dây dupont cái cắm vào chân ESP32; đầu kia hàn hoặc bắt vít vào mạch Buck).
2. **Tuyệt đối không** nối 5 V vào chân **3V3**.
3. Bật công tắc. LED ESP32 nháy, rồi sau vài giây nháy chậm.
4. Trên laptop chạy `ros2 launch amr_bringup bringup.launch.py`. LED phải **sáng liên tục**: robot
   đã chạy bằng pin và kết nối không dây.
5. LiDAR (Buổi 05) đang lấy 5 V từ chân **VIN** của ESP32 nên giờ cũng chạy bằng pin qua Buck #1, không
   phải đấu lại. Muốn gọn hơn, chuyển dây 5V của LiDAR và dây motor quét sang **thẳng OUT+ của Buck #1**,
   GND sang **cút GND chung**: dòng lớn không phải chạy qua board ESP32.

**Cắm USB để xem log khi đang chạy pin?** Hầu hết board DevKit V1 có diode bảo vệ nên được. Nếu không
chắc board của bạn có diode này, chỉ cắm USB khi **tắt công tắc pin**.

## 5. Kiểm tra cuối buổi

- [ ] Không chập: đo điện trở giữa (+) và GND trước khi cấp điện
- [ ] Buck #1 = 5,0–5,1 V; Buck #2 = 3,25–3,35 V
- [ ] Tụ đúng cực
- [ ] ESP32 chạy bằng pin, LED sáng liên tục khi bringup chạy
- [ ] Còi báo pin yếu đã gắn
- [ ] Giải thích được vì sao encoder phải dùng 3,3 V, và vì sao ESP32 không lấy điện chung với motor

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| Vặn biến trở mà áp không đổi | Một số mạch phải vặn **nhiều vòng** (biến trở đa vòng); hoặc mạch chỉ đổi áp khi có tải nhỏ |
| ESP32 không sáng khi cấp pin | Nối nhầm 3V3 thay vì VIN; đứt cầu chì; công tắc chưa bật |
| Mạch Buck nóng nhiều | Chập ở tải; mạch quá yếu so với dòng cần |
| Cầu chì đứt ngay khi bật | Có chỗ chập: tắt hết, đo lại từng nhánh |

## 7. Ghi vào sổ tay

Áp Buck #1, Buck #2, áp pin khi đầy.

**Buổi sau:** [Buổi 09 — Motor và encoder](buoi09_motor_encoder.md)
