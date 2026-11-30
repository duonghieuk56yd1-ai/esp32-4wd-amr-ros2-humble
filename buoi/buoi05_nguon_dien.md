# Buổi 05 — Hệ thống nguồn an toàn

## 1. Mục tiêu

* Hiểu **vì sao** robot cần sơ đồ nguồn đặc biệt (2 mạch hạ áp, nối đất hình sao, tụ dự trữ).
* Làm xong phần nguồn: pin → cầu chì → công tắc → 3 nhánh; chỉnh 2 mạch hạ áp đúng 5,0 V và 3,3 V.
* ESP32 chạy bằng **pin** (không cần USB), vẫn kết nối laptop bình thường.

> Đây là buổi **dễ làm hỏng linh kiện nhất**. Làm chậm, đo trước khi cắm, mỗi bước kiểm tra lại.

## 2. Chuẩn bị

* Pin LiPo 3S + **sạc cân bằng** (đã sạc đầy), còi báo pin yếu
* 2 mạch Buck (hạ áp), cầu chì 5 A + đế, công tắc ≥ 5 A, giắc XT60
* Tụ hoá 470 µF/25 V, 1000 µF/10 V, 100 µF/10 V
* Dây AWG20 (đường nguồn), dây nhỏ (tín hiệu)
* **Đồng hồ vạn năng** (bắt buộc), mỏ hàn, băng keo cách điện hoặc ống co nhiệt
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

### 4.1. Lắp nhánh chính (chưa nối tải)

Pin → giắc XT60 → cầu chì → công tắc → điểm chia 3 nhánh (A, B, C) → đầu vào Buck #1 và Buck #2.
Mọi GND về **một điểm chung**.

**Kiểm tra trước khi cắm pin** (đồng hồ thang đo điện trở hoặc thang kêu "bíp"):

* Giữa (+) và GND của nhánh chính: **không được kêu bíp** (không chập).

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
* 470 µF/25 V để dành cho chân VM của driver (Buổi 06)

Tụ hoá cắm **ngược cực** có thể phồng hoặc nổ. Kiểm tra kỹ.

### 4.4. Cấp nguồn cho ESP32 bằng pin

1. Nối Buck #1 **5 V → chân VIN** của ESP32, GND → GND.
2. **Tuyệt đối không** nối 5 V vào chân **3V3**.
3. Bật công tắc. LED ESP32 nháy, rồi sau vài giây nháy chậm.
4. Trên laptop chạy `ros2 launch amr_bringup bringup.launch.py`. LED phải **sáng liên tục**: robot
   đã chạy bằng pin và kết nối không dây.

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

**Buổi sau:** [Buổi 06 — Motor và encoder](buoi06_motor_encoder.md)
