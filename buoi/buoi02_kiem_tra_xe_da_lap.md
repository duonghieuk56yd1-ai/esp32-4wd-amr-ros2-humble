# Buổi 02 — Kiểm tra xe đã lắp: dây, nguồn, đo trước khi bật

Xe đã lắp xong phần cứng. Buổi này **không lắp gì mới**: chỉ đối chiếu từng sợi dây với bảng dưới,
rồi đo bằng đồng hồ vạn năng theo đúng thứ tự, để lần đầu bật công tắc không cháy gì.

## 1. Mục tiêu

* Mọi dây khớp bảng mục 3 (đúng chân, đúng cột G-V-S, jumper đúng chỗ).
* Đo xong 5 bước ở mục 4: không chập, buck ra **5,0–5,1 V**, ESP32 và LiDAR nhận đúng điện áp.

## 2. Chuẩn bị

* Xe đã lắp đủ, **pin rút ra** hoặc **công tắc tắt**.
* Đồng hồ vạn năng (thang thông mạch "bíp" và thang **V DC**). Chưa quen: [Phụ lục B](phu_luc_b_ky_nang_co_ban.md).
* Tua vít nhỏ (vặn biến trở buck).
* Sơ đồ đấu dây trực quan: <https://claude.ai/artifact/FhRZbSpnSi4Efttw7vyPNb>

## 3. Xe của dự án nối thế nào

### 3.1. Kích thước (đã có sẵn trong code)

| Kích thước | Giá trị | Trong code |
|---|---|---|
| Bánh chủ động | Ø **110 mm** (bán kính 0,055 m) | `WHEEL_RADIUS_M 0.055f`, `wheel_radius 0.055` |
| Khoảng cách **tâm** 2 bánh | **200 mm** | `WHEEL_SEPARATION_M 0.200f`, `wheel_separation 0.200` |
| Mặt trên tầng 1 / tầng 2 | **75 mm / 130 mm** so với sàn | `deck1_top`, `deck2_top` (xacro) |
| LiDAR | nhô **30 mm** trên tầng 2 (đỉnh 160 mm) | `lidar_height 0.1475` |
| Bánh mắt trâu | **180 mm** trước trục bánh | `caster_x 0.18` |

Xe thật khác số này thì ghi vào sổ tay; Buổi 07 hướng dẫn sửa.

### 3.2. Đường nguồn

```
 Pin 3S (+) ──[cầu chì 5 A]──[công tắc]──┬──► L298N  cọc 12V
                                         └──► Buck   IN+
 Pin 3S (−) ─────────────────────────────────► L298N  cọc GND ──► Buck IN−

 Buck OUT+ (chỉnh 5,0 V) ──┬──► ESP32 VIN          (hàn 2 dây ở OUT+)
                           └──► LiDAR dây ĐỎ
 Buck OUT− ──────────────────► ESP32 chân G

 L298N cọc 5V: ĐỂ TRỐNG (jumper 5V-EN cắm thì cọc này là ngõ RA, không cấp gì vào)
```

* **Mọi GND chung**: pin −, L298N GND, buck IN−/OUT−, ESP32 G, LiDAR đen, encoder đen. Trên hầu hết
  mạch buck, IN− và OUT− nối sẵn với nhau (đo bíp ở bước 4.1).
* **Không bao giờ** nối 5 V vào chân **3V3** của ESP32.

### 3.3. L298N: giữ 3 jumper, chỉ 4 dây tín hiệu

| L298N | Nối tới | Ghi chú |
|---|---|---|
| Jumper **5V-EN** (cạnh cọc 12V) | **giữ** | |
| Jumper **ENA**, **ENB** | **giữ** | EN luôn bật; tốc độ băm xung bằng chân IN |
| IN1 / IN2 | **D32 / D33** | motor **trái** |
| IN3 / IN4 | **D26 / D27** | motor **phải** |
| OUT1 / OUT2 | motor trái (2 dây motor, thường đỏ/trắng) | |
| OUT3 / OUT4 | motor phải | |

Cách firmware lái: IN1 = xung PWM, IN2 = 0 → **tiến**; IN1 = 0, IN2 = xung → **lùi**; cả hai 0 →
**phanh**. (D4, D15, D23, D25 để trống.)

### 3.4. Encoder: cắm vào cột G-V-S của đế mở rộng

**Jumper chọn điện áp cột V của đế đặt ở 3.3V** (chân ESP32 chỉ chịu 3,3 V).

| Dây encoder | Bánh TRÁI | Bánh PHẢI |
|---|---|---|
| Đen (GND) | cột **G** | cột **G** |
| Xanh dương (VCC) | cột **V** (3,3 V) | cột **V** |
| Vàng (A) | cột **S** của **D18** | cột **S** của **D16** (in **RX2**) |
| Cam (B) | cột **S** của **D19** | cột **S** của **D17** (in **TX2**) |

### 3.5. LiDAR LDS-006: 4 dây (motor quét nối sẵn bên trong)

| Dây LiDAR | Nối tới |
|---|---|
| Đỏ (5 V) | Buck **OUT+** |
| Đen (GND) | một chân **G** bất kỳ |
| Xanh lá (TX của LiDAR) | điện trở **1 kΩ** → **D13** |
| Xanh dương (RX của LiDAR) | điện trở **1 kΩ** → **D14** |

* 1 kΩ bảo vệ chân ESP32 nếu lỡ cắm ngược 2 dây xanh. Ngược cũng không hỏng, chỉ không có dữ liệu.
* **Không dùng D12**: chân này ESP32 đọc lúc khởi động; LiDAR kéo nó lên thì ESP32 không chạy.

## 4. Đo theo thứ tự (5 bước)

### 4.1. Chưa cắm pin: đo thông mạch

| Đo giữa | Phải |
|---|---|
| Đầu (+) pin (phía sau công tắc, công tắc BẬT) và GND | **không** bíp |
| Buck OUT+ và GND | **không** bíp |
| ESP32 VIN và G; 3V3 và G | **không** bíp |
| Pin (−) và: L298N GND, buck IN−, buck OUT−, ESP32 G, LiDAR đen | **bíp** hết |

Bíp ở hàng "không bíp" là **đang chập**: tìm và sửa trước khi đi tiếp.

### 4.2. Cắm pin, **rút ESP32 khỏi đế** (hoặc tháo dây VIN): chỉnh buck

1. Bật công tắc. Đo cọc 12V–GND của L298N: bằng áp pin (**11,1–12,6 V**).
2. Đo buck OUT+–OUT−. Vặn biến trở tới **5,0–5,1 V**. Tắt, bật lại, đo lại.
3. Tắt công tắc.

> Buck mới mua thường để sẵn **áp cao** (có khi 12 V). Chưa chỉnh mà cắm ESP32 là **cháy ESP32**.

### 4.3. Cắm ESP32 vào đế, bật lại

| Đo | Phải |
|---|---|
| VIN – G | 5,0–5,1 V |
| 3V3 – G | 3,25–3,35 V |
| Cột V (hàng D18) – G | **3,3 V** (không phải 5 V: nếu 5 V thì jumper đế sai, tắt ngay) |
| Dây đỏ LiDAR – đen, **khi LiDAR đang quay** | **≥ 4,85 V** |

### 4.4. Chân điều khiển motor

Khi ESP32 vừa khởi động (chưa có lệnh): 4 chân IN1–IN4 so với G đều **≈ 0 V**, motor **đứng yên**.

### 4.5. Kê bánh

Từ giờ tới hết Buổi 05, **kê xe lên hộp, 2 bánh không chạm đất**: chiều motor chưa được kiểm tra.

## 5. Kiểm tra cuối buổi

- [ ] Mọi dây khớp bảng 3.2–3.5; jumper L298N đủ 3; jumper đế ở 3.3V
- [ ] Không chập (4.1)
- [ ] Buck 5,0–5,1 V; 3V3 ≈ 3,3 V; cột V = 3,3 V
- [ ] LiDAR quay, dây đỏ ≥ 4,85 V
- [ ] Motor đứng yên khi mới bật

## 6. Nếu sai

| Hiện tượng | Cách sửa |
|---|---|
| Vặn biến trở mà áp không đổi | Biến trở đa vòng: vặn nhiều vòng hơn |
| ESP32 không sáng | Nối nhầm 3V3 thay vì VIN; đứt cầu chì; công tắc chưa bật |
| Cầu chì đứt ngay khi bật | Có chỗ chập: tắt, đo lại 4.1 |
| LiDAR quay chậm, áp đỏ < 4,85 V | Buck chỉnh thấp; dây mảnh/dài; mối hàn OUT+ kém |
| Motor tự quay khi mới bật | Dây IN cắm nhầm chân; kiểm tra bảng 3.3 |

## 7. Ghi vào sổ tay

Áp pin đầy, áp buck, áp dây đỏ LiDAR khi quay; số đo xe nếu khác bảng 3.1.

**Buổi sau:** [Buổi 03 — Firmware: cấu hình, nạp bằng VS Code, đọc log](buoi03_firmware_vscode.md)
