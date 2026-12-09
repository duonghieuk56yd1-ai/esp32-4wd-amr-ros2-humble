# Bài 9 — Đếm xung encoder bằng ngắt

## 1. Mục tiêu

Hiểu **encoder quadrature** (2 kênh A/B) báo **cả tốc độ lẫn chiều quay** như thế nào, và dùng
**ngắt (interrupt)** để không bỏ sót xung nào. Bạn giả lập encoder bằng 2 sợi dây, chưa cần motor.

## 2. Hiểu trước

### Encoder là gì

Gắn trên trục motor là một đĩa nam châm và 2 cảm biến, cho ra 2 dây tín hiệu **A** và **B**. Khi
bánh quay, A và B bật/tắt liên tục, **lệch nhau một phần tư chu kỳ**:

```
Quay TỚI:      A  ‾‾‾‾|____|‾‾‾‾|____         Quay LUI:  A  ‾‾|____|‾‾‾‾|____|
               B  ‾‾|____|‾‾‾‾|____|‾‾                   B  ‾‾‾‾|____|‾‾‾‾|____
                    ↑ B đổi trước                            ↑ A đổi trước
```

* **Đếm số lần đổi** → biết bánh quay được bao nhiêu.
* **Xem chân nào đổi trước** → biết chiều quay.

Ghép mức của A và B thành một số 2 bit (`A*2 + B`), ta có 4 trạng thái. Quay tới đi theo vòng
`11 → 10 → 00 → 01 → 11`, quay lui đi theo vòng ngược lại. Mỗi bước đúng thứ tự là **+1 tick**,
ngược thứ tự là **−1 tick**. Đếm cả 4 cạnh (A lên, A xuống, B lên, B xuống) gọi là **giải mã x4**.

Motor JGA25-370 của dự án: **374 xung mỗi vòng bánh × 4 = 1496 tick/vòng**. Mỗi tick ≈ 0,24°.

Bảng `BANG[16]` trong code tra ra ngay "+1, −1, hay lỗi" từ cặp (trạng thái cũ, trạng thái mới),
không cần chuỗi `if` dài. Nếu A và B **cùng đổi một lúc** (nhảy 2 bước), không biết chiều nào, nên
tính là **lỗi** (mất cạnh).

### Vì sao phải dùng ngắt

Bánh quay nhanh có thể tạo **hàng chục nghìn cạnh mỗi giây**. Nếu chỉ đọc chân trong `loop()` (như
nút BOOT ở Bài 2), lúc ESP32 đang bận việc khác (gửi Wi-Fi chẳng hạn) sẽ **bỏ sót** cạnh, và odometry
sai.

**Ngắt** là cơ chế phần cứng: chân vừa đổi mức thì CPU **dừng ngay** việc đang làm, chạy hàm ngắt
`khi_chan_doi()`, rồi quay lại việc cũ. Không cạnh nào bị bỏ sót. Quy tắc cho hàm ngắt:

* **Thật ngắn**: không `Serial.print`, không `delay`. Chỉ đọc chân, cộng/trừ bộ đếm.
* Biến dùng chung với `loop()` phải khai báo **`volatile`**.

### Vì sao chạm 1 dây không đủ

Chạm chân A xuống GND: `11 → 01` = −1 tick. Nhả ra: `01 → 11` = +1 tick. **Tổng = 0.** Muốn bánh
"quay" phải đổi A và B **xen kẽ đúng thứ tự**, giống encoder thật.

## 3. Làm

### 3.1. Chuẩn bị dây

2 dây cắm (jumper). Cắm **một đầu của cả hai dây** vào chân **GND** của ESP32. Đầu còn lại để tự do,
dùng để chạm vào chân **D18** (kênh A) và **D19** (kênh B).

> **An toàn:** chỉ dùng chân **GND**. **Không bao giờ** chạm D18/D19 vào chân **5V** hay **VIN**:
> chân ESP32 chỉ chịu 3,3 V.

### 3.2. Tạo dự án và nạp

```bash
mkdir -p ~/hoc_esp32/bai09/src && cd ~/hoc_esp32/bai09
```

```bash
cp ~/hoc_esp32/bai01/platformio.ini .
```

Gõ `src/main.cpp` theo [src/main.cpp](src/main.cpp). Đọc kỹ `BANG[16]` và hàm `khi_chan_doi()`.

```bash
pio run -t upload && pio device monitor
```

### 3.3. Làm "bánh quay tới" 1 bước (4 tick)

Làm chậm, mỗi động tác cách nhau khoảng 1 giây:

| Thứ tự | Động tác | A B | tick |
|---|---|---|---|
| 0 | (không chạm gì) | 1 1 | 0 |
| 1 | Chạm dây 1 vào **D19 (B)**, giữ | 1 0 | +1 |
| 2 | Chạm dây 2 vào **D18 (A)**, giữ | 0 0 | +2 |
| 3 | **Nhả** D19 (B) | 0 1 | +3 |
| 4 | **Nhả** D18 (A) | 1 1 | +4 |

Dễ nhớ: **"B vào trước, B ra trước"** = quay tới.

## 4. Kết quả đúng

```
A=1 B=0 | tick=1 | loi=0
A=0 B=0 | tick=2 | loi=0
A=0 B=1 | tick=3 | loi=0
A=1 B=1 | tick=4 | loi=0
  => 4 tick = banh quay 0.96 do = lan 0.55 mm
```

* Làm lại đúng thứ tự: tick tăng thêm 4 mỗi chu kỳ.
* Làm **ngược** ("A vào trước, A ra trước"): tick **giảm** 4.
* Chạm/nhả **một dây**: tick nhích lên rồi về lại như cũ.

## 5. Nếu thấy lạ

| Hiện tượng | Giải thích |
|---|---|
| Tick nhảy lung tung vài đơn vị khi vừa chạm | Tiếp điểm tay bị "dội" (Bài 2). Bảng giải mã tự triệt tiêu: sau khi chạm chắc, tổng vẫn đúng |
| `loi` tăng | Bạn chạm hoặc nhả **hai dây cùng lúc**: cả A và B đổi một lúc, không biết chiều. Làm chậm lại |
| Không có gì thay đổi | Sai chân (đọc nhãn in trên board: `D18`, `D19`); đầu kia của dây chưa cắm GND |

## 6. Tự thử

1. Cần làm bao nhiêu chu kỳ 4 động tác để bánh quay **đúng 1 vòng**?
2. Đổi `CHANGE` thành `FALLING` (chỉ ngắt khi chân xuống 0) ở **cả hai** `attachInterrupt`. Mỗi chu kỳ
   bây giờ đếm được mấy tick? Vì sao gọi cách cũ là "x4"?
3. Robot có 2 bánh. Thêm bánh **phải** trên chân **GPIO 16 / RX2 (A)** và **GPIO 17 / TX2 (B)**: cần thêm những biến và
   hàm gì?

<details>
<summary>Gợi ý đáp án</summary>

1. 1496 tick ÷ 4 = **374 chu kỳ**, đúng bằng số xung/vòng của encoder (mỗi chu kỳ tay bạn làm =
   một xung thật).
2. **Đếm sai**: chu kỳ đầu được +2, các chu kỳ sau gần như **0**. Hàm ngắt không còn được gọi khi
   chân **lên lại 1**, nên biến `trang_thai` không biết A, B đã về `11`. Ở chu kỳ sau, nó so `00`
   (cũ, đã sai) với `10` và tính ra −1 thay vì +1. Bảng giải mã chỉ đúng khi **thấy mọi cạnh**.
   Giải mã **x4** = ngắt ở cả 4 cạnh (A lên, A xuống, B lên, B xuống) của mỗi xung: độ phân giải gấp
   4 và vẫn biết chiều.
3. Thêm bộ biến thứ hai (`dem_phai`, `trang_thai_phai`, ...) và một hàm ngắt thứ hai. Cách gọn hơn
   là gom vào một **class** dùng chung cho 2 bánh, và dự án làm đúng như vậy.
</details>

## 7. Liên hệ dự án

* `firmware_esp32/src/encoders.cpp`: class `QuadratureEncoder`, chính là đáp án tự thử 3. Hàm ngắt
  `isr()` làm y như `khi_chan_doi()`, chỉ khác là đọc **thẳng thanh ghi GPIO** thay vì
  `digitalRead()` (nhanh hơn, an toàn hơn khi Wi-Fi đang chạy).
* `firmware_esp32/lib/amr_core/src/amr_quadrature.h`: bảng giải mã giống hệt `BANG[16]` (được nén
  vào một số 32 bit), kèm unit test chạy trên PC.
* `firmware_esp32/include/robot_config.h`: `ENCODER_PPR 374` và `ENCODER_RIGHT_INVERTED 1`. Bánh
  phải lắp **đối xứng gương**, nên "tới" của nó lại đếm ngược, và firmware đảo dấu.
* Tài liệu [giai đoạn 1](../../docs/GIAI_DOAN_1_ESP32_LAPTOP.md) Bước 7 làm lại đúng thí nghiệm này
  với firmware thật, và xem bánh 3D quay trên RViz.
