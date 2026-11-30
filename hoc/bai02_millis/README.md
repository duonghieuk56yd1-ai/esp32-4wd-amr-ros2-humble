# Bài 2 — Làm nhiều việc cùng lúc bằng `millis()`

## 1. Mục tiêu

Hiểu vì sao `delay()` làm chương trình "điếc", và cách dùng `millis()` để một vòng `loop()` làm
**nhiều việc cùng lúc**.

## 2. Hiểu trước

**Vấn đề của `delay()`:** trong lúc `delay(500)`, ESP32 **đứng im**, không làm gì khác: không đọc
nút, không đọc encoder, không nhận lệnh. Robot thật phải làm cùng lúc: đọc encoder, tính PID 50 lần
mỗi giây, gửi `/odom` 30 lần mỗi giây, nhận `/cmd_vel`... Một cái `delay()` là hỏng hết.

**Ý tưởng của `millis()`:** `millis()` trả về số mili giây kể từ lúc ESP32 khởi động, giống một cái
đồng hồ chạy liên tục. Thay vì "đứng chờ 500 ms", ta **nhìn đồng hồ** rồi hỏi: "Từ lần trước tới giờ
đã đủ 500 ms chưa? Đủ thì làm, chưa thì bỏ qua làm việc khác."

```
Kiểu delay():   [nháy]──chờ 500ms──[nháy]──chờ 500ms──    (nút bấm lúc chờ = bị bỏ lỡ)

Kiểu millis():  loop: đủ giờ nháy? | đủ giờ in? | nút đổi? |  ← lặp hàng chục nghìn lần/giây
                      không          không        CÓ → đếm ngay
```

Mẫu code luôn giống nhau:

```cpp
if (millis() - lan_cuoi >= KHOANG_THOI_GIAN) {
  lan_cuoi = millis();
  // ... làm việc ...
}
```

Phép trừ `millis() - lan_cuoi` vẫn đúng cả khi `millis()` tràn số (sau khoảng 49 ngày quay về 0),
vì phép trừ số không dấu tự "quấn vòng". Đó là lý do biến thời gian khai báo `unsigned long`.

**Nút BOOT:** board có sẵn nút **BOOT** nối với GPIO 0. Chân để ở chế độ `INPUT_PULLUP`: một điện
trở bên trong kéo chân lên 3,3 V, nên **không nhấn = HIGH**; nhấn thì chân nối xuống GND, nên
**nhấn = LOW**. Bài 9 (encoder) dùng lại đúng nguyên lý này.

## 3. Làm

### 3.1. Thấy vấn đề trước: phiên bản dùng `delay()`

Tạo dự án như Bài 1:

```bash
mkdir -p ~/hoc_esp32/bai02/src && cd ~/hoc_esp32/bai02
```

```bash
cp ~/hoc_esp32/bai01/platformio.ini .
```

Gõ vào `src/main.cpp` phiên bản **có vấn đề** sau:

```cpp
#include <Arduino.h>
const int LED_PIN = 2;
const int NUT_BOOT = 0;
int so_lan_nhan = 0;

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  pinMode(NUT_BOOT, INPUT_PULLUP);
}

void loop() {
  digitalWrite(LED_PIN, HIGH); delay(1000);
  digitalWrite(LED_PIN, LOW);  delay(1000);
  if (digitalRead(NUT_BOOT) == LOW) {
    so_lan_nhan = so_lan_nhan + 1;
    Serial.print("Nhan nut lan thu ");
    Serial.println(so_lan_nhan);
  }
}
```

```bash
pio run -t upload && pio device monitor
```

Nhấn nhanh nút BOOT vài lần (nhấn rồi thả ngay). **Hầu hết lần nhấn bị bỏ lỡ**: chương trình chỉ
nhìn nút đúng một khoảnh khắc mỗi 2 giây.

### 3.2. Phiên bản đúng: dùng `millis()`

Thay toàn bộ `src/main.cpp` bằng nội dung [src/main.cpp](src/main.cpp) (gõ tay, đọc chú thích),
rồi nạp lại:

```bash
pio run -t upload && pio device monitor
```

## 4. Kết quả đúng

* LED nháy đều mỗi nửa giây.
* Cứ 2 giây in `Da chay N giay`.
* **Mỗi lần** nhấn BOOT in ngay `Nhan nut lan thu ...`, kể cả nhấn rất nhanh, và không bị đếm 2 lần
  cho một lần nhấn.
* Ba việc không chờ nhau.

## 5. Nếu sai

| Hiện tượng | Nguyên nhân / cách sửa |
|---|---|
| Một lần nhấn đếm thành 2–3 lần | Thiếu đoạn chống dội (`>= 30` ms), hoặc quên cập nhật `nut_truoc` |
| Nhấn không đếm | Đọc sai chân (BOOT là GPIO 0); quên `INPUT_PULLUP` |
| ESP32 vào chế độ nạp khi đang nhấn BOOT rồi bấm EN | Bình thường: BOOT giữ lúc khởi động = chế độ nạp. Thả BOOT rồi bấm EN lại |

## 6. Tự thử

1. Thêm **Việc 4**: in chữ `Tick!` mỗi 300 ms. Chỉ cần thêm một biến và một khối `if`.
2. Bỏ đoạn chống dội (xoá `&& bay_gio - lan_cuoi_doi_nut >= 30`). Nhấn nút nhiều lần: có lần nào
   bị đếm đôi không?
3. Thêm vào cuối `loop()` một bộ đếm số vòng `loop()`, rồi in ra mỗi giây. ESP32 chạy bao nhiêu
   vòng mỗi giây?

<details>
<summary>Gợi ý đáp án</summary>

1. ```cpp
   unsigned long lan_cuoi_tick = 0;   // khai báo ở đầu file
   // trong loop():
   if (bay_gio - lan_cuoi_tick >= 300) {
     lan_cuoi_tick = bay_gio;
     Serial.println("Tick!");
   }
   ```
2. Thường có, nhất là khi nhấn mạnh hoặc nhả chậm. Đó là hiện tượng **dội phím**. Encoder thật
   (Bài 9) cũng có nhiễu kiểu này; firmware dự án dùng bảng giải mã để tự triệt tiêu.
3. Khai báo `unsigned long so_vong = 0;`, cộng `so_vong++` cuối `loop()`, rồi mỗi giây in ra và đặt
   lại về 0. Kết quả thường **vài trăm nghìn vòng/giây**. Vì vậy kiểm tra "đến giờ chưa" gần như
   không tốn thời gian.
</details>

## 7. Liên hệ dự án

* `firmware_esp32/src/main.cpp`: hàm `updateStatusLed(now)` chọn kiểu nháy LED bằng phép tính trên
  `now` (= `millis()`), không dùng `delay()`. Còn `printStatus()` được gọi khi
  `now - last_print_ms >= STATUS_PRINT_PERIOD_MS`, đúng mẫu của bài này.
* Dự án còn tiến thêm một bậc: thay vì một `loop()` làm hết, nó chia thành **nhiều task FreeRTOS**
  chạy trên 2 lõi CPU của ESP32 (điều khiển motor, micro-ROS, LiDAR). Mỗi task giống một `loop()`
  riêng. Bạn không cần học phần đó bây giờ.
