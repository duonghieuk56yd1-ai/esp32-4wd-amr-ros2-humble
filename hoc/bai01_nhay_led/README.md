# Bài 1 — Chương trình đầu tiên: nháy LED và in chữ ra máy tính

## 1. Mục tiêu

Nạp được một chương trình vào ESP32, và hiểu **chương trình ESP32 chạy theo thứ tự nào**.

## 2. Hiểu trước

**ESP32 là gì?** Một máy tính rất nhỏ trên một con chip. Nó không có màn hình, không có hệ điều
hành như laptop. Bạn viết chương trình trên laptop, **biên dịch** (dịch sang mã máy ESP32 hiểu),
rồi **nạp** qua cáp USB. Chương trình nằm trong bộ nhớ flash của ESP32 và tự chạy mỗi khi có điện.

**Hai hàm bắt buộc:**

```
  Cấp điện / bấm EN
        │
        ▼
   ┌─────────┐
   │ setup() │   chạy 1 lần: cài đặt ban đầu
   └────┬────┘
        ▼
   ┌─────────┐
   │ loop()  │◄──┐  chạy xong lại chạy tiếp, mãi mãi
   └────┬────┘   │
        └────────┘
```

**Chân GPIO** (General Purpose Input/Output) là các chân kim loại hai bên board. Mỗi chân có thể là:
* **ngõ ra** (`OUTPUT`): ESP32 đặt chân lên 3,3 V (mức `HIGH`) hoặc 0 V (mức `LOW`);
* **ngõ vào** (`INPUT`): ESP32 đọc xem bên ngoài đang để chân ở mức nào.

Board DevKit có sẵn một **LED xanh nối với GPIO 2**, nên chưa cần lắp thêm gì.

**Serial** là kênh gửi chữ qua cáp USB. ESP32 dùng `Serial.println(...)` để "nói", còn laptop dùng
**Serial Monitor** để "nghe". Hai bên phải cùng **tốc độ** (115200 bit/giây), nếu không chữ sẽ thành
ký tự rác.

## 3. Làm

### 3.1. Tạo thư mục dự án riêng để tự gõ

```bash
mkdir -p ~/hoc_esp32/bai01/src
```

```bash
cd ~/hoc_esp32/bai01
```

Một dự án PlatformIO tối thiểu chỉ cần 2 file:

```
bai01/
├── platformio.ini     ← cấu hình: board gì, tốc độ Serial bao nhiêu
└── src/
    └── main.cpp       ← chương trình của bạn
```

### 3.2. Viết file cấu hình

```bash
gedit platformio.ini
```

Gõ nội dung sau rồi lưu (`Ctrl+S`). Phần sau dấu `;` là chú thích, có thể bỏ:

```ini
[env:esp32dev]
platform = espressif32 @ 6.13.0
board = esp32dev
framework = arduino
monitor_speed = 115200
```

* `board = esp32dev`: loại board, ở đây là ESP32 DevKit.
* `framework = arduino`: viết code theo kiểu Arduino (`setup`, `loop`, `digitalWrite`...).
* `monitor_speed`: tốc độ Serial Monitor, phải bằng số trong `Serial.begin(...)`.

### 3.3. Viết chương trình

```bash
gedit src/main.cpp
```

**Gõ tay** (đừng copy) nội dung của [src/main.cpp](src/main.cpp). Vừa gõ vừa đọc chú thích sau `//`.

### 3.4. Biên dịch

```bash
pio run
```

Lần đầu mất vài phút vì PlatformIO tải công cụ biên dịch cho ESP32. Cuối cùng phải thấy `[SUCCESS]`.

Nếu báo lỗi, đọc **dòng lỗi đầu tiên**. Nó có dạng `src/main.cpp:12:3: error: ...`, nghĩa là dòng
12, cột 3. Lỗi hay gặp: thiếu dấu `;` cuối câu, sai hoa/thường (`serial` thay vì `Serial`), thiếu
dấu `}`.

### 3.5. Cắm ESP32 và nạp

Cắm ESP32 vào laptop bằng cáp USB, rồi kiểm tra laptop đã nhận board:

```bash
ls /dev/ttyUSB*
```

Phải thấy `/dev/ttyUSB0` hoặc tương tự. Sau đó nạp:

```bash
pio run -t upload
```

### 3.6. Mở Serial Monitor

```bash
pio device monitor
```

Thoát bằng `Ctrl+C`.

## 4. Kết quả đúng

* LED xanh trên board nháy đều: sáng nửa giây, tắt nửa giây.
* Terminal in `Da nhay 1 lan`, `Da nhay 2 lan`, ... mỗi giây một dòng.
* Nhấn nút **EN** trên board: dòng `ESP32 da khoi dong!` hiện ra và bộ đếm bắt đầu lại từ 1.

## 5. Nếu sai

| Hiện tượng | Nguyên nhân / cách sửa |
|---|---|
| Không có `/dev/ttyUSB0` | Cáp chỉ để sạc (đổi cáp khác); hoặc gói `brltty` chiếm cổng: `sudo apt remove brltty`, rút ra cắm lại |
| `Permission denied: '/dev/ttyUSB0'` | `sudo usermod -a -G dialout $USER`, rồi **đăng xuất và đăng nhập lại** |
| `Failed to connect to ESP32` | Khi thấy `Connecting....`, nhấn **giữ nút BOOT** cho tới khi bắt đầu `Writing at ...` |
| Serial in ra ký tự rác `⸮⸮⸮` | `monitor_speed` khác `Serial.begin(...)` |
| `could not open port ... busy` | Đang mở Serial Monitor ở terminal khác: `Ctrl+C` ở đó trước khi nạp |

## 6. Tự thử

Mỗi lần sửa code: lưu, `Ctrl+C` để thoát monitor, `pio run -t upload`, rồi `pio device monitor`.

1. Đổi cả hai `delay(500)` thành `delay(100)`. Đèn nháy thế nào? Dòng chữ in ra nhanh hơn hay chậm hơn?
2. Vì sao nhấn **EN** thì bộ đếm quay về 1?
3. Làm đèn **nháy kép**: sáng–tắt nhanh 2 lần, rồi tắt hẳn gần 1 giây, lặp lại.
4. Đổi `Serial.println(" lan")` thành `Serial.print(" lan")`. Điều gì thay đổi?

<details>
<summary>Gợi ý đáp án (chỉ mở sau khi đã tự thử)</summary>

1. Đèn nháy nhanh gấp 5 lần (mỗi chu kỳ 0,2 s), và chữ in ra cũng nhanh gấp 5 lần, vì việc in nằm
   trong cùng `loop()` với việc nháy.
2. Nút EN khởi động lại ESP32. Biến `dem` nằm trong RAM, mà RAM bị xoá khi mất điện hoặc reset.
   Chương trình chạy lại từ `setup()`, và `dem` được gán lại bằng 0.
3. Ví dụ:
   ```cpp
   void loop() {
     digitalWrite(LED_PIN, HIGH); delay(100);
     digitalWrite(LED_PIN, LOW);  delay(100);
     digitalWrite(LED_PIN, HIGH); delay(100);
     digitalWrite(LED_PIN, LOW);  delay(700);
   }
   ```
4. `print` không xuống dòng, nên mọi chữ dính liền thành một dòng rất dài.
</details>

## 7. Liên hệ dự án

Mở `firmware_esp32/src/main.cpp` của dự án robot và tìm hàm `updateStatusLed`. Hàm này cũng chỉ bật
và tắt LED GPIO 2, nhưng theo **nhiều kiểu nháy** để báo trạng thái: nháy nhanh là đang vào Wi-Fi,
nháy chậm là chờ Agent, sáng liên tục là đã kết nối, nháy kép là lỗi động cơ.

Nó **không dùng `delay()`**: robot còn phải đọc encoder, tính PID, gửi dữ liệu cùng lúc, nên không
được phép "đứng chờ". Cách làm việc đó là nội dung của **[Bài 2](../bai02_millis/)**.
