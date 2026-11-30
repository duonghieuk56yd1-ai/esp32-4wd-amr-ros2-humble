# Bài 3 — Đưa ESP32 vào mạng Wi-Fi

## 1. Mục tiêu

ESP32 tự kết nối vào Wi-Fi nhà bạn, in ra **địa chỉ IP** của nó, và bạn hiểu IP dùng để làm gì.

## 2. Hiểu trước

**Mạng Wi-Fi giống một khu phố, IP là số nhà.** Router (cục phát Wi-Fi) cấp cho mỗi thiết bị một số
nhà, gọi là **địa chỉ IP**, ví dụ:

```
                 Router 192.168.1.1
                 ┌──────┴──────┐
     Laptop 192.168.1.100    ESP32 192.168.1.123
```

Muốn gửi gì cho ai thì phải biết IP của người đó. Trong dự án robot, ESP32 phải biết **IP laptop**
để gửi dữ liệu tới (đó là `LAPTOP_IP` / `AGENT_IP`).

**Hai thiết bị phải ở cùng một mạng** (thường là cùng 3 số đầu, ví dụ `192.168.1.x`) thì mới nói
chuyện trực tiếp được.

**ESP32 chỉ dùng Wi-Fi 2.4 GHz**, không dùng được 5 GHz. Mạng "Khách/Guest" thường chặn thiết bị
nói chuyện với nhau, nên đừng dùng.

**RSSI** là độ mạnh sóng, đơn vị dBm, luôn là số âm. Càng gần 0 càng mạnh:

| RSSI | Chất lượng |
|---|---|
| −30 tới −60 | Rất tốt |
| −60 tới −70 | Dùng được |
| dưới −75 | Yếu: robot dễ mất kết nối |

**Tại sao để mật khẩu trong file riêng?** Code sẽ được đẩy lên GitHub cho mọi người xem. Tách mật
khẩu ra file `wifi_local.h` (đã được Git bỏ qua), code vẫn chia sẻ được mà mật khẩu không bị lộ.

## 3. Làm

### 3.1. Lấy IP của laptop

Kết nối laptop vào Wi-Fi 2.4 GHz mà ESP32 sẽ dùng, rồi chạy:

```bash
hostname -I
```

Lệnh in ra một hoặc vài địa chỉ. Chọn địa chỉ dạng `192.168.x.x` hoặc `10.x.x.x`. Bỏ qua
`172.17.x.x` (của Docker, nếu có).

Có thể xem thêm chi tiết với `ip addr`: tìm khối của card Wi-Fi (tên bắt đầu bằng `wl`, ví dụ
`wlo1`), dòng `inet 192.168.1.100/24`.

### 3.2. Khai báo Wi-Fi

Nếu chưa làm ở phần "Chuẩn bị" của [hoc/README.md](../README.md):

```bash
cd ~/esp32-4wd-amr-ros2-humble/hoc
```

```bash
cp wifi_local.h.example wifi_local.h
```

```bash
gedit wifi_local.h
```

Điền đúng tên Wi-Fi (phân biệt HOA/thường, có dấu cách thì giữ nguyên), mật khẩu, và IP laptop vừa
lấy. Lưu lại.

### 3.3. Tạo dự án và gõ code

```bash
mkdir -p ~/hoc_esp32/bai03/src ~/hoc_esp32/bai03/include && cd ~/hoc_esp32/bai03
```

```bash
cp ~/hoc_esp32/bai01/platformio.ini .
```

```bash
cp ~/esp32-4wd-amr-ros2-humble/hoc/wifi_local.h include/
```

Thư mục `include/` của dự án PlatformIO là nơi đặt file `.h`; dòng `#include "wifi_local.h"` sẽ tìm
thấy file ở đó.

Gõ `src/main.cpp` theo [src/main.cpp](src/main.cpp). Chú ý cách code **chỉ báo lúc trạng thái thay
đổi** (biến `da_ket_noi`), thay vì in liên tục.

```bash
pio run -t upload && pio device monitor
```

## 4. Kết quả đúng

```
Dang ket noi Wi-Fi: TenWiFi
Trang thai: CHUA KET NOI

=== DA VAO MANG WI-FI ===
IP cua ESP32   : 192.168.1.123
IP cua router  : 192.168.1.1
Dia chi MAC    : 24:6F:28:AA:BB:CC
Trang thai: DA KET NOI | RSSI: -52 dBm
```

* LED nháy **nhanh** khi đang kết nối, **sáng liên tục** khi đã vào mạng.
* **Ghi lại IP của ESP32**, vì sẽ dùng ở bước kiểm tra dưới đây.

Kiểm tra từ laptop rằng hai máy "thấy" nhau (thay bằng IP ESP32 của bạn):

```bash
ping -c 5 192.168.1.123
```

Phải thấy 5 dòng `64 bytes from 192.168.1.123: ... time=5 ms` và `0% packet loss`.

## 5. Nếu sai

| Hiện tượng | Nguyên nhân / cách sửa |
|---|---|
| Biên dịch báo `Chua co wifi_local.h` | Chưa chép file vào `include/` (bước 3.3) |
| `KHONG THAY MANG` | Sai tên Wi-Fi; mạng 5 GHz; ESP32 quá xa router |
| `KET NOI THAT BAI` | Sai mật khẩu |
| Kết nối được nhưng `ping` không trả lời | Laptop và ESP32 khác mạng (so 3 số đầu IP); mạng Guest chặn thiết bị nói chuyện với nhau |
| RSSI dưới −75 | Đưa ESP32 lại gần router |

## 6. Tự thử

1. Tắt router (hoặc tắt điểm phát Wi-Fi) khoảng 10 giây rồi bật lại. ESP32 báo gì? Có cần nhấn EN
   không?
2. Cầm ESP32 đi ra xa router, xem RSSI thay đổi thế nào.
3. Bấm EN vài lần. IP của ESP32 có đổi không? Vì sao **IP laptop** đổi thì phải sửa `wifi_local.h`
   và nạp lại?

<details>
<summary>Gợi ý đáp án</summary>

1. ESP32 in `MAT WI-FI`, LED nháy nhanh, rồi **tự kết nối lại** khi router bật (thư viện Wi-Fi của
   ESP32 mặc định tự kết nối lại). Không cần nhấn EN.
2. RSSI giảm dần (càng âm càng yếu). Dưới khoảng −80 dBm thì bắt đầu mất kết nối.
3. Thường **không đổi**: router nhớ MAC của ESP32 và cấp lại IP cũ, nhưng không đảm bảo. IP laptop
   cũng có thể đổi. ESP32 chỉ biết IP laptop qua `LAPTOP_IP` được viết sẵn lúc nạp, nên IP laptop
   đổi thì ESP32 sẽ gửi nhầm chỗ. Cách chắc ăn: đặt **IP cố định** cho laptop trong trang quản trị
   router (DHCP reservation).
</details>

## 7. Liên hệ dự án

* `firmware_esp32/include/secrets.h`: cùng ý tưởng `wifi_local.h`; bạn điền vào `secrets_local.h`.
* `firmware_esp32/src/microros_task.cpp`: tìm dòng `Wi-Fi OK: IP %s, RSSI %d dBm`. Đây là dòng log
  bạn sẽ thấy khi chạy robot thật, in đúng những thông tin bài này in.
* `WiFi.setSleep(false)` cũng có trong dự án: tiết kiệm điện Wi-Fi làm gói tin trễ hàng trăm ms,
  robot sẽ tưởng mất kết nối.
