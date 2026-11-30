# Bài 4 — ESP32 gửi tin nhắn qua Wi-Fi tới laptop (UDP)

## 1. Mục tiêu

ESP32 gửi một dòng chữ qua Wi-Fi mỗi giây, laptop nhận và in ra. Bạn hiểu **cổng (port)**, **UDP**
và **tường lửa**: ba thứ quyết định robot có "nói chuyện" được với laptop hay không.

## 2. Hiểu trước

**IP là số nhà, cổng là số phòng.** Trên laptop có nhiều chương trình cùng dùng mạng. Mỗi chương
trình nghe ở một **cổng** riêng (số từ 1 tới 65535). Gói tin phải ghi đủ **IP + cổng** thì mới tới
đúng chương trình:

```
ESP32 ──gói UDP──► 192.168.1.100 : 9999  ──► chương trình nhan_udp.py
                   (IP laptop)    (cổng)
```

Trong dự án robot có 2 "phòng" trên laptop:
* cổng **8888**: micro-ROS Agent (Bài 7);
* cổng **8889**: dữ liệu LiDAR.

**UDP giống gửi bưu thiếp:** viết, ném vào hòm thư, xong. **Không có xác nhận** người nhận đã nhận
được chưa. Đổi lại, nó **rất nhanh** và đơn giản. Rất hợp với dữ liệu gửi liên tục như vị trí robot
hay vòng quét LiDAR: mất một gói thì gói sau (vài chục ms sau) đã tới, không cần gửi lại gói cũ.
(TCP thì giống gọi điện thoại: có xác nhận, gửi lại khi mất, nhưng chậm hơn và có thể bị "đứng" chờ.)

**Tường lửa (`ufw`)** trên Ubuntu có thể chặn gói tin đi vào laptop. Nếu bị chặn, ESP32 vẫn báo
"đã gửi" (vì UDP không biết người nhận có nhận hay không), nhưng laptop không thấy gì. Phải **mở
cổng** cho phép đi vào.

## 3. Làm

### 3.1. Laptop: mở cổng và chạy chương trình nhận

Mở **terminal 1** (laptop):

```bash
sudo ufw allow 9999/udp
```

Nếu `ufw` đang tắt, lệnh chỉ lưu luật lại; vẫn nên chạy. Kiểm tra bằng `sudo ufw status`.

Chạy chương trình nhận (đọc chú thích trong [nhan_udp.py](nhan_udp.py) trước):

```bash
cd ~/esp32-4wd-amr-ros2-humble/hoc/bai04_udp
```

```bash
python3 nhan_udp.py
```

Terminal in `Dang nghe UDP cong 9999...` rồi đứng chờ. Để nguyên.

> Cách khác không cần Python: `nc -u -l 9999` (netcat) cũng in ra mọi gói nhận được.

### 3.2. ESP32: gửi

Mở **terminal 2**:

```bash
mkdir -p ~/hoc_esp32/bai04/src ~/hoc_esp32/bai04/include && cd ~/hoc_esp32/bai04
```

```bash
cp ~/hoc_esp32/bai01/platformio.ini .
```

```bash
cp ~/esp32-4wd-amr-ros2-humble/hoc/wifi_local.h include/
```

Kiểm tra `LAPTOP_IP` trong `include/wifi_local.h` đúng với `hostname -I` của laptop. Gõ
`src/main.cpp` theo [src/main.cpp](src/main.cpp), rồi:

```bash
pio run -t upload && pio device monitor
```

## 4. Kết quả đúng

Terminal 2 (ESP32):

```
ESP32 co IP 192.168.1.123 -> se gui toi laptop 192.168.1.100:9999
Gui tin so 1 -> da phat di
Gui tin so 2 -> da phat di
```

Terminal 1 (laptop):

```
[192.168.1.123:57283] 49 byte: Xin chao laptop! Tin so 1, ESP32 da chay 2875 ms
[192.168.1.123:57283] 49 byte: Xin chao laptop! Tin so 2, ESP32 da chay 3875 ms
```

**Bạn vừa làm điều robot làm**: ESP32 đóng gói dữ liệu và bắn qua Wi-Fi tới đúng IP + cổng của
laptop.

## 5. Nếu sai

ESP32 báo `da phat di` nhưng laptop **không thấy gì**. Kiểm tra theo thứ tự:

1. `LAPTOP_IP` trong `include/wifi_local.h` có đúng `hostname -I` không? Sửa thì nhớ nạp lại.
2. Tường lửa: `sudo ufw status` có dòng `9999/udp ALLOW` không?
3. Laptop và ESP32 cùng mạng? Từ laptop chạy `ping <IP ESP32>` (Bài 3).
4. Chương trình nhận đang chạy? Terminal 1 phải hiện `Dang nghe UDP cong 9999...`.

| Hiện tượng khác | Cách sửa |
|---|---|
| `python3 nhan_udp.py` báo `Address already in use` | Một chương trình khác đang giữ cổng 9999 (ví dụ `nc` chưa tắt): tắt nó đi |
| ESP32 báo `LAPTOP_IP sai dinh dang` | Viết dạng `"192.168.1.100"`: 4 số, có ngoặc kép, không có dấu cách |

## 6. Tự thử

1. Tắt chương trình nhận (`Ctrl+C` ở terminal 1). ESP32 có biết không? Vì sao?
2. Đổi `CONG_LAPTOP` thành `8888` trong code ESP32, nạp lại (giữ nguyên chương trình nhận ở 9999).
   Laptop nhận được gì?
3. Gửi kèm độ mạnh sóng Wi-Fi: thêm `WiFi.RSSI()` vào tin nhắn.

<details>
<summary>Gợi ý đáp án</summary>

1. **Không biết**: ESP32 vẫn in `da phat di`. UDP không có xác nhận; `endPacket()` trả về 1 chỉ có
   nghĩa gói đã rời ESP32. Vì vậy dự án robot phải **tự** kiểm tra kết nối: nếu quá 1,5 giây không
   nhận được gì từ laptop, nó coi là mất liên lạc (Bài 7 sẽ gặp lại).
2. Không nhận được gì: gói tới "phòng 8888", mà không ai nghe ở đó (hoặc tường lửa chặn). Sai cổng
   cũng giống như sai IP.
3. `udp.printf("Tin so %d, RSSI %d dBm\n", so_tin, (int)WiFi.RSSI());`
</details>

## 7. Liên hệ dự án

* `firmware_esp32/src/lidar_task.cpp` gửi **mỗi vòng quét LiDAR** thành **một gói UDP** tới laptop
  cổng 8889, giống hệt bài này. Chỉ khác là nội dung không phải chữ, mà là dãy số nhị phân
  (khoảng cách 360 tia) cho gọn.
* `ros2_ws/src/amr_lidar_bridge/amr_lidar_bridge/bridge_node.py` là "nhan_udp.py phiên bản xịn": nó
  nghe cổng 8889, giải mã gói, rồi đưa vào ROS 2 thành topic `/scan`.
* Lệnh `sudo ufw allow 8888/udp` và `8889/udp` trong README chính chính là bước 3.1 của bài này.
