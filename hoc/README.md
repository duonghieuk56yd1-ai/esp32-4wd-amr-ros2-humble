# Học từng bước: từ nháy LED tới robot ROS 2

Thư mục này gồm **11 bài**, mỗi bài **chỉ một mục tiêu**. Bạn tự gõ một chương trình nhỏ, tự chạy,
tự thấy kết quả, rồi mới sang bài sau. Học xong, mọi file trong dự án chính (`firmware_esp32/`,
`ros2_ws/`) sẽ không còn là "hộp đen": bạn sẽ nhận ra từng đoạn mình đã từng tự viết.

**Chỉ cần:** board ESP32 DevKit, cáp USB **có truyền dữ liệu**, laptop Ubuntu 22.04 đã cài ROS 2
Humble và PlatformIO, 2 sợi dây cắm (jumper) cho Bài 9.

## Lộ trình

| Bài | Mục tiêu duy nhất | Làm trên | Thời gian |
|---|---|---|---|
| [01](bai01_nhay_led/) | Nạp chương trình đầu tiên, hiểu `setup()` / `loop()` và Serial | ESP32 | 30 phút |
| [02](bai02_millis/) | Làm **nhiều việc cùng lúc** bằng `millis()` thay cho `delay()` | ESP32 | 30 phút |
| [03](bai03_wifi/) | Đưa ESP32 **vào mạng Wi-Fi** và đọc IP | ESP32 | 30 phút |
| [04](bai04_udp/) | ESP32 **gửi tin nhắn qua Wi-Fi** tới laptop (UDP) | ESP32 + laptop | 45 phút |
| [05](bai05_ros2_co_ban/) | Hiểu **node, topic, message** của ROS 2 bằng các lệnh có sẵn | Laptop | 45 phút |
| [06](bai06_node_python/) | Tự viết **node ROS 2** gửi và nhận tin (Python) | Laptop | 1 giờ |
| [07](bai07_microros_gui/) | ESP32 **gửi dữ liệu vào ROS 2** qua micro-ROS Agent | ESP32 + laptop | 1 giờ |
| [08](bai08_microros_nhan/) | ESP32 **nhận lệnh từ ROS 2** (bật/tắt LED) | ESP32 + laptop | 45 phút |
| [09](bai09_encoder/) | **Đếm xung encoder** bằng ngắt, hiểu tín hiệu A/B | ESP32 + 2 dây | 1 giờ |
| [10](bai10_urdf/) | Tự viết **URDF** đơn giản và xem trên RViz | Laptop | 1 giờ |
| [11](bai11_ghep_lai/) | **Ghép tất cả**: chạy dự án đầy đủ và nhận ra từng phần | ESP32 + laptop | 1 giờ |

Nên học **theo đúng thứ tự**: mỗi bài dùng kiến thức của bài trước. Mỗi ngày làm 1–2 bài là vừa.

## Mỗi bài có gì

Mỗi thư mục `baiXX_.../` có một file `README.md` theo cùng một khuôn:

1. **Mục tiêu**: một câu, bài này xong bạn làm được gì.
2. **Hiểu trước**: kiến thức cần biết, giải thích đơn giản.
3. **Làm**: từng bước, gõ gì, ở đâu.
4. **Kết quả đúng**: bạn phải nhìn thấy gì.
5. **Nếu sai**: lỗi hay gặp và cách sửa.
6. **Tự thử**: vài thay đổi nhỏ để hiểu sâu hơn (có gợi ý đáp án ở cuối bài).
7. **Liên hệ dự án**: đoạn tương ứng trong dự án robot.

Các bài ESP32 có sẵn **code mẫu** trong `src/main.cpp`. Cách học tốt nhất:

* **Gõ lại bằng tay** vào một thư mục riêng (ví dụ `~/hoc_esp32/bai01`) theo hướng dẫn trong bài.
  Gõ chậm, đọc chú thích từng dòng.
* Chỉ mở code mẫu để **so sánh** khi bị lỗi.

## Chuẩn bị một lần trước khi học

**1. Lấy code về laptop** (nếu chưa có):

```bash
cd ~
```

```bash
git clone -b claude/sweet-einstein-i4f24j https://github.com/duonghieuk56yd1-ai/esp32-4wd-amr-ros2-humble.git
```

**2. Khai báo Wi-Fi một lần, dùng cho các bài 3, 4, 7, 8:**

```bash
cd ~/esp32-4wd-amr-ros2-humble/hoc
```

```bash
cp wifi_local.h.example wifi_local.h
```

```bash
gedit wifi_local.h
```

Sửa 3 dòng: tên Wi-Fi, mật khẩu, IP laptop. Bài 3 hướng dẫn cách lấy IP laptop; tạm thời để nguyên
nếu chưa biết. File `wifi_local.h` đã được Git bỏ qua, nên mật khẩu không bị đẩy lên GitHub.

**3. Kiểm tra công cụ:**

```bash
pio --version
```

```bash
printenv ROS_DISTRO
```

Lệnh thứ nhất in ra phiên bản PlatformIO; lệnh thứ hai in `humble`. Nếu thiếu, cài theo
[README chính](../README.md) mục 4.1 (ROS 2) và 4.6 (PlatformIO).

## Khi bị kẹt

Gửi kèm 3 thứ: **đang ở bài nào, bước nào**, **lệnh đã gõ**, và **toàn bộ chữ in ra trong terminal**
(copy, không chỉ chụp một phần).
