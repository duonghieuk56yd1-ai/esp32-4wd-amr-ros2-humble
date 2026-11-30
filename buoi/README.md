# Lộ trình 12 buổi: từ board ESP32 trơn tới robot tự dẫn đường

Đây là **đường chính** để chạy **toàn bộ dự án**. Mỗi buổi bạn làm một phần **trên chính robot của
dự án**, và hiểu đúng phần code, cấu hình đang dùng trong buổi đó. Hết 12 buổi, robot tự vẽ bản đồ
phòng và tự đi tới điểm bạn chọn, còn bạn hiểu vì sao nó làm được như vậy.

> Thư mục [`hoc/`](../hoc/) là các bài tập nhỏ tách rời (nháy LED, UDP...). **Không bắt buộc.** Chỉ
> mở khi một buổi nhắc tới và bạn muốn hiểu sâu hơn.

## Robot cuối cùng làm được gì

1. **Lái tay:** bấm phím trên laptop → robot chạy qua Wi-Fi, bánh xe 3D trên RViz quay theo.
2. **Vẽ bản đồ (SLAM):** lái robot đi một vòng, LiDAR quét tường, laptop dựng bản đồ phòng.
3. **Tự dẫn đường (Nav2):** bấm một điểm trên bản đồ → robot tự tìm đường, tự đi tới, tự vòng qua
   vật cản.

## Lộ trình

| Buổi | Việc làm | Cần phần cứng | Thời gian |
|---|---|---|---|
| **Giai đoạn A — chỉ có ESP32 + laptop** ||||
| [01](buoi01_hieu_du_an_cai_laptop.md) | Hiểu tổng thể dự án; cài phần mềm laptop; chạy 82 test | Laptop | 2–3 giờ |
| [02](buoi02_firmware_nap_va_doc_log.md) | Hiểu firmware và 3 file cấu hình; nạp vào ESP32; đọc log | ESP32 | 1,5 giờ |
| [03](buoi03_esp32_vao_ros2.md) | ESP32 vào ROS 2: topic, TF, RViz; thử lệnh lái và cơ chế an toàn | ESP32 | 2 giờ |
| [04](buoi04_mo_hinh_xe.md) | Mô hình 3D (URDF) của xe; đo kích thước thật; FreeCAD (tuỳ chọn) | Laptop | 1–3 giờ |
| **Giai đoạn B — có motor, driver, pin** ||||
| [05](buoi05_nguon_dien.md) | Làm hệ thống nguồn an toàn: pin LiPo, 2 mạch hạ áp, cầu chì | Pin, Buck, đồng hồ đo | 2 giờ |
| [06](buoi06_motor_encoder.md) | Đấu motor, driver TB6612, encoder; kiểm tra chiều quay | + motor, driver | 2 giờ |
| [07](buoi07_lai_xe_va_pid.md) | Lái bằng bàn phím; hiểu động học và PID | robot chạy được | 1,5 giờ |
| [08](buoi08_hieu_chinh_odometry.md) | Hiệu chỉnh odometry cho đúng quãng đường, góc quay | thước dây, băng dính | 1,5 giờ |
| **Giai đoạn C — có LiDAR** ||||
| [09](buoi09_lidar.md) | Đấu LiDAR; dữ liệu đi từ ESP32 tới `/scan`; kiểm tra hướng | + LiDAR | 1,5 giờ |
| [10](buoi10_slam_ve_ban_do.md) | Vẽ bản đồ phòng bằng SLAM, lưu bản đồ | robot đầy đủ | 1,5 giờ |
| [11](buoi11_nav2_tu_dan_duong.md) | Nav2: định vị trên bản đồ, tự đi tới đích, tránh vật cản | robot đầy đủ | 2 giờ |
| [12](buoi12_van_hanh_va_nang_cap.md) | Vận hành hằng ngày, xử lý sự cố, hướng nâng cấp | robot đầy đủ | 1 giờ |

Giai đoạn A làm được **ngay bây giờ**. Trong lúc làm, đặt mua linh kiện (danh sách ở
[README chính mục 1](../README.md#1-linh-kiện--dụng-cụ)) để khi xong Buổi 04 là có hàng.

## Mỗi buổi có gì

1. **Mục tiêu**: kết thúc buổi, bạn làm được gì.
2. **Chuẩn bị**: phần cứng, phần mềm cần có.
3. **Hiểu dự án**: những file, tham số, cơ chế của dự án dùng trong buổi này, giải thích kỹ.
4. **Làm**: từng bước; mỗi lệnh có giải thích nó làm gì và **phải thấy gì**.
5. **Kiểm tra cuối buổi**: danh sách đánh dấu. Đủ hết mới sang buổi sau.
6. **Nếu sai**: lỗi hay gặp và cách sửa.
7. **Ghi vào sổ tay**: những con số cần lưu lại cho các buổi sau.

## Sổ tay dự án

Chép bảng này ra giấy hoặc một file riêng, và điền dần qua các buổi:

| Mục | Giá trị | Buổi |
|---|---|---|
| IP laptop | | 02 |
| IP ESP32 | | 02 |
| RSSI Wi-Fi tại chỗ chạy robot (dBm) | | 02 |
| Bán kính bánh đo bằng thước (mm) | | 04 |
| Khoảng cách tâm 2 bánh đo bằng thước (mm) | | 04 |
| Độ cao tia LiDAR so với sàn (mm) | | 04 |
| Áp ra Buck #1 / Buck #2 (V) | | 05 |
| Áp pin đầy (V) | | 05 |
| `MOTOR_*_INVERTED`, `ENCODER_*_INVERTED` cuối cùng | | 06 |
| `WHEEL_RADIUS_M` sau hiệu chỉnh | | 08 |
| `WHEEL_SEPARATION_M` sau hiệu chỉnh | | 08 |
| `LIDAR_ANGLE_CLOCKWISE`, `LIDAR_YAW_OFFSET_DEG` | | 09 |
| Vị trí và hướng xuất phát khi vẽ bản đồ | | 10 |

## Khi bị kẹt

Gửi kèm: **buổi và bước** đang làm, **lệnh đã gõ**, **2 dòng `[STAT]` mới nhất** trong log Serial
của ESP32, và **toàn bộ chữ** trong terminal báo lỗi.
