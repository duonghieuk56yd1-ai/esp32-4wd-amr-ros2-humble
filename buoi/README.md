# Lộ trình 15 buổi: từ board ESP32 trơn tới robot tự dẫn đường

Đây là **đường chính** để chạy **toàn bộ dự án**. Mỗi buổi bạn làm một phần **trên chính robot của
dự án**, và hiểu đúng phần code, cấu hình đang dùng trong buổi đó. Hết 15 buổi, robot tự vẽ bản đồ
phòng và tự đi tới điểm bạn chọn, còn bạn hiểu vì sao nó làm được như vậy.

> Thư mục [`hoc/`](../hoc/) là các bài tập nhỏ tách rời (nháy LED, UDP...). **Không bắt buộc.** Chỉ
> mở khi một buổi nhắc tới và bạn muốn hiểu sâu hơn.

## Robot cuối cùng làm được gì

1. **Lái tay:** bấm phím trên laptop → robot chạy qua Wi-Fi, bánh xe 3D trên RViz quay theo.
2. **Vẽ bản đồ (SLAM):** lái robot đi một vòng, LiDAR quét tường, laptop dựng bản đồ phòng.
3. **Tự dẫn đường (Nav2):** bấm một điểm trên bản đồ → robot tự tìm đường, tự đi tới, tự vòng qua
   vật cản.

## Lộ trình

Thứ tự được sắp để **thấy kết quả sớm**: có ESP32 + LiDAR là vẽ được bản đồ (Buổi 06), trước khi phải
lắp khung xe, motor và pin.

| Buổi | Việc làm | Cần có | Thời gian |
|---|---|---|---|
| **Giai đoạn A — chỉ có ESP32 + laptop** ||||
| [01](buoi01_hieu_du_an_cai_laptop.md) | Hiểu tổng thể dự án; cài phần mềm laptop; chạy test tự động | Laptop | 2–3 giờ |
| [02](buoi02_firmware_nap_va_doc_log.md) | Hiểu firmware và 3 file cấu hình; nạp vào ESP32; đọc log | ESP32 | 1,5 giờ |
| [03](buoi03_esp32_vao_ros2.md) | ESP32 vào ROS 2: topic, TF, RViz; thử lệnh lái và cơ chế an toàn | ESP32 | 2 giờ |
| [04](buoi04_mo_hinh_xe.md) | Mô hình 3D (URDF) của xe; những con số phải khớp firmware; FreeCAD (tuỳ chọn) | Laptop | 1–3 giờ |
| **Giai đoạn B — có LiDAR** (chưa cần khung xe, motor, pin) ||||
| [05](buoi05_lidar_lds006.md) | LiDAR **LDS-006**: đấu nối, MOSFET điều tốc motor quét, `/scan` trên RViz, kiểm tra hướng | + LDS-006, MOSFET | 2 giờ |
| [06](buoi06_slam_cam_tay.md) | **Vẽ bản đồ cầm tay** bằng SLAM, chỉ với LiDAR; lưu bản đồ | + sạc dự phòng | 1,5 giờ |
| **Giai đoạn C — có khung, motor, driver, pin** ||||
| [07](buoi07_lap_khung_xe.md) | Kiểm tra linh kiện khi nhận; lắp khung xe; cân bằng; đo kích thước thật | Linh kiện cơ khí | 2–4 giờ |
| [08](buoi08_nguon_dien.md) | Làm hệ thống nguồn an toàn: pin LiPo, cầu chì, 2 mạch hạ áp, GND hình sao | Pin, mạch hạ áp, đồng hồ đo | 2 giờ |
| [09](buoi09_motor_encoder.md) | Đấu motor, driver TB6612, encoder; kiểm tra chiều quay | + motor, driver | 2 giờ |
| [10](buoi10_lai_xe_va_pid.md) | Lái bằng bàn phím; hiểu động học và PID | Robot chạy được | 1,5 giờ |
| [11](buoi11_hieu_chinh_odometry.md) | Hiệu chỉnh odometry cho đúng quãng đường, góc quay | Thước dây, băng dính | 1,5 giờ |
| **Giai đoạn D — robot hoàn chỉnh** ||||
| [12](buoi12_lidar_tren_xe.md) | Gắn LiDAR lên xe: hướng so với mũi xe, vị trí, khớp thời gian với odometry | Robot + LiDAR | 1 giờ |
| [13](buoi13_slam_ve_ban_do.md) | Vẽ bản đồ phòng bằng SLAM **trên robot**, lưu bản đồ | Robot đầy đủ | 1,5 giờ |
| [14](buoi14_nav2_tu_dan_duong.md) | **Nav2: tự đi tới đích, tránh vật cản. Đích cuối của dự án** | Robot đầy đủ | 2 giờ |
| [15](buoi15_van_hanh_va_nang_cap.md) | Vận hành hằng ngày, dò lỗi theo tầng, hướng nâng cấp | Robot đầy đủ | 1 giờ |

## Phụ lục (tra cứu khi cần)

| Phụ lục | Nội dung | Đọc khi |
|---|---|---|
| [A — Mua linh kiện](phu_luc_a_mua_linh_kien.md) | Từng món: thông số bắt buộc, dễ mua nhầm gì, lỡ mua khác thì sửa đâu; dụng cụ; yêu cầu laptop | **Ngay khi bắt đầu Buổi 01**, để kịp đặt hàng |
| [B — Kỹ năng cơ bản](phu_luc_b_ky_nang_co_ban.md) | Terminal Linux, sửa file, Git, đồng hồ vạn năng, hàn, đấu dây, an toàn pin LiPo | Trước Buổi 01 (terminal), Buổi 05 (hàn MOSFET, đo thông mạch) và Buổi 07–08 (đo, hàn) |
| [C — Đọc hiểu mã nguồn](phu_luc_c_doc_hieu_ma_nguon.md) | Từng file của dự án; một lệnh lái đi qua những file nào; muốn sửa X thì mở file nào | Khi một buổi nhắc tới file đó, hoặc khi muốn sửa dự án |
| [D — Từ điển thuật ngữ](phu_luc_d_tu_dien_thuat_ngu.md) | ROS 2, robot tự hành, firmware, điện tử, mạng | Gặp từ lạ |

## Gợi ý lịch làm

| Tuần | Việc |
|---|---|
| 1 | Buổi 01–04; **đặt mua linh kiện** theo Phụ lục A ngay ngày đầu |
| 2 | Buổi 05–06 (đã có LiDAR): vẽ bản đồ cầm tay |
| 3 | (hàng về) Buổi 07–09 |
| 4 | Buổi 10–12 |
| 5 | Buổi 13–15 |

Mỗi ngày 1 buổi là vừa. Không sang buổi sau khi mục **Kiểm tra cuối buổi** chưa đánh dấu đủ: lỗi
của buổi trước sẽ làm buổi sau khó dò hơn nhiều.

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
| Màu dây TX/RX/5V/GND và 2 dây motor của LiDAR | | 05 |
| `LIDAR_ANGLE_CLOCKWISE`; `lspd`, `lduty` khi chạy ổn định | | 05 |
| Tên file bản đồ cầm tay | | 06 |
| Bán kính bánh, đo bằng thước (mm) | | 04, 07 |
| Khoảng cách tâm 2 bánh, đo bằng thước (mm) | | 04, 07 |
| Độ cao mặt quét LiDAR so với sàn (mm) | | 04, 07 |
| LiDAR cách trục bánh (mm) | | 07 |
| `robot_radius` (m) | | 07 |
| Số tick đo được cho 1 vòng bánh | | 07, 09 |
| Áp ra Buck #1 / Buck #2 (V) | | 08 |
| Áp pin đầy (V) | | 08 |
| `MOTOR_*_INVERTED`, `ENCODER_*_INVERTED` cuối cùng | | 09 |
| `WHEEL_RADIUS_M` sau hiệu chỉnh | | 11 |
| `WHEEL_SEPARATION_M` sau hiệu chỉnh | | 11 |
| `LIDAR_YAW_OFFSET_DEG`, `lidar_height`, `lidar_x` | | 12 |
| Vị trí và hướng xuất phát khi vẽ bản đồ trên robot | | 13 |

## Khi bị kẹt

Gửi kèm: **buổi và bước** đang làm, **lệnh đã gõ**, **2 dòng `[STAT]` mới nhất** trong log Serial
của ESP32, và **toàn bộ chữ** trong terminal báo lỗi.
