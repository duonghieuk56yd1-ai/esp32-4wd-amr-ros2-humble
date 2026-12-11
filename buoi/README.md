# Lộ trình 12 buổi: từ xe đã lắp xong tới robot tự dẫn đường

Đây là **đường chính** để chạy **toàn bộ dự án** trên chiếc xe **đã lắp đủ phần cứng**: ESP32 trên đế
mở rộng, L298N (giữ jumper), 2 motor có encoder, bánh Ø110 mm, LiDAR LDS-006 4 dây, pin 3S + 1 mạch hạ
áp 5 V. Mỗi buổi làm một phần và hiểu đúng phần code đang dùng. Hết 12 buổi, robot tự vẽ bản đồ phòng
và tự đi tới điểm bạn chọn.

**Quy ước:** mọi việc sửa code, build, nạp, xem log đều làm trong **VS Code + PlatformIO** (nút ✓ Build,
→ Upload, 🔌 Serial Monitor ở thanh dưới; lấy code mới bằng panel **Source Control**). Lệnh ROS gõ trong
Terminal của VS Code (**Ctrl+`**).

> Thư mục [`hoc/`](../hoc/) là các bài tập nhỏ tách rời. **Không bắt buộc.**

## Robot cuối cùng làm được gì

1. **Lái tay:** bấm phím trên laptop → robot chạy qua Wi-Fi, bánh xe 3D trên RViz quay theo.
2. **Vẽ bản đồ (SLAM):** lái robot đi một vòng, LiDAR quét tường, laptop dựng bản đồ phòng.
3. **Tự dẫn đường (Nav2):** bấm một điểm trên bản đồ → robot tự tìm đường, tự đi tới, tự vòng qua
   vật cản.

## Lộ trình

| Buổi | Việc làm | Thời gian |
|---|---|---|
| **A — Chuẩn bị** |||
| [01](buoi01_hieu_du_an_cai_laptop.md) | Hiểu tổng thể dự án; cài ROS 2, VS Code + PlatformIO; chạy test tự động | 2–3 giờ |
| [02](buoi02_kiem_tra_xe_da_lap.md) | Đối chiếu dây với sơ đồ; đo 5 bước trước khi bật; chỉnh buck 5,0 V | 1 giờ |
| [03](buoi03_firmware_vscode.md) | Firmware: Wi-Fi, IP laptop; Build/Upload/Monitor bằng VS Code; đọc `[STAT]` | 1,5 giờ |
| [04](buoi04_esp32_vao_ros2.md) | ESP32 vào ROS 2: topic, TF, RViz; thử cơ chế an toàn (kê bánh) | 1,5 giờ |
| **B — Cho xe chạy** |||
| [05](buoi05_encoder_motor.md) | Chỉnh chiều encoder và motor (4 cờ `*_INVERTED`) | 1 giờ |
| [06](buoi06_lai_xe_va_pid.md) | Lái bằng bàn phím; động học và PID | 1,5 giờ |
| [07](buoi07_mo_hinh_xe_urdf.md) | Mô hình URDF khớp xe thật; trả lời "URDF viết thế nào" | 1 giờ |
| [08](buoi08_hieu_chinh_odometry.md) | Hiệu chỉnh odometry: đi 1 m, quay 5 vòng | 1,5 giờ |
| **C — Tự hành** |||
| [09](buoi09_lidar.md) | LiDAR: `/scan`, hướng so với mũi xe, khớp odometry | 1,5 giờ |
| [10](buoi10_slam_ve_ban_do.md) | Vẽ bản đồ phòng bằng SLAM, lưu bản đồ | 1,5 giờ |
| [11](buoi11_nav2_tu_dan_duong.md) | **Nav2: tự đi tới đích, tránh vật cản** | 2 giờ |
| [12](buoi12_van_hanh_va_trinh_bay.md) | Vận hành hằng ngày, dò lỗi theo tầng, trình bày, nâng cấp | 1 giờ |

Sơ đồ đấu dây trực quan: <https://claude.ai/artifact/FhRZbSpnSi4Efttw7vyPNb>

## Bài giảng tổng kết

[**Bài giảng tổng kết**](bai_giang_tong_ket.md): hệ thống lại cả dự án từ điện, motor, encoder tới
micro-ROS, TF, SLAM, Nav2 và chế độ không encoder, kèm ví dụ bằng số của xe, bảng dò lỗi và câu hỏi tự
kiểm tra. Đọc khi ôn lại hoặc trước khi trình bày.

## Phụ lục (tra cứu khi cần)

| Phụ lục | Nội dung | Đọc khi |
|---|---|---|
| [A — Mua linh kiện](phu_luc_a_mua_linh_kien.md) | Từng món: thông số bắt buộc, dễ mua nhầm gì, lỡ mua khác thì sửa đâu; dụng cụ; yêu cầu laptop | Khi cần thay linh kiện |
| [B — Kỹ năng cơ bản](phu_luc_b_ky_nang_co_ban.md) | Terminal Linux, sửa file, Git, đồng hồ vạn năng, hàn, đấu dây, an toàn pin | Trước Buổi 01 (terminal) và Buổi 02 (đo điện) |
| [C — Đọc hiểu mã nguồn](phu_luc_c_doc_hieu_ma_nguon.md) | Từng file của dự án; một lệnh lái đi qua những file nào; muốn sửa X thì mở file nào | Khi một buổi nhắc tới file đó, hoặc khi muốn sửa dự án |
| [D — Từ điển thuật ngữ](phu_luc_d_tu_dien_thuat_ngu.md) | ROS 2, robot tự hành, firmware, điện tử, mạng | Gặp từ lạ |
| [E — Chạy khi encoder chưa hoạt động](phu_luc_e_chay_khong_encoder.md) | Chế độ vòng hở `USE_WHEEL_ENCODERS 0`, SLAM và Nav2 `encoders:=false`, đo encoder bằng đồng hồ | Xoay bánh mà `tick` không đổi |

## Gợi ý lịch làm

| Tuần | Việc |
|---|---|
| 1 | Buổi 01–04 |
| 2 | Buổi 05–08 |
| 3 | Buổi 09–12 |

Mỗi ngày 1 buổi là vừa. Không sang buổi sau khi mục **Kiểm tra cuối buổi** chưa đánh dấu đủ.

## Mỗi buổi có gì

1. **Mục tiêu**: kết thúc buổi, bạn làm được gì.
2. **Chuẩn bị**: phần cứng, phần mềm cần có.
3. **Hiểu dự án**: những file, tham số, cơ chế của dự án dùng trong buổi này, giải thích kỹ.
4. **Làm**: từng bước; mỗi lệnh có giải thích nó làm gì và **phải thấy gì**.
5. **Kiểm tra cuối buổi**: danh sách đánh dấu. Đủ hết mới sang buổi sau.
6. **Nếu sai**: lỗi hay gặp và cách sửa.
7. **Ghi vào sổ tay**: những con số cần lưu lại cho các buổi sau.

## Sổ tay dự án

| Mục | Giá trị | Buổi |
|---|---|---|
| Áp pin đầy / áp buck / áp dây đỏ LiDAR khi quay (V) | | 02 |
| Số đo xe nếu khác bảng Buổi 02 (bánh, tâm 2 bánh, LiDAR) | | 02, 07 |
| IP laptop, IP ESP32 | | 03 |
| RSSI Wi-Fi tại chỗ chạy robot (dBm) | | 03 |
| `lspd` khi LiDAR ổn định | | 03, 09 |
| `MOTOR_*_INVERTED`, `ENCODER_*_INVERTED` cuối cùng | | 05 |
| Số tick đo được cho 1 vòng bánh | | 05 |
| PID nếu đã sửa | | 06 |
| `WHEEL_RADIUS_M`, `WHEEL_SEPARATION_M` sau hiệu chỉnh | | 08 |
| `LIDAR_ANGLE_CLOCKWISE`, `LIDAR_YAW_OFFSET_DEG`, `lidar_height`, `lidar_x` | | 09 |
| Vị trí và hướng xuất phát khi vẽ bản đồ | | 10 |

## Khi bị kẹt

Gửi kèm: **buổi và bước** đang làm, **lệnh đã gõ**, **2 dòng `[STAT]` mới nhất** trong log Serial
của ESP32, và **toàn bộ chữ** trong terminal báo lỗi.
