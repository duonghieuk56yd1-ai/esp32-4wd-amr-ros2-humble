# Mô hình 3D xe AMR (dựng lại từ ảnh)

| File | Mở bằng |
|---|---|
| `AMR_2WD_LDS006.FCStd` | FreeCAD (0.21 trở lên). Cây bên trái chia 5 nhóm: Khung, Banh xe, Dong co, LiDAR, Mach dien |
| `AMR_2WD_LDS006.step` | Bản dự phòng, mở được bằng FreeCAD, SolidWorks, Fusion 360 |
| `AMR_2WD_LDS006_preview.png` | Ảnh xem nhanh |

Hệ trục giống ROS: **X = phía trước, Y = bên trái, Z = lên**, gốc là mặt đất ngay dưới tâm trục 2 bánh.

**Kích thước là ước lượng từ ảnh**, chưa đo thật. Số chính (mm):

| Chi tiết | Giá trị |
|---|---|
| Bánh chủ động | Ø85, rộng 38; tâm 2 bánh cách nhau 210 |
| Motor | JGB37-520 có encoder, gá chữ L dưới tấm dưới |
| Tấm dưới (mica 5 mm) | dài 300, rộng 240 (đoạn sau hẹp 160 để chừa chỗ bánh), mặt dưới cao 63 |
| Tấm trên | dài 240, rộng 210, cách tấm dưới 60, ty ren M4 |
| Bánh mắt trâu | Ø32, cách trục bánh 140 về phía trước |
| LiDAR LDS-006 | trên 4 cột đồng 35 mm, cách trục bánh 95 về phía trước; tia laser cao khoảng 206 |

Muốn sửa cho đúng xe thật: đo bằng thước, sửa bảng `P = dict(...)` đầu file `build_amr.py`, rồi chạy:

```bash
pip install cadquery pillow matplotlib numpy-stl
python build_amr.py out && python make_fcstd.py out
```
