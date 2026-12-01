# Mô hình 3D khung xe (chuyển từ SolidWorks sang FreeCAD)

Dựng lại **đúng theo file `solidworks/Assem11.SLDASM`** (SolidWorks 2018, lắp ráp `Assem1`), không ước lượng.

| File | Mở bằng |
|---|---|
| `Assem1.FCStd` | FreeCAD 0.21 trở lên |
| `Assem1.step` | Bản dự phòng: FreeCAD, SolidWorks, Fusion 360 |
| `Assem1_preview.png` | Ảnh xem nhanh |
| `solidworks/` | File gốc và ảnh xem trước SolidWorks lưu trong file |

## Lấy số liệu từ đâu

File `.SLDASM` có 2 thứ dùng được:

1. **Vị trí từng chi tiết** (ma trận `swTransform` trong phần XML).
2. **Lưới tam giác hiển thị** của từng chi tiết, SolidWorks lưu kèm để mở nhanh.
   `extract_sldasm.py` đọc lưới này ra biên dạng, lỗ, bo góc; `build_from_sldasm.py` dựng lại khối đặc.

Đã kiểm tra: mọi đỉnh lưới SolidWorks nằm trên khối dựng lại (sai lệch 0,000 mm), thể tích khớp.

## Chi tiết (mm)

| Tên SolidWorks | Hình dạng |
|---|---|
| `veho_thanduoi` (tấm dưới) | 180 × 280 × 3. Đầu gá motor: 2 góc bo R10, rãnh hình thang giữa sâu 20. Hai bên khoét sâu 8 (dọc 60→190, vát 45°). Đầu kia vát 30 × 20. 4 lỗ Ø4,3 bắt trụ, 8 lỗ Ø3,2 bắt gá |
| `THANTREN` (tấm trên) | 160 × 210 × 3, 4 góc vát 25 × 35, 4 lỗ Ø4,3 |
| `gaDC`, `MirrorgaDC` | Gá chữ L dày 3, rộng 26. Cánh nằm 26 × 33 bắt tấm dưới (4 lỗ Ø3,2 + lỗ giữa Ø10). Cánh đứng cao 33, bo R5 |
| `TRUKC` × 4 | Trụ Ø4 dài 43; 2 tấm cách nhau 40 |

Hệ trục trong FreeCAD: gốc = tâm mặt dưới tấm dưới, **Z lên** (tấm trên ở Z = 43…46, gá motor ở Z = −33…0),
X giữ như SolidWorks, Y = trục Z của SolidWorks (đầu có gá motor là +Y).

Chạy lại (cần `pip install cadquery`):

```bash
python build_from_sldasm.py solidworks/Assem11.SLDASM out
```
