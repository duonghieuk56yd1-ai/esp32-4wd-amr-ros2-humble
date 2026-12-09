# Mô hình 3D xe AMR (khung từ SolidWorks + bánh, motor, LiDAR)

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

## Phần vẽ thêm (không có trong file SolidWorks) — `addons.py`

| Chi tiết | Kích thước (mm) | Nguồn |
|---|---|---|
| Motor JGB37-520 có encoder × 2 | Hộp số Ø37 × 26, motor Ø35 × 33, encoder 12, trục Ø6 lệch tâm 7 | Datasheet; ảnh khớp |
| Bánh gai × 2 | Ø85 × 40, mâm xanh. Tâm 2 bánh cách nhau **238**, tâm trục cao 28,5 dưới tấm dưới | **Đo trên ảnh** |
| Bánh mắt trâu | Bánh Ø32, đế 38 × 38, 4 ty M4 dài 23, cách tâm tấm 33 về phía trước | **Đo trên ảnh** |
| LiDAR LDS-006 | Thân Ø78 + đuôi 38 × 70, đầu quay Ø66. Trên 4 cột đồng 30, tâm lệch 36 về phía trước. Tia laser cao khoảng 169 so với mặt đất | **Đo trên ảnh** |
| Lỗ Ø8 trên cánh đứng của 2 gá | cho trục motor đi qua | Gá JGB37 thật có lỗ này; bản SolidWorks chưa khoét |

"Đo trên ảnh" nghĩa là lấy tấm mica SolidWorks (rộng 180 / 160) làm thước tỉ lệ, sai số khoảng ±3 mm.
Đo lại bằng thước, sửa bảng `ADD = dict(...)` trong `addons.py`, rồi chạy lại.

Hệ trục trong FreeCAD: gốc = tâm mặt dưới tấm dưới, **Z lên** (tấm trên ở Z = 43…46, gá motor ở Z = −33…0),
X giữ như SolidWorks, Y = trục Z của SolidWorks (đầu có gá motor là +Y).

Mỗi chi tiết giữ hình ở **gốc toạ độ riêng**; vị trí và hướng nằm trong **Placement**, giống SolidWorks:

* Chi tiết SolidWorks giữ gốc của file `.SLDPRT`: tấm ở góc tấm, trụ ở đầu trụ, gá ở góc gá (gá xoay 90°).
* Bánh xe: gốc ở tâm bánh. Motor: ở tâm mặt hộp số áp vào gá. LiDAR: ở tâm LiDAR trên mặt tấm trên.

Chạy lại (cần `pip install cadquery`):

```bash
python build_from_sldasm.py solidworks/Assem11.SLDASM out
```

## Sửa mô hình trong FreeCAD rồi đưa vào RViz

1. Mở `Assem1.FCStd`, sửa, rồi **Ctrl+S** (lưu trong thư mục `cad/`).
2. **File → Open** file `xuat_mesh_rviz.FCMacro`, rồi **Macro → Execute macro** (Ctrl+F6).
3. Macro xuất lại `ros2_ws/src/amr_description/meshes/{chassis,wheel,lidar}.stl` và ghi
   bán kính bánh, khoảng cách 2 bánh, độ cao/vị trí LiDAR, bánh mắt trâu vào xacro và `robot_config.h`.
   Kết quả in ở **Report view**.
4. `cd ros2_ws && colcon build --symlink-install && source install/setup.bash`, rồi
   `ros2 launch amr_description display.launch.py preview:=true use_meshes:=true`.

Macro chia nhóm theo **tên** chi tiết: tên bắt đầu `Lop`/`Mam` là bánh, tên có `Lidar` là LiDAR
(`LidarDau` là đầu quay), tên có `MatTrau` là bánh mắt trâu, còn lại thuộc thân xe. Chi tiết **bị ẩn**
không được xuất. Chi tiết mới thêm vào cứ để tên bất kỳ, nó sẽ vào thân xe.
