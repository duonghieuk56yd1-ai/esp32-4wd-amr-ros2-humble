# ======================================================================================
#  PHẦN THÊM: bánh xe, motor, bánh mắt trâu, LiDAR (KHÔNG có trong Assem11.SLDASM)
#  Nguồn số liệu ghi ở từng dòng:
#    [DS]  = datasheet motor JGB37-520 có encoder
#    [ANH] = đo trên ảnh xe thật, lấy tấm mica SolidWorks (180 / 160 mm) làm thước tỉ lệ, sai số ~ ±3 mm
#  Đo lại bằng thước rồi sửa ở đây.
# ======================================================================================
import math
ADD = dict(
    gear_d=37.0, gear_l=26.0,            # [DS] hộp số Ø37, dài ~26 (khớp ảnh: 25)
    motor_d=35.0, motor_l=33.0,          # [DS] motor 520
    enc_l=12.0,                          # [DS] cụm encoder Hall + nắp
    shaft_d=6.0, shaft_off=7.0,          # [DS] trục Ø6 lệch tâm 7 mm (ảnh: lệch về phía xa tấm)
    motor_y=92.0,                        # tâm gá theo Y (giữa cánh gá SolidWorks 79..105)
    wheel_d=85.0, wheel_w=40.0,          # [ANH] bánh gai Ø85 x 40
    wheel_gap=9.0,                       # [ANH] khe mép tấm -> mặt trong bánh (khớp nối đồng)
    caster_y=-33.0,                      # [ANH] tâm bánh mắt trâu
    caster_wheel_d=32.0, caster_wheel_w=16.0, caster_rod=23.0,   # [ANH]
    lidar_y=-36.0, lidar_standoff=30.0,  # [ANH] tâm LiDAR trên tấm trên, cột đồng 30
    lidar_r=39.0, lidar_tail_w=38.0, lidar_tail_len=70.0,       # [ANH] thân Ø78 + đuôi
    lidar_turret_d=66.0,                 # [ANH]
)
A = ADD
def xcyl(d, x0, x1, y, z):
    lo, hi = min(x0, x1), max(x0, x1)
    return (cq.Workplane("XY").circle(d / 2).extrude(hi - lo)
            .rotate((0, 0, 0), (0, 1, 0), 90).translate((lo, y, z)))
def zcyl(d, z0, z1, x, y):
    return cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((x, y, z0))
def zbox(dx, dy, z0, z1, x, y):
    return cq.Workplane("XY").box(dx, dy, z1 - z0, centered=(True, True, False)).translate((x, y, z0))

PLATE_EDGE = 90.0                      # nửa bề rộng tấm dưới (SolidWorks)
FLANGE_IN = PLATE_EDGE - 3.0           # mặt trong cánh đứng của gá
gear_z = -3.0 - A["gear_d"] / 2        # hộp số áp sát cánh nằm của gá
shaft_z = gear_z - A["shaft_off"]
R = A["wheel_d"] / 2
wheel_cx = PLATE_EDGE + A["wheel_gap"] + A["wheel_w"] / 2
ground_z = shaft_z - R

extra = []   # (name, label, shape, color)
REF = {}     # gốc toạ độ riêng của từng chi tiết thêm (mặc định: tâm hộp bao)
BLACK = (0.08, 0.08, 0.08); STEEL = (0.72, 0.72, 0.75); BRASS = (0.80, 0.63, 0.25)
for side, s in (("Trai", -1), ("Phai", 1)):
    y = A["motor_y"]
    x0 = s * FLANGE_IN
    x1 = x0 - s * A["gear_l"]; x2 = x1 - s * A["motor_l"]; x3 = x2 - s * A["enc_l"]
    for nm in ("HopSo", "Motor", "Encoder"):
        REF[f"{nm}{side}"] = (x0, y, gear_z)            # tâm mặt hộp số áp vào gá
    REF[f"Truc{side}"] = (x0, y, shaft_z)
    REF[f"Lop{side}"] = REF[f"Mam{side}"] = (s * wheel_cx, y, shaft_z)   # tâm bánh
    extra.append((f"HopSo{side}", f"Hop so JGB37 {side.lower()} [DS]", xcyl(A["gear_d"], x0, x1, y, gear_z).val(), STEEL))
    extra.append((f"Motor{side}", f"Motor 520 {side.lower()} [DS]", xcyl(A["motor_d"], x1, x2, y, gear_z).val(), (0.6, 0.6, 0.63)))
    enc = xcyl(A["motor_d"] + 1, x2, x2 - s * 1.6, y, gear_z).union(xcyl(22, x2 - s * 1.6, x3, y, gear_z))
    extra.append((f"Encoder{side}", f"Encoder {side.lower()} [DS]", enc.val(), (0.10, 0.35, 0.15)))
    hub_in = s * (PLATE_EDGE + 1.0); hub_out = s * (PLATE_EDGE + A["wheel_gap"] + 6)
    shaft = xcyl(A["shaft_d"], x0, s * (PLATE_EDGE + A["wheel_gap"] + 14), y, shaft_z)
    hub = (cq.Workplane("XY").polygon(6, 13).extrude(abs(hub_out - hub_in))
           .rotate((0, 0, 0), (0, 1, 0), 90).translate((min(hub_in, hub_out), y, shaft_z)))
    extra.append((f"Truc{side}", f"Truc D6 + khop noi dong {side.lower()}", shaft.union(hub).val(), BRASS))
    # Bánh: lốp bo tròn + gai, mâm lõm
    hw = A["wheel_w"] / 2
    # thân lốp nhỏ hơn 2 mm; đầu gai chạm đúng bán kính danh định R (để đo bán kính từ STL đúng)
    tire = xcyl(A["wheel_d"] - 4, -hw, hw, 0, 0).edges("%CIRCLE").fillet(8)
    tire = tire.cut(xcyl(A["wheel_d"] - 22, -hw - 1, hw + 1, 0, 0))
    spikes = None
    for k in range(30):
        a = 2 * math.pi * k / 30
        for xx in ((-12, 0, 12) if k % 2 == 0 else (-6, 6)):
            sp = (cq.Workplane("XY").circle(1.8).extrude(3.0)
                  .rotate((0, 0, 0), (1, 0, 0), -math.degrees(a))  # Z -> hướng bán kính
                  .translate((xx, (R - 3.0) * math.sin(a), (R - 3.0) * math.cos(a))))
            spikes = sp if spikes is None else spikes.union(sp)
    tire = tire.union(spikes).translate((s * wheel_cx, y, shaft_z))
    rim = (xcyl(A["wheel_d"] - 22, -hw + 3, hw - 3, 0, 0)
           .cut(xcyl(A["wheel_d"] - 32, s * (hw - 3) - s * 12, s * (hw + 1), 0, 0))
           .union(xcyl(14, -hw + 3, hw - 3, 0, 0))
           .translate((s * wheel_cx, y, shaft_z))).cut(shaft)
    extra.append((f"Lop{side}", f"Lop gai {side.lower()} D{A['wheel_d']:.0f}x{A['wheel_w']:.0f} [ANH]", tire.val(), BLACK))
    extra.append((f"Mam{side}", f"Mam banh {side.lower()}", rim.val(), (0.12, 0.18, 0.55)))

# Bánh mắt trâu (có trong ảnh, không có trong SolidWorks)
cy = A["caster_y"]; rod = A["caster_rod"]
cw = A["caster_wheel_d"] / 2
top = -rod
caster = zbox(38, 38, top - 2, top, 0, cy).union(zcyl(30, top - 7, top - 2, 0, cy))
for xx in (-14.5, 14.5):
    for yy in (-14.5, 14.5):
        caster = caster.union(zcyl(4, top - 2, 0, xx, cy + yy))
        caster = caster.union(cq.Workplane("XY").polygon(6, 7.7).extrude(3.2).translate((xx, cy + yy, top + 0.5)))
fork_y = cy + 8
for xx in (-(A["caster_wheel_w"] / 2 + 2.5), A["caster_wheel_w"] / 2 + 2.5):
    caster = caster.union(zbox(3, 26, ground_z + cw - 4, top - 7, xx, fork_y))
REF["GiaMatTrau"] = (0.0, cy, 0.0)                  # tâm lỗ bắt dưới tấm dưới
REF["BanhMatTrau"] = (0.0, fork_y + 4, ground_z + cw)
extra.append(("GiaMatTrau", "Gia banh mat trau + 4 ty M4 [ANH]", caster.val(), STEEL))
cwheel = (xcyl(A["caster_wheel_d"], -A["caster_wheel_w"] / 2, A["caster_wheel_w"] / 2, fork_y + 4, ground_z + cw)
          .edges("%CIRCLE").fillet(3))
extra.append(("BanhMatTrau", f"Banh mat trau D{A['caster_wheel_d']:.0f} [ANH]", cwheel.val(), (0.95, 0.95, 0.95)))

# LiDAR LDS-006 trên tấm trên (Z mặt trên = 46)
lz = 46.0; ly = A["lidar_y"]
so_pts = [(21, -22), (-29, -15), (37, 33), (-31, 42)]          # [ANH] vị trí 4 lỗ bắt LiDAR
so = None
for (dx, dy) in so_pts:
    h = cq.Workplane("XY").polygon(6, 5.5).extrude(A["lidar_standoff"]).translate((dx, ly + dy, lz))
    so = h if so is None else so.union(h)
for nm in ("CotDongLidar", "LidarThan", "LidarMotor", "LidarDau"):
    REF[nm] = (0.0, ly, lz)                         # tâm LiDAR trên mặt tấm trên
extra.append(("CotDongLidar", f"Cot dong M3 x4 dai {A['lidar_standoff']:.0f} [ANH]", so.val(), BRASS))
lb = lz + A["lidar_standoff"]
def lidar_outline(z0, z1, shrink=0.0):
    r = A["lidar_r"] - shrink
    body = zcyl(2 * r, z0, z1, 0, ly)
    tail = zbox(A["lidar_tail_w"] - 2 * shrink, A["lidar_tail_len"] - shrink, z0, z1, 0,
                ly + (A["lidar_tail_len"] - shrink) / 2)
    return body.union(tail.edges("|Z").fillet(4))
lbody = lidar_outline(lb, lb + 3).union(lidar_outline(lb + 3, lb + 15, shrink=2))
for (dx, dy) in so_pts:
    lbody = lbody.cut(zcyl(3.2, lb - 1, lb + 4, dx, ly + dy))
extra.append(("LidarThan", "LDS-006 than + de [ANH]", lbody.val(), BLACK))
extra.append(("LidarMotor", "LDS-006 motor quet [ANH]", zcyl(20, lb - 15, lb, -5, ly - 28).val(), STEEL))
tur = zcyl(A["lidar_turret_d"], lb + 15, lb + 29, 0, ly)
tur = tur.cut(zbox(30, 12, lb + 19, lb + 25, 0, ly - A["lidar_turret_d"] / 2 + 3))   # cửa sổ laser
extra.append(("LidarDau", "LDS-006 dau quay [ANH]", tur.val(), (0.16, 0.16, 0.18)))
LASER_Z = lb + 22
print(f"[them] tam truc banh Z={shaft_z:.1f}, mat dat Z={ground_z:.1f}, tam 2 banh cach {2*wheel_cx:.1f} mm, tia laser cao {LASER_Z-ground_z:.1f} mm so voi dat")

# Lỗ trục trên cánh đứng gá (gá JGB37 thật có lỗ này, bản SolidWorks chưa khoét)
new_parts = []
for (name, label, shp, col) in parts:
    if name.startswith("gaDC") or name.startswith("MirrorgaDC"):
        s = -1 if name.startswith("gaDC") else 1
        hole = xcyl(8.0, s * (PLATE_EDGE + 1), s * (FLANGE_IN - 1), A["motor_y"], shaft_z).val()
        shp = shp.cut(hole)
    new_parts.append((name, label, shp, col))
parts = new_parts + extra
