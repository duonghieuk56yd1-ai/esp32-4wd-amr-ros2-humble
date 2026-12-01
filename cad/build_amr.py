"""Dựng lại xe AMR 2 bánh + bánh mắt trâu + LiDAR LDS-006 từ ảnh, xuất FCStd/STEP.

Hệ trục: X = phía trước, Y = bên trái, Z = lên. Gốc = mặt đất, ngay dưới tâm trục 2 bánh.
Đơn vị: mm. Kích thước là ƯỚC LƯỢNG từ ảnh, sửa trong PARAMS rồi chạy lại.
"""
import json, os, sys, zipfile, io
import cadquery as cq

OUT = sys.argv[1] if len(sys.argv) > 1 else "out"
os.makedirs(OUT, exist_ok=True)

P = dict(
    plate_t=5.0,           # độ dày mica
    # Tấm dưới
    bot_z=63.0,            # mặt dưới tấm dưới
    bot_rear_x=-70.0, bot_step_x=50.0, bot_front_x=230.0,
    bot_narrow_half=80.0, bot_wide_half=120.0, bot_chamfer=25.0,
    # Tấm trên
    plate_gap=60.0,        # khoảng hở giữa 2 tấm (ty ren)
    top_rear_x=-20.0, top_front_x=220.0, top_half=105.0, top_chamfer=30.0,
    # Bánh chủ động
    wheel_d=85.0, wheel_w=38.0, wheel_gap=6.0,
    # Motor JGB37-520 có encoder
    gear_d=37.0, gear_l=27.0, motor_d=34.5, motor_l=33.0, enc_l=12.0,
    # Bánh mắt trâu
    caster_x=140.0, caster_wheel_d=32.0, caster_wheel_w=16.0, caster_h=40.0,
    # LiDAR
    lidar_x=95.0, lidar_standoff=35.0,
)

def box(dx, dy, dz, cx, cy, z0):
    return cq.Workplane("XY").box(dx, dy, dz, centered=(True, True, False)).translate((cx, cy, z0))

def ycyl(d, y_lo, y_hi, cx, cz):
    """Trụ trục Y từ y_lo tới y_hi."""
    return (cq.Workplane("XY").circle(d / 2).extrude(y_hi - y_lo)
            .rotate((0, 0, 0), (1, 0, 0), -90).translate((cx, y_lo, cz)))

def cyl_y(d, length, cx, y0, cz):
    """Trụ nằm dọc trục Y, bắt đầu tại y0 dài length (âm = về phía -Y)."""
    s = cq.Workplane("XZ").circle(d / 2).extrude(-abs(length))  # XZ normal = -Y -> extrude(-L) đi +Y
    if length < 0:
        s = s.mirror("XZ")
    return s.translate((cx, y0, cz))

def cyl_z(d, h, cx, cy, z0):
    return cq.Workplane("XY").circle(d / 2).extrude(h).translate((cx, cy, z0))

parts = []  # (name, label, workplane, color rgb 0-1, group)
def add(name, label, wp, color, group):
    parts.append((name, label, wp, color, group))

WHITE = (0.95, 0.95, 0.93)
BLACK = (0.08, 0.08, 0.08)
STEEL = (0.75, 0.75, 0.78)
BRASS = (0.80, 0.65, 0.25)
BLUE_PCB = (0.10, 0.30, 0.75)
GREEN = (0.20, 0.65, 0.30)
BATT = (0.35, 0.65, 0.90)

t = P["plate_t"]
# ---------------- Tấm dưới ----------------
nh, wh, c = P["bot_narrow_half"], P["bot_wide_half"], P["bot_chamfer"]
rx, sx, fx = P["bot_rear_x"], P["bot_step_x"], P["bot_front_x"]
pts = [(rx, -nh), (sx, -nh), (sx + (wh - nh) / 2, -wh), (fx - c, -wh), (fx, -wh + c),
       (fx, wh - c), (fx - c, wh), (sx + (wh - nh) / 2, wh), (sx, nh), (rx, nh)]
bz = P["bot_z"]
bottom = cq.Workplane("XY").polyline(pts).close().extrude(t).translate((0, 0, bz))
# Lỗ bắt ty ren
rods = [(0.0, -65.0), (0.0, 65.0), (195.0, -88.0), (195.0, 88.0)]
caster_rods = [(P["caster_x"] + dx, dy) for dx in (-16, 16) for dy in (-16, 16)]
for (x, y) in rods + caster_rods:
    bottom = bottom.cut(cyl_z(4.4, t + 2, x, y, bz - 1))
add("TamDuoi", "Tam mica duoi", bottom, WHITE, "Khung")

# ---------------- Tấm trên ----------------
tz = bz + t + P["plate_gap"]
th, tc = P["top_half"], P["top_chamfer"]
trx, tfx = P["top_rear_x"], P["top_front_x"]
tpts = [(trx + tc, -th), (tfx - tc, -th), (tfx, -th + tc), (tfx, th - tc), (tfx - tc, th),
        (trx + tc, th), (trx, th - tc), (trx, -th + tc)]
top = cq.Workplane("XY").polyline(tpts).close().extrude(t).translate((0, 0, tz))
for (x, y) in rods:
    top = top.cut(cyl_z(4.4, t + 2, x, y, tz - 1))
top = top.cut(cyl_z(14, t + 2, P["lidar_x"] - 20, 25, tz - 1))  # lỗ luồn dây LiDAR
add("TamTren", "Tam mica tren", top, WHITE, "Khung")

# Ty ren M4 + đai ốc giữa 2 tấm
for i, (x, y) in enumerate(rods):
    rod = cyl_z(4.0, P["plate_gap"] + 2 * t + 8, x, y, bz - 4)
    for z0 in (bz - 3.2, bz + t, tz - 3.2, tz + t):
        rod = rod.union(cq.Workplane("XY").polygon(6, 7.7).extrude(3.2).translate((x, y, z0)))
    add(f"TyRen{i+1}", f"Ty ren M4 #{i+1}", rod, STEEL, "Khung")

# ---------------- Bánh chủ động + motor ----------------
R = P["wheel_d"] / 2
wy = nh + P["wheel_gap"] + P["wheel_w"] / 2  # tâm bánh theo Y
for side, s in (("Trai", 1), ("Phai", -1)):
    # Lốp có gờ bo + mâm lõm
    hw = P["wheel_w"] / 2
    tire = ycyl(2 * R, -hw, hw, 0, 0).edges("%CIRCLE").fillet(7)
    # mâm lõm ở mặt ngoài
    recess = ycyl(2 * (R - 13), 0, hw + 1, 0, 0).cut(ycyl(16, 0, hw + 1, 0, 0))
    recess = recess.translate((0, hw - 6, 0)) if s > 0 else recess.mirror("XZ").translate((0, -(hw - 6), 0))
    tire = tire.cut(recess)
    # Gai lốp (một vòng gai nhỏ)
    import math
    spikes = None
    for k in range(24):
        a = 2 * math.pi * k / 24
        for yy in (-P["wheel_w"] / 4, P["wheel_w"] / 4):
            sp = (cq.Workplane("XY").circle(2.2).extrude(3.0)
                  .rotate((0, 0, 0), (0, 1, 0), math.degrees(a) + 90)
                  .translate((R * math.cos(a) * 0.97, yy + (3 if k % 2 else -3), R * math.sin(a) * 0.97)))
            spikes = sp if spikes is None else spikes.union(sp)
    tire = tire.union(spikes).translate((0, s * wy, R))
    add(f"Banh{side}", f"Banh {side.lower()} D{P['wheel_d']:.0f}", tire, BLACK, "Banh xe")

    # Motor: hộp số (sát mép tấm) -> motor -> encoder, hướng vào trong
    y_face = s * (nh - 2)
    gl, ml, el = P["gear_l"], P["motor_l"], P["enc_l"]
    def seg(d, y_from, y_to):
        lo, hi = min(y_from, y_to), max(y_from, y_to)
        return ycyl(d, lo, hi, 0, R)
    g = seg(P["gear_d"], y_face, y_face - s * gl)
    m = seg(P["motor_d"], y_face - s * gl, y_face - s * (gl + ml))
    e = seg(P["motor_d"] - 2, y_face - s * (gl + ml), y_face - s * (gl + ml + el))
    add(f"HopSo{side}", f"Hop so JGB37 {side.lower()}", g, STEEL, "Dong co")
    add(f"Motor{side}", f"Motor 520 {side.lower()}", m, (0.6, 0.6, 0.62), "Dong co")
    add(f"Encoder{side}", f"Encoder {side.lower()}", e, BLACK, "Dong co")
    shaft = seg(6, y_face, s * (wy - 6))
    coupler = seg(12, s * (nh + 1), s * (wy - P["wheel_w"] / 2 + 2))
    add(f"Truc{side}", f"Truc + khop noi {side.lower()}", shaft.union(coupler), BRASS, "Dong co")
    # Gá chữ L (thép 2 mm): tấm đứng ôm mặt hộp số + tấm ngang bắt dưới mica
    ylo = min(y_face, y_face + s * 2)
    vert = box(40, 2, P["gear_d"] / 2 + 4, 0, ylo + 1, R - 2)
    horiz = box(40, 25, 2, 0, y_face - s * 12.5, bz - 2)
    brk = vert.union(horiz)
    vert_hole = seg(14, y_face - 1, y_face + s * 3)
    add(f"Ga{side}", f"Ga chu L {side.lower()}", brk.cut(vert_hole), BLACK, "Dong co")

# ---------------- Bánh mắt trâu ----------------
cx = P["caster_x"]
ch = P["caster_h"]
cw = P["caster_wheel_d"] / 2
caster_plate = box(40, 40, 2, cx, 0, ch)
swivel = cyl_z(30, 6, cx, 0, ch - 6)
forkL = box(26, 3, ch - 6 - cw + 2, cx - 6, P["caster_wheel_w"] / 2 + 2.5, cw - 2)
forkR = box(26, 3, ch - 6 - cw + 2, cx - 6, -P["caster_wheel_w"] / 2 - 2.5, cw - 2)
caster_body = caster_plate.union(swivel).union(forkL).union(forkR)
for (x, y) in caster_rods:
    r = cyl_z(4.0, bz - ch + t + 4, x, y, ch)
    r = r.union(cq.Workplane("XY").polygon(6, 7.7).extrude(3.2).translate((x, y, ch + 2)))
    r = r.union(cq.Workplane("XY").polygon(6, 7.7).extrude(3.2).translate((x, y, bz + t)))
    caster_body = caster_body.union(r)
add("GiaMatTrau", "Gia banh mat trau + ty ren", caster_body, STEEL, "Banh xe")
cwheel = (ycyl(2 * cw, -P["caster_wheel_w"] / 2, P["caster_wheel_w"] / 2, 0, 0)
          .edges("%CIRCLE").fillet(3).translate((cx - 12, 0, cw)))
add("BanhMatTrau", "Banh mat trau D32", cwheel, WHITE, "Banh xe")

# ---------------- LiDAR LDS-006 ----------------
lz0 = tz + t
lx = P["lidar_x"]
so = [(lx + dx, dy) for dx in (-38, 38) for dy in (-38, 38)]
standoffs = None
for (x, y) in so:
    h = cq.Workplane("XY").polygon(6, 6.5).extrude(P["lidar_standoff"]).translate((x, y, lz0))
    standoffs = h if standoffs is None else standoffs.union(h)
add("CotDongLidar", "Cot dong M3 x4", standoffs, BRASS, "LiDAR")
lb = lz0 + P["lidar_standoff"]
flange = box(96, 96, 4, lx, 0, lb).edges("|Z").fillet(10)
body = cyl_z(96, 22, lx, 0, lb + 4)
tail = box(45, 62, 22, lx - 50, 0, lb + 4).edges("|Z").fillet(6)
lidar_body = flange.union(body).union(tail)
lmotor = cyl_z(24, 26, lx + 30, -30, lb - 26)
add("LidarThan", "LDS-006 than", lidar_body, BLACK, "LiDAR")
add("LidarMotor", "LDS-006 motor quet", lmotor, STEEL, "LiDAR")
turret = cyl_z(78, 24, lx, 0, lb + 26)
window = cyl_z(80, 8, lx, 0, lb + 33).cut(cyl_z(70, 8, lx, 0, lb + 33))
turret = turret.cut(window.intersect(box(60, 90, 8, lx + 30, 0, lb + 33)))
add("LidarDau", "LDS-006 dau quay", turret, (0.15, 0.15, 0.15), "LiDAR")

# ---------------- Mạch điện trên tấm dưới ----------------
ez = bz + t
add("ESP32", "ESP32 + de ra chan (xanh la)",
    box(70, 58, 12, 150, 55, ez).union(box(52, 26, 6, 150, 55, ez + 12)), GREEN, "Mach dien")
add("Buck", "Mach ha ap LM2596",
    box(43, 21, 2, 95, 50, ez).union(cyl_z(10, 12, 80, 50, ez + 2)).union(cyl_z(10, 12, 110, 50, ez + 2))
    .union(box(10, 10, 10, 95, 52, ez + 2)), BLUE_PCB, "Mach dien")
add("Driver", "Driver dong co (tan nhiet den)",
    box(43, 43, 2, 160, -60, ez).union(box(23, 16, 25, 160, -50, ez + 2)), (0.2, 0.2, 0.25), "Mach dien")
add("DeoPin", "De pin 2x18650",
    box(42, 78, 4, -40, 0, ez).union(box(42, 4, 20, -40, 37, ez)).union(box(42, 4, 20, -40, -37, ez)), BLACK, "Mach dien")
cells = None
for dx in (-10, 10):
    c1 = ycyl(18.5, -32.5, 32.5, -40 + dx, ez + 9.5)
    cells = c1 if cells is None else cells.union(c1)
add("Pin18650", "Pin 18650 x2", cells, BATT, "Mach dien")
add("CongTac", "Cong tac nguon", box(20, 13, 16, -40, -58, ez), BLACK, "Mach dien")

# ---------------- Xuất ----------------
GROUP_ORDER = ["Khung", "Banh xe", "Dong co", "LiDAR", "Mach dien"]
assy = cq.Assembly(name="AMR_2WD_LDS006")
for name, label, wp, col, grp in parts:
    assy.add(wp, name=name, color=cq.Color(*col))
assy.save(os.path.join(OUT, "AMR_2WD_LDS006.step"))

# BREP từng chi tiết cho FCStd (hình học đã đặt sẵn vị trí, Placement = gốc)
breps = {}
for name, label, wp, col, grp in parts:
    shp = wp.val() if len(wp.vals()) == 1 else cq.Compound.makeCompound(wp.vals())
    if not shp.isValid():
        print("WARN invalid", name)
    buf = io.BytesIO()
    shp.exportBrep(buf)
    breps[name] = buf.getvalue()

json.dump([(n, l, c, g) for n, l, _, c, g in parts], open(os.path.join(OUT, "parts.json"), "w"))
import pickle
pickle.dump((parts and [(n, l, c, g) for n, l, _, c, g in parts], breps, GROUP_ORDER, P),
            open(os.path.join(OUT, "breps.pkl"), "wb"))
# STL gộp để xem trước
cq.exporters.export(cq.Compound.makeCompound([w.val() if len(w.vals()) == 1 else cq.Compound.makeCompound(w.vals()) for _, _, w, _, _ in parts]),
                    os.path.join(OUT, "preview.stl"), tolerance=0.3, angularTolerance=0.3)
for name, label, wp, col, grp in parts:
    v = wp.val() if len(wp.vals()) == 1 else cq.Compound.makeCompound(wp.vals())
    cq.exporters.export(v, os.path.join(OUT, f"stl_{name}.stl"), tolerance=0.3, angularTolerance=0.3)
bb = cq.Compound.makeCompound([w.val() for _, _, w, _, _ in parts]).BoundingBox()
print("parts", len(parts), "bbox", round(bb.xmin), round(bb.xmax), round(bb.ymin), round(bb.ymax), round(bb.zmin), round(bb.zmax))
print("wheel separation", 2 * wy, "lidar height (laser) ~", lb + 26 + 12)
