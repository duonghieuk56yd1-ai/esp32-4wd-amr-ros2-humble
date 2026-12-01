"""Dựng lại Assem1 (SolidWorks 2018) thành FreeCAD .FCStd + STEP, theo đúng số liệu trong file.

Nguồn số liệu (giải nén từ Assem11.SLDASM, không đoán):
  * Vị trí/hướng từng chi tiết: XML <swReference swTransform=...> trong file lắp ráp.
  * Hình dạng từng chi tiết: lưới tam giác hiển thị (uoTempFaceTessData) lưu kèm file lắp ráp;
    biên dạng, lỗ, bo góc đọc từ lưới đó (xem extract_sldasm.py), làm tròn tới 0.01 mm.

Hệ trục FreeCAD: gốc = tâm mặt dưới tấm dưới; Z lên (tấm trên ở Z dương, gá motor ở Z âm);
X = X của SolidWorks; Y = Z của SolidWorks (phía gá motor là +Y). Đơn vị mm.
Dùng: python build_from_sldasm.py <Assem.SLDASM> <thu_muc_ra>
"""
import sys, os, re, zlib, io, zipfile, tempfile
import numpy as np
import cadquery as cq
from xml.sax.saxutils import quoteattr

SRC = sys.argv[1]
OUT = sys.argv[2] if len(sys.argv) > 2 else "out_sw"
os.makedirs(OUT, exist_ok=True)

# ---------------------------------------------------------------- đọc transform từ SLDASM
raw = open(SRC, "rb").read()
xml = None
i = 0
while i < len(raw):
    try:
        o = zlib.decompressobj(-15)
        s = o.decompress(raw[i:i + 200000])
        if o.eof and b"<swSolidWorks" in s:
            xml = s.decode("utf-8", "replace")
            break
        if o.eof and len(s) > 16:
            i += len(raw[i:i + 200000]) - len(o.unused_data)
            continue
    except zlib.error:
        pass
    i += 1
assert xml, "Khong tim thay XML lap rap trong file SLDASM"
refs = re.findall(r'<swReference [^>]*swName="([^"]+)" swReferenceNumber="(\d+)"[^>]*swTransform="([^"]+)"', xml)
print("Chi tiet trong lap rap:", [(n, k) for n, k, _ in refs])

def sw_matrix(tstr):
    v = [float(x) for x in tstr.split()]
    Rrows = np.array([v[0:3], v[4:7], v[8:11]])   # hàng = ảnh của trục X,Y,Z cục bộ
    t = np.array(v[12:15]) * 1000.0               # m -> mm
    M = np.eye(4); M[:3, :3] = Rrows.T; M[:3, 3] = t
    return M

T = {(n, int(k)): sw_matrix(ts) for n, k, ts in refs}
base = T[("veho_thanduoi", 1)]
# gốc FreeCAD: tâm mặt dưới tấm dưới (tấm 180 x 3 x 280, mặt dưới ở y_local = 3 vì phía +Y là "dưới")
c_local = np.array([90.0, 3.0, 140.0, 1.0])
c_w = base @ c_local
FC = np.array([[1, 0, 0, -c_w[0]],
               [0, 0, 1, -c_w[2]],
               [0, -1, 0, c_w[1]],
               [0, 0, 0, 1.0]])
# dựng hình trên mặt XY rồi xoay về cục bộ: (u,v,w) -> (x=u, y=w, z=-v)
UVW_XZ = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])

from OCP.gp import gp_Trsf
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
def place(shape, M):
    M = np.asarray(M, float)
    tr = gp_Trsf()
    tr.SetValues(*[float(M[r, c]) for r in range(3) for c in range(4)])
    return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, tr, True).Shape())

def plate_xz(outline_cmds, holes, thick=3.0):
    """Tấm nằm trong mặt (x,z) cục bộ, dày theo +y 0..thick. outline: list điểm (x,z) hoặc ('arc', mid, end)."""
    wp = cq.Workplane("XY")
    first = outline_cmds[0]
    wp = wp.moveTo(first[0], -first[1])
    for c in outline_cmds[1:]:
        if c[0] == "arc":
            wp = wp.threePointArc((c[1][0], -c[1][1]), (c[2][0], -c[2][1]))
        else:
            wp = wp.lineTo(c[0], -c[1])
    solid = wp.close().extrude(thick)
    for (x, z, d) in holes:
        solid = solid.cut(cq.Workplane("XY").circle(d / 2).extrude(thick + 2).translate((x, -z, -1)))
    return solid.val()

# ---------------------------------------------------------------- hình dạng chi tiết (mm, toạ độ cục bộ SW)
s45 = np.sqrt(0.5)
BOTTOM_OUTLINE = [
    (30, 0), (150, 0), (180, 20), (180, 52), (172, 60), (172, 190), (180, 198), (180, 270),
    ("arc", (170 + 10 * s45, 270 + 10 * s45), (170, 280)),
    (145, 280), (120.02, 260), (59.98, 260), (35, 280), (10, 280),
    ("arc", (10 - 10 * s45, 270 + 10 * s45), (0, 270)),
    (0, 198), (8, 190), (8, 60), (0, 52), (0, 20),
]
BOTTOM_HOLES = ([(x, z, 4.3) for x in (35, 145) for z in (43, 198)] +
                [(x, z, 3.2) for x in (10.5, 24.5, 155.5, 169.5) for z in (224, 240)])
TOP_OUTLINE = [(25, 0), (135, 0), (160, 35), (160, 185), (135, 210), (25, 210), (0, 185), (0, 35)]
TOP_HOLES = [(x, z, 4.3) for x in (25, 135) for z in (25, 180)]

def pillar():
    return place(cq.Workplane("XY").circle(2.0).extrude(43).val(), UVW_XZ)

def from_plate(s):
    return place(s, UVW_XZ)

LOCAL = {
    "veho_thanduoi": lambda: from_plate(plate_xz(BOTTOM_OUTLINE, BOTTOM_HOLES)),
    "THANTREN": lambda: from_plate(plate_xz(TOP_OUTLINE, TOP_HOLES)),
    "TRUKC": pillar,
}
def bracket_local(mirror):
    sgn = -1 if mirror else 1
    za = [(0, 3), (26, 3), (26, 33), (0, 33)]
    holes = [(5, 10.5, 3.2), (21, 10.5, 3.2), (5, 24.5, 3.2), (21, 24.5, 3.2), (13, 18, 10.0)]
    A = from_plate(plate_xz([(x, sgn * z) for x, z in za], [(x, sgn * z, d) for x, z, d in holes]))
    B = (cq.Workplane("XY").moveTo(0, 3).lineTo(26, 3).lineTo(26, 28)
         .threePointArc((21 + 5 * s45, 28 + 5 * s45), (21, 33)).lineTo(5, 33)
         .threePointArc((5 - 5 * s45, 28 + 5 * s45), (0, 28)).close().extrude(3))
    corner = cq.Workplane("XY").box(26, 3, 3, centered=False)
    if mirror:
        B = B.translate((0, 0, -3)); corner = corner.translate((0, 0, -3))
    return cq.Workplane().add(A).union(B).union(corner).val()
LOCAL["gaDC"] = lambda: bracket_local(False)
LOCAL["MirrorgaDC"] = lambda: bracket_local(True)

INFO = {
    "veho_thanduoi": ("Tam duoi (veho_thanduoi) 180x280x3", (0.79, 0.82, 0.93)),
    "THANTREN": ("Tam tren (THANTREN) 160x210x3", (0.79, 0.82, 0.93)),
    "gaDC": ("Ga dong co (gaDC)", (0.55, 0.55, 0.58)),
    "MirrorgaDC": ("Ga dong co doi xung (MirrorgaDC)", (0.55, 0.55, 0.58)),
    "TRUKC": ("Tru (TRUKC) D4x43", (0.75, 0.75, 0.78)),
}

parts = []
for (n, k), M in T.items():
    shp = place(LOCAL[n](), FC @ M)
    assert shp.isValid(), n
    name = f"{n}_{k}"
    label = INFO[n][0] + (f" #{k}" if n == "TRUKC" else "")
    parts.append((name, label, shp, INFO[n][1]))
    bb = shp.BoundingBox()
    print(f"{name:16s} X {bb.xmin:7.2f}..{bb.xmax:7.2f}  Y {bb.ymin:7.2f}..{bb.ymax:7.2f}  Z {bb.zmin:6.2f}..{bb.zmax:6.2f}")

exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'addons.py'), encoding='utf-8').read())

# ---------------------------------------------------------------- Placement từng chi tiết
# Hình học mỗi chi tiết được đưa về gốc riêng của nó; vị trí/hướng nằm trong Placement
# (giống SolidWorks: chi tiết SW giữ gốc toạ độ của file .SLDPRT).
R_FC = FC.copy(); R_FC[:3, 3] = 0
def trans(p): M = np.eye(4); M[:3, 3] = p; return M
PLACE = {}
for (n, k), M in T.items():
    PLACE[f"{n}_{k}"] = FC @ M @ np.linalg.inv(R_FC)
for name, label, shp, col in parts:
    if name not in PLACE:
        ref = REF.get(name)
        if ref is None:
            c = shp.BoundingBox().center; ref = (round(c.x, 1), round(c.y, 1), round(c.z, 1))
        PLACE[name] = trans(ref)
def to_trsf(M):
    tr = gp_Trsf(); tr.SetValues(*[float(M[r, c]) for r in range(3) for c in range(4)]); return tr
local_parts = []
for name, label, shp, col in parts:
    P = PLACE[name]
    loc_shape = place(shp, np.linalg.inv(P))
    local_parts.append((name, label, loc_shape, col, P))
    pos = P[:3, 3]
    print(f"  Placement {name:16s} = ({pos[0]:8.2f}, {pos[1]:8.2f}, {pos[2]:7.2f})")

def axis_angle(R):
    ang = float(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
    if ang < 1e-9: return (0.0, 0.0, 1.0), 0.0
    if abs(ang - np.pi) < 1e-6:
        ax = np.sqrt(np.clip((np.diag(R) + 1) / 2, 0, 1))
        i = int(np.argmax(ax))
        for j in range(3):
            if j != i and R[i, j] < 0: ax[j] = -ax[j]
        return tuple(ax / np.linalg.norm(ax)), ang
    ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(ang))
    return tuple(ax / np.linalg.norm(ax)), ang

# ---------------------------------------------------------------- xuất STEP (lắp ráp có Placement)
assy = cq.Assembly(name="Assem1")
for name, label, shp, col, P in local_parts:
    assy.add(shp, name=name, loc=cq.Location(to_trsf(P)), color=cq.Color(*col))
assy.export(os.path.join(OUT, "Assem1.step"))

# ---------------------------------------------------------------- xuất FCStd
from OCP.BRepTools import BRepTools
from OCP.TopTools import TopTools_FormatVersion_VERSION_1
from OCP.Message import Message_ProgressRange
PL = ('<Property name="Placement" type="App::PropertyPlacement"><PropertyPlacement Px="0" Py="0" Pz="0" '
      'Q0="0" Q1="0" Q2="0" Q3="1" A="0" Ox="0" Oy="0" Oz="1"/></Property>')
def pstr(n, v): return f'<Property name="{n}" type="App::PropertyString"><String value={quoteattr(v)}/></Property>'
def packed(c): r, g, b = [int(round(x * 255)) for x in c]; return (r << 24) | (g << 16) | (b << 8)
tmp = tempfile.mkdtemp()
objs, data, gui, files = [], [], [], {}
from OCP.TopLoc import TopLoc_Location
for i, (name, label, lshp, col, P) in enumerate(local_parts):
    fn = f"PartShape{i}.brp"
    p = os.path.join(tmp, fn)
    shp = cq.Shape.cast(lshp.wrapped.Located(TopLoc_Location(to_trsf(P))))
    (ox, oy, oz), ang = axis_angle(P[:3, :3])
    q = (np.array([ox, oy, oz]) * np.sin(ang / 2)).tolist() + [float(np.cos(ang / 2))]
    PL = ('<Property name="Placement" type="App::PropertyPlacement"><PropertyPlacement '
          f'Px="{P[0,3]:.6f}" Py="{P[1,3]:.6f}" Pz="{P[2,3]:.6f}" '
          f'Q0="{q[0]:.12f}" Q1="{q[1]:.12f}" Q2="{q[2]:.12f}" Q3="{q[3]:.12f}" '
          f'A="{ang:.12f}" Ox="{ox:.12f}" Oy="{oy:.12f}" Oz="{oz:.12f}"/></Property>')
    assert BRepTools.Write_s(shp.wrapped, p, False, False, TopTools_FormatVersion_VERSION_1, Message_ProgressRange())
    files[fn] = p
    objs.append(f'<Object type="Part::Feature" name="{name}" id="{i + 1}"/>')
    data.append(f'<Object name="{name}"><Properties Count="4" TransientCount="0">{pstr("Label", label)}{PL}'
                f'<Property name="Shape" type="Part::PropertyPartShape"><Part file="{fn}"/></Property>'
                f'<Property name="Visibility" type="App::PropertyBool" status="648"><Bool value="true"/></Property>'
                f'</Properties></Object>')
    gui.append(f'<ViewProvider name="{name}" expanded="0"><Properties Count="2" TransientCount="0">'
               f'<Property name="ShapeColor" type="App::PropertyColor" status="1"><PropertyColor value="{packed(col)}"/></Property>'
               f'<Property name="Visibility" type="App::PropertyBool" status="1"><Bool value="true"/></Property></Properties></ViewProvider>')
doc = f'''<?xml version='1.0' encoding='utf-8'?>
<Document SchemaVersion="4" ProgramVersion="1.0.0R" FileVersion="1">
    <Properties Count="2" TransientCount="0">{pstr("Label", "Assem1")}{pstr("Comment", "Dung lai tu Assem11.SLDASM (SolidWorks 2018). Don vi mm.")}</Properties>
    <Objects Count="{len(objs)}">{"".join(objs)}</Objects>
    <ObjectData Count="{len(data)}">{"".join(data)}</ObjectData>
</Document>
'''
guidoc = f'''<?xml version='1.0' encoding='utf-8'?>
<Document SchemaVersion="1">
    <ViewProviderData Count="{len(gui)}">{"".join(gui)}</ViewProviderData>
    <Camera settings=""/>
</Document>
'''
dst = os.path.join(OUT, "Assem1.FCStd")
with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as z:
    # FreeCAD đọc các file trong gói THEO ĐÚNG THỨ TỰ đăng ký: Document.xml -> PartShape* (theo thứ tự
    # đối tượng) -> GuiDocument.xml. Đặt sai thứ tự thì các hình phía sau bị bỏ qua (shape is invalid).
    z.writestr("Document.xml", doc)
    for fn, p in files.items():
        z.write(p, fn)
    z.writestr("GuiDocument.xml", guidoc)
    thumb = os.path.join(OUT, "thumb.png")
    if os.path.exists(thumb):
        z.write(thumb, "thumbnails/Thumbnail.png")
print("->", dst)

# STL từng chi tiết để xem trước
import json
for name, label, shp, col in parts:
    cq.exporters.export(shp, os.path.join(OUT, f"stl_{name}.stl"), tolerance=0.05, angularTolerance=0.2)
json.dump([(n, l, c, "") for n, l, _, c in parts], open(os.path.join(OUT, "parts.json"), "w"))
