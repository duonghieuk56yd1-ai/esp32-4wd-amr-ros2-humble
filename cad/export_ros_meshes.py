"""Xuất 3 STL cho amr_description/meshes từ mô hình Assem1 (đơn vị mm, trục ROS).

Quy ước (ros2_ws/docs/FREECAD_URDF.md): +X trước, +Y trái, +Z lên.
  chassis.stl: gốc trên mặt đất dưới tâm trục 2 bánh
  wheel.stl  : gốc tâm bánh, trục Y, mặt ngoài hướng +Y (bánh TRÁI)
  lidar.stl  : gốc tâm mặt phẳng quét, +X = phía trước LiDAR
Dùng: python export_ros_meshes.py <Assem.SLDASM> <thu_muc_meshes>
"""
import sys, os, io, contextlib, runpy, json
import numpy as np
import cadquery as cq
src, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
here = os.path.dirname(os.path.abspath(__file__))
sys.argv = [os.path.join(here, "build_from_sldasm.py"), src, os.path.join(out, "_tmp_build")]
with contextlib.redirect_stdout(io.StringIO()):
    g = runpy.run_path(sys.argv[0])
parts = {n: s for n, _, s, _ in g["parts"]}
place = g["place"]
A = g["A"]
axle_y, axle_z, ground_z = A["motor_y"], g["shaft_z"], g["ground_z"]
wheel_cx, ly, laser_z = g["wheel_cx"], g["ly"], g["LASER_Z"]

# FreeCAD -> ROS: x = -(Y - axle_y), y = X, z = Z - z0
def fc_to_ros(z0, x0=0.0, y0=axle_y):
    return np.array([[0, -1, 0, y0], [1, 0, 0, -x0], [0, 0, 1, -z0], [0, 0, 0, 1.0]])

groups = {
    "wheel": (["LopPhai", "MamPhai"], fc_to_ros(axle_z, x0=wheel_cx)),           # bánh bên +X FreeCAD = trái robot
    "lidar": (["LidarThan", "LidarMotor", "LidarDau", "CotDongLidar"], fc_to_ros(laser_z, y0=ly)),
}
used = {n for names, _ in groups.values() for n in names} | {"LopTrai", "MamTrai"}
groups["chassis"] = ([n for n in parts if n not in used], fc_to_ros(ground_z))
info = {}
for fname, (names, M) in groups.items():
    comp = cq.Compound.makeCompound([parts[n] for n in names])
    shp = place(comp, M)
    path = os.path.join(out, f"{fname}.stl")
    cq.exporters.export(shp, path, tolerance=0.2, angularTolerance=0.3)
    bb = shp.BoundingBox()
    info[fname] = dict(parts=names, bbox_mm=[round(v, 2) for v in (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)])
    print(f"{fname}.stl: {len(names)} chi tiet, X {bb.xmin:.1f}..{bb.xmax:.1f} Y {bb.ymin:.1f}..{bb.ymax:.1f} Z {bb.zmin:.1f}..{bb.zmax:.1f}")
geo = dict(wheel_radius=A["wheel_d"] / 2000, wheel_separation=2 * wheel_cx / 1000,
           lidar_height=(laser_z - ground_z) / 1000, lidar_x=(axle_y - ly) / 1000,
           caster_x=(axle_y - (g["fork_y"] + 4)) / 1000, caster_radius=A["caster_wheel_d"] / 2000)
print("Thong so URDF (m):", {k: round(v, 4) for k, v in geo.items()})
import shutil; shutil.rmtree(os.path.join(out, "_tmp_build"), ignore_errors=True)
