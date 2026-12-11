#!/usr/bin/env bash
# Lưu bản đồ đang quét (slam.launch.py / navigation.launch.py phải CÒN CHẠY):
#   ros2 run amr_bringup save_map                 # -> ~/maps/amr_map.*
#   ros2 run amr_bringup save_map ~/maps/phong    # -> ~/maps/phong.*
# Tạo 4 file:
#   .pgm + .yaml       ảnh bản đồ cho map_server + AMCL (map:=...yaml, xe có encoder)
#   .posegraph + .data đồ thị slam_toolbox để dùng lại khi không encoder (posegraph:=...)
set -u
name="${1:-$HOME/maps/amr_map}"
name="${name%.yaml}"; name="${name%.pgm}"; name="${name%.posegraph}"; name="${name%.data}"
name="$(realpath -m "$name")"
mkdir -p "$(dirname "$name")"

echo "== 1/2 Lưu ảnh bản đồ: $name.pgm + $name.yaml"
ros2 run nav2_map_server map_saver_cli -f "$name" || {
  echo "[LỖI] Không lưu được ảnh bản đồ: SLAM có đang chạy và /map có dữ liệu không?"; exit 1; }

echo "== 2/2 Lưu đồ thị slam_toolbox: $name.posegraph + $name.data"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$name'}" || {
  echo "[LỖI] Không gọi được /slam_toolbox/serialize_map: slam_toolbox có đang chạy không?"; exit 1; }

if [ -f "$name.posegraph" ] && [ -f "$name.data" ]; then
  echo "== Xong. Dùng lại khi không encoder:"
  echo "   ros2 launch amr_bringup navigation.launch.py encoders:=false posegraph:=$name"
else
  echo "[LỖI] Chưa thấy $name.posegraph / $name.data"; exit 1
fi
