#!/usr/bin/env bash
# =========================================================================
# TAO WORLD DIA HINH DOI CONG TU NHIEN 3D (realistic_hill.sdf) CHO GAZEBO SIM
# - Xay truc tiep tu default.sdf goc cua PX4 (giu nguyen 100% GPS/tu truong/vat ly)
# - Nhung luoi doi cong 3D realistic_hill.stl (do doc bien thien 5 -> 26 do)
# - Dat 5 cum vat can (da tang + tan cay) dung cao do mat doi thuc hill_z(x,y)
# - Dat bai dap ArUco 1.0x1.0m tai chan doi (2.0, -2.0, 0.01) cho Precision Landing
# =========================================================================
set -e

PROJ_DIR="/mnt/f/Dự án Drone bắn hạt giống/Simulation_Realistic_Hill_100Seeds"
WORLDS="$HOME/PX4-Autopilot/Tools/simulation/gz/worlds"
MESH_DIR="$WORLDS/meshes"

mkdir -p "$MESH_DIR"
cp "$PROJ_DIR/realistic_hill.stl" "$MESH_DIR/realistic_hill.stl"

python3 - "$WORLDS/default.sdf" "$WORLDS/realistic_hill.sdf" "$MESH_DIR/realistic_hill.stl" << 'PYEOF'
import math, sys

src, dst, stl_abs = sys.argv[1], sys.argv[2], sys.argv[3]
txt = open(src, encoding="utf-8").read()

txt = txt.replace('<world name="default">', '<world name="realistic_hill">', 1)
txt = txt.replace('<cast_shadows>true</cast_shadows>', '<cast_shadows>false</cast_shadows>')

def hill_z(x, y):
    if x <= 4.0:
        return 0.0
    dx = x - 4.0
    blend = min(1.0, dx / 8.0)
    z = 0.0052 * (dx ** 2) + 0.10 * dx + 1.4 * math.sin((y - 4.0) / 7.0) * blend
    return max(0.0, z)

# 5 cum vat can nam dung tren duong quet LiDAR GD 1 (Y = 4, 11, 18, 25, 32)
# -> Moi cum chan ~1-2 diem trong luoi 110 diem -> con lai >= 100 diem gieo hop le!
obstacles = [
    ("obstacle_rock_1", 14.0, 10.0, 2.2, 3.0, "0.52 0.28 0.20 1", "0.62 0.34 0.24 1"),
    ("obstacle_rock_2", 23.0, 19.0, 2.2, 3.0, "0.48 0.30 0.22 1", "0.58 0.36 0.26 1"),
    ("obstacle_tree_3", 32.0, 10.0, 2.4, 3.5, "0.12 0.36 0.14 1", "0.16 0.46 0.18 1"),
    ("obstacle_rock_4", 17.0, 31.0, 2.2, 3.0, "0.50 0.27 0.20 1", "0.60 0.32 0.24 1"),
    ("obstacle_tree_5", 35.0, 25.0, 2.4, 3.5, "0.10 0.34 0.13 1", "0.15 0.44 0.17 1"),
]

obs_xml = []
for name, ox, oy, rad, h, amb, dif in obstacles:
    oz = hill_z(ox, oy) + h * 0.45
    obs_xml.append(f"""
    <model name="{name}">
      <static>true</static>
      <pose>{ox:.2f} {oy:.2f} {oz:.2f} 0 0 0</pose>
      <link name="{name}_link">
        <collision name="col"><geometry><cylinder><radius>{rad:.2f}</radius><length>{h:.2f}</length></cylinder></geometry></collision>
        <visual name="vis">
          <geometry><cylinder><radius>{rad:.2f}</radius><length>{h:.2f}</length></cylinder></geometry>
          <material><ambient>{amb}</ambient><diffuse>{dif}</diffuse></material>
        </visual>
      </link>
    </model>""")

extra = f"""
    <plugin name="gz::sim::systems::ApplyLinkWrench" filename="gz-sim-apply-link-wrench-system"/>

    <!-- DIA HINH DOI CONG TU NHIEN 3D (do doc bien thien 5 -> 26 do) -->
    <model name="realistic_hill_terrain">
      <static>true</static>
      <pose>0 0 0 0 0 0</pose>
      <link name="hill_link">
        <collision name="hill_col">
          <geometry>
            <mesh><uri>file://{stl_abs}</uri><scale>1 1 1</scale></mesh>
          </geometry>
        </collision>
        <visual name="hill_vis">
          <geometry>
            <mesh><uri>file://{stl_abs}</uri><scale>1 1 1</scale></mesh>
          </geometry>
          <material>
            <ambient>0.34 0.47 0.23 1</ambient>
            <diffuse>0.40 0.56 0.27 1</diffuse>
            <specular>0.06 0.08 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>
{''.join(obs_xml)}

    <!-- BAI DAP CHINH XAC ARUCO MARKER (1.0m x 1.0m, mong 2mm nhu bat that de chan drone dung noi len tren) -->
    <model name="aruco_landing_pad">
      <static>true</static>
      <pose>0.0 0.0 0.001 0 0 0</pose>
      <link name="pad_link">
        <visual name="white_base">
          <geometry><box><size>1.0 1.0 0.002</size></box></geometry>
          <material><ambient>0.96 0.96 0.96 1</ambient><diffuse>1.0 1.0 1.0 1</diffuse></material>
        </visual>
        <visual name="black_border_n"><pose>0 0.38 0.0015 0 0 0</pose><geometry><box><size>0.84 0.08 0.001</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <visual name="black_border_s"><pose>0 -0.38 0.0015 0 0 0</pose><geometry><box><size>0.84 0.08 0.001</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <visual name="black_border_e"><pose>0.38 0 0.0015 0 0 0</pose><geometry><box><size>0.08 0.84 0.001</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <visual name="black_border_w"><pose>-0.38 0 0.0015 0 0 0</pose><geometry><box><size>0.08 0.84 0.001</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <visual name="aruco_c1"><pose>-0.16 0.16 0.0015 0 0 0</pose><geometry><box><size>0.22 0.22 0.001</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <visual name="aruco_c2"><pose>0.16 -0.16 0.0015 0 0 0</pose><geometry><box><size>0.22 0.22 0.001</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <visual name="center_dot"><pose>0 0 0.002 0 0 0</pose><geometry><cylinder><radius>0.08</radius><length>0.001</length></cylinder></geometry><material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.95 0.15 0.15 1</diffuse></material></visual>
      </link>
    </model>
"""

txt = txt.replace("</world>", extra + "\n</world>")
open(dst, "w", encoding="utf-8").write(txt)
print(f"[OK] Da tao world doi cong 3D: {dst}")
print(f"     Mesh STL: {stl_abs}")
print(f"     Vat can : 5 cum (da tang & tan cay) + bai dap ArUco tai (0.0, 0.0) ngay duoi chan UAV")
PYEOF

rm -f ~/PX4-Autopilot/build/px4_sitl_default/rootfs/parameters.bson
rm -f ~/PX4-Autopilot/build/px4_sitl_default/rootfs/eeprom/parameters*
echo "[OK] Da nap xong world realistic_hill cho PX4 SITL + Gazebo!"
