#!/usr/bin/env bash
# =========================================================================
# TAO WORLD KIEM CHUNG TRANH VAT CAN CHU DONG (realistic_hill_avoidance.sdf)
# - Giu nguyen dia hinh doi cong realistic_hill.stl
# - Dat them 3 THAN CAY CAO 16 M chan thang truc bay X = 12, 22, 30 m (Y ~ 0)
#   de kiem chung RPLiDAR A1M8 + Camera 45 deg ne tranh vat can real-time!
# =========================================================================
set -e

WORLDS="$HOME/PX4-Autopilot/Tools/simulation/gz/worlds"
SRC="$WORLDS/realistic_hill.sdf"
DST="$WORLDS/realistic_hill_avoidance.sdf"

if [ ! -f "$SRC" ]; then
    echo "[LOI] Chua co $SRC! Hay chay setup_realistic_hill_world.sh truoc."
    exit 1
fi

python3 - "$SRC" "$DST" << 'PYEOF'
import math, sys

src, dst = sys.argv[1], sys.argv[2]
txt = open(src, encoding="utf-8").read()
txt = txt.replace('<world name="realistic_hill">', '<world name="realistic_hill_avoidance">', 1)

def hill_z(x, y):
    if x <= 4.0:
        return 0.0
    dx = x - 4.0
    blend = min(1.0, dx / 8.0)
    return max(0.0, 0.0052 * (dx ** 2) + 0.10 * dx + 1.4 * math.sin((y - 4.0) / 7.0) * blend)

# 3 cay cao 16m chan ngang duong bay (X = 12, 22, 30 m; Y = 0.0, 0.6, -0.6 m)
tall_trees = [
    ("tall_tree_1", 12.0,  0.0),
    ("tall_tree_2", 22.0,  0.6),
    ("tall_tree_3", 30.0, -0.6),
]

xml_parts = []
for name, tx, ty in tall_trees:
    zg = hill_z(tx, ty)
    xml_parts.append(f"""
    <model name="{name}">
      <static>true</static>
      <pose>{tx:.2f} {ty:.2f} {zg:.2f} 0 0 0</pose>
      <link name="{name}_link">
        <collision name="trunk_col">
          <pose>0 0 8.0 0 0 0</pose>
          <geometry><cylinder><radius>0.70</radius><length>16.0</length></cylinder></geometry>
        </collision>
        <visual name="trunk_vis">
          <pose>0 0 8.0 0 0 0</pose>
          <geometry><cylinder><radius>0.70</radius><length>16.0</length></cylinder></geometry>
          <material><ambient>0.38 0.22 0.10 1</ambient><diffuse>0.46 0.28 0.14 1</diffuse></material>
        </visual>
        <collision name="canopy_col">
          <pose>0 0 13.5 0 0 0</pose>
          <geometry><sphere><radius>2.0</radius></sphere></geometry>
        </collision>
        <visual name="canopy_vis_1">
          <pose>0 0 12.2 0 0 0</pose>
          <geometry><sphere><radius>2.4</radius></sphere></geometry>
          <material><ambient>0.09 0.36 0.12 1</ambient><diffuse>0.13 0.46 0.16 1</diffuse></material>
        </visual>
        <visual name="canopy_vis_2">
          <pose>0.9 0.7 13.8 0 0 0</pose>
          <geometry><sphere><radius>1.8</radius></sphere></geometry>
          <material><ambient>0.12 0.42 0.14 1</ambient><diffuse>0.17 0.52 0.18 1</diffuse></material>
        </visual>
        <visual name="canopy_vis_3">
          <pose>-0.8 -0.6 14.5 0 0 0</pose>
          <geometry><sphere><radius>1.6</radius></sphere></geometry>
          <material><ambient>0.15 0.46 0.16 1</ambient><diffuse>0.21 0.56 0.20 1</diffuse></material>
        </visual>
      </link>
    </model>""")

txt = txt.replace("</world>", "".join(xml_parts) + "\n</world>")
open(dst, "w", encoding="utf-8").write(txt)
print(f"[OK] Da tao world tranh vat can: {dst} (3 cay cao 16m tai X = 12, 22, 30 m)")
PYEOF
