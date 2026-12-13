#!/usr/bin/env bash
# =========================================================================
# TAO seed_slope.sdf TRUC TIEP TU default.sdf GOC CUA PX4
# -> GIU NGUYEN 100% TU TRUONG, GPS, VAT LY CUA PX4 -> HET SACH LOI YAW!
# =========================================================================
set -e

WORLDS="$HOME/PX4-Autopilot/Tools/simulation/gz/worlds"
python3 - "$WORLDS/default.sdf" "$WORLDS/seed_slope.sdf" << 'PYEOF'
import sys

src, dst = sys.argv[1], sys.argv[2]
txt = open(src, encoding="utf-8").read()

# Doi ten world thanh seed_slope & tat bong do cho muot 60 FPS
txt = txt.replace('<world name="default">', '<world name="seed_slope">', 1)
txt = txt.replace('<cast_shadows>true</cast_shadows>', '<cast_shadows>false</cast_shadows>')

# Them ApplyLinkWrench + Mat doc 20 do + Tang da vat can (dung he toa do cua default.sdf: Dong=-X, Bac=-Y)
extra = """
    <plugin name="gz::sim::systems::ApplyLinkWrench" filename="gz-sim-apply-link-wrench-system"/>

    <!-- MAT PHANG DOI DOC 20 DO (40m x 30m) DAT DUNG VUNG BAY THUC TE (+X, +Y) -->
    <model name="slope_terrain_20deg">
      <static>true</static>
      <pose>23.0 15.0 6.50 0 -0.349066 0</pose>
      <link name="slope_link">
        <collision name="slope_col"><geometry><box><size>40.0 30.0 0.4</size></box></geometry></collision>
        <visual name="slope_vis">
          <geometry><box><size>40.0 30.0 0.4</size></box></geometry>
          <material><ambient>0.36 0.48 0.24 1</ambient><diffuse>0.42 0.56 0.28 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- VAT CAN 1: Tang da lon tai (+22, +16) -->
    <model name="obstacle_rock_1">
      <static>true</static>
      <pose>22.0 16.0 7.6 0 0 0</pose>
      <link name="rock_link">
        <collision name="col"><geometry><cylinder><radius>3.2</radius><length>3.0</length></cylinder></geometry></collision>
        <visual name="vis">
          <geometry><cylinder><radius>3.2</radius><length>3.0</length></cylinder></geometry>
          <material><ambient>0.55 0.25 0.20 1</ambient><diffuse>0.65 0.28 0.22 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- VAT CAN 2: Cum da / goc cay tai (+13, +9) - khop 100% Kich ban B RANSAC -->
    <model name="obstacle_rock_2">
      <static>true</static>
      <pose>13.0 9.0 4.07 0 0 0</pose>
      <link name="rock2_link">
        <collision name="col"><geometry><cylinder><radius>3.0</radius><length>3.0</length></cylinder></geometry></collision>
        <visual name="vis">
          <geometry><cylinder><radius>3.0</radius><length>3.0</length></cylinder></geometry>
          <material><ambient>0.48 0.32 0.22 1</ambient><diffuse>0.58 0.38 0.25 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- VAT CAN 3: Tan cay / bui ram lon tai (+30, +22) - khop 100% Kich ban B RANSAC -->
    <model name="obstacle_tree_3">
      <static>true</static>
      <pose>30.0 22.0 10.76 0 0 0</pose>
      <link name="tree3_link">
        <collision name="col"><geometry><cylinder><radius>3.5</radius><length>3.2</length></cylinder></geometry></collision>
        <visual name="canopy_vis">
          <geometry><cylinder><radius>3.5</radius><length>3.2</length></cylinder></geometry>
          <material><ambient>0.12 0.35 0.14 1</ambient><diffuse>0.16 0.45 0.18 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- BAI DAP CHINH XAC ARUCO MARKER (1.0m x 1.0m) DAT LECH TAI (X=2.0, Y=-2.0) DE KIEM CHUNG PRECISION LANDING -->
    <model name="aruco_landing_pad">
      <static>true</static>
      <pose>2.0 -2.0 0.01 0 0 0</pose>
      <link name="pad_link">
        <visual name="white_base">
          <geometry><box><size>1.0 1.0 0.02</size></box></geometry>
          <material><ambient>0.96 0.96 0.96 1</ambient><diffuse>1.0 1.0 1.0 1</diffuse></material>
        </visual>
        <visual name="black_border_n"><pose>0 0.38 0.012 0 0 0</pose><geometry><box><size>0.84 0.08 0.004</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <visual name="black_border_s"><pose>0 -0.38 0.012 0 0 0</pose><geometry><box><size>0.84 0.08 0.004</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <visual name="black_border_e"><pose>0.38 0 0.012 0 0 0</pose><geometry><box><size>0.08 0.84 0.004</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <visual name="black_border_w"><pose>-0.38 0 0.012 0 0 0</pose><geometry><box><size>0.08 0.84 0.004</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <!-- Hoa tiet ma ArUco + tam do H -->
        <visual name="aruco_c1"><pose>-0.16 0.16 0.012 0 0 0</pose><geometry><box><size>0.22 0.22 0.004</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <visual name="aruco_c2"><pose>0.16 -0.16 0.012 0 0 0</pose><geometry><box><size>0.22 0.22 0.004</size></box></geometry><material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material></visual>
        <visual name="center_dot"><pose>0 0 0.013 0 0 0</pose><geometry><cylinder><radius>0.08</radius><length>0.004</length></cylinder></geometry><material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.95 0.15 0.15 1</diffuse></material></visual>
      </link>
    </model>
"""

txt = txt.replace("</world>", extra + "\n</world>")
open(dst, "w", encoding="utf-8").write(txt)
print("[OK] Da tao seed_slope.sdf chuan tu default.sdf goc cua PX4 (KHONG BAO GIO LOI YAW)!")
PYEOF

rm -f ~/PX4-Autopilot/build/px4_sitl_default/rootfs/eeprom/parameters*
echo "[OK] Da reset eeprom parameters sach se!"
