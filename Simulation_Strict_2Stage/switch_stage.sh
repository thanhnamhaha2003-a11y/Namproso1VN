#!/usr/bin/env bash
# =========================================================================
# CHUYEN DOI CHINH XAC MO HINH VAT LY TRONG PX4 GAZEBO (5 KG <-> 6 KG)
# Sua DUNG CA 2 FILE:
#   - x500_base/model.sdf : khoi luong (5kg/6kg), quan tinh, sai truc 455/325mm, nong ban do
#   - x500/model.sdf      : 4x motorConstant = 3.125e-05 (tong luc nang 125N = 12.74 kgf!)
# =========================================================================
set -e
STAGE="${1:-2}"
MODELS="$HOME/PX4-Autopilot/Tools/simulation/gz/models"

for M in x500_base x500; do
    if [ ! -f "$MODELS/$M/model.sdf.orig" ]; then
        cp "$MODELS/$M/model.sdf" "$MODELS/$M/model.sdf.orig"
        echo "[BACKUP] Da sao luu $M/model.sdf.orig"
    fi
done

python3 - "$MODELS" "$STAGE" << 'PYEOF'
import os, re, sys

models_dir, stage = sys.argv[1], sys.argv[2]

# --- 1. PATCH x500_base/model.sdf (Khoi luong, quan tinh, sai khung, nong ban) ---
base_orig = open(os.path.join(models_dir, "x500_base/model.sdf.orig"), encoding="utf-8").read()
txt = base_orig

if stage == "2":
    # Giai doan 2 = 6.00 kg tong (base_link gom khung+pin+cum ban 5.83 kg + 4 canh 0.15 kg + nong do quay 0.02 kg = 6.00 kg)
    # De nong quay 0.02 kg (p_gain=0.2, d_gain=0.02) -> TUYET DOI KHONG RUNG CHAN DAP TREN DAT, HET HAN LOI YAW & LAG!
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<mass>)[^<]+(</mass>)', r'\g<1>5.83\g<2>', txt, count=1)
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<ixx>)[^<]+(</ixx>)', r'\g<1>0.092\g<2>', txt, count=1)
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<iyy>)[^<]+(</iyy>)', r'\g<1>0.092\g<2>', txt, count=1)
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<izz>)[^<]+(</izz>)', r'\g<1>0.145\g<2>', txt, count=1)
else:
    # 4.85 kg (base+pin) + 0.15 kg (4 canh) = 5.0 kg
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<mass>)[^<]+(</mass>)', r'\g<1>4.85\g<2>', txt, count=1)
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<ixx>)[^<]+(</ixx>)', r'\g<1>0.078\g<2>', txt, count=1)
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<iyy>)[^<]+(</iyy>)', r'\g<1>0.078\g<2>', txt, count=1)
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<izz>)[^<]+(</izz>)', r'\g<1>0.135\g<2>', txt, count=1)

# Sai khung 325mm x 325mm (duong cheo 455mm -> +/- 0.1625 m)
txt = re.sub(r'0\.174', '0.1625', txt)
txt = re.sub(r'0\.173', '0.1625', txt)

# Tang do cung & giam chan tiep xuc mat dat cho tai 5-6 kg -> HET HAN NHUN NHAY / LUN XUONG TREN MAT DAT!
txt = re.sub(r'<min_depth>[^<]+</min_depth>', '<min_depth>0.002</min_depth>', txt)
txt = re.sub(r'<max_vel>[^<]+</max_vel>', '<max_vel>0.0</max_vel>', txt)
txt = re.sub(r'<kp>[^<]+</kp>', '<kp>500000.0</kp>', txt)
txt = re.sub(r'<kd>[^<]+</kd>', '<kd>50.0</kd>', txt)

# Tang motorConstant trong x500_base (neu co)
txt, n_base = re.subn(r'<motorConstant>[^<]+</motorConstant>', '<motorConstant>3.125e-05</motorConstant>', txt)

# Luon gan cam bien TF-Luna LiDAR huong thang xuong dat (SDF 1.9 <lidar>) cho ca GD 1 va GD 2!
tfluna_xml = """
    <!-- CAM BIEN LIDAR TF-LUNA HUONG XUONG DAT (PHAT LIVE /tfluna/scan TRONG GAZEBO) -->
    <link name="tfluna_link">
      <pose>0.08 0 -0.05 0 1.570796 0</pose>
      <inertial><mass>0.01</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>
      <sensor name="tfluna_lidar" type="gpu_lidar">
        <always_on>true</always_on>
        <update_rate>20</update_rate>
        <topic>/tfluna/scan</topic>
        <lidar>
          <scan><horizontal><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></horizontal></scan>
          <range><min>0.2</min><max>30.0</max><resolution>0.01</resolution></range>
        </lidar>
      </sensor>
    </link>
    <joint name="tfluna_joint" type="fixed">
      <parent>base_link</parent><child>tfluna_link</child>
    </joint>

    <!-- CAMERA CSI IMX219-77 HUONG THANG XUONG 90 DO (CAM0 -> YOLOv8 & PRECISION LANDING ARUCO) -->
    <link name="cam90_link">
      <pose>0.05 0 -0.05 0 1.570796 0</pose>
      <inertial><mass>0.01</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>
      <sensor name="cam90_imx219" type="camera">
        <always_on>true</always_on>
        <update_rate>15</update_rate>
        <topic>/cam90/image</topic>
        <camera>
          <horizontal_fov>1.344</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>50.0</far></clip>
        </camera>
      </sensor>
    </link>
    <joint name="cam90_joint" type="fixed">
      <parent>base_link</parent><child>cam90_link</child>
    </joint>
"""
txt = txt.replace("</model>", tfluna_xml + "\n</model>")

if stage == "2":
    shooter_xml = """
    <!-- NONG BAN DO XOAY SERVO (nhe 0.02 kg de khop quay sieu em, tong khoi luong UAV van chuan 6.00 kg) -->
    <link name="shooter_link">
      <pose>0 0 -0.06 0 0 0</pose>
      <inertial>
        <mass>0.02</mass>
        <inertia><ixx>0.0005</ixx><iyy>0.0005</iyy><izz>0.0005</izz></inertia>
      </inertial>
      <visual name="barrel_vis">
        <geometry><cylinder><radius>0.025</radius><length>0.16</length></cylinder></geometry>
        <material><ambient>0.85 0.12 0.10 1</ambient><diffuse>0.95 0.18 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="servo_joint" type="revolute">
      <parent>base_link</parent>
      <child>shooter_link</child>
      <axis>
        <xyz>0 1 0</xyz>
        <limit><lower>-0.65</lower><upper>0.65</upper></limit>
        <dynamics><damping>0.01</damping><friction>0.0</friction></dynamics>
      </axis>
    </joint>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>servo_joint</joint_name>
      <topic>/model/x500_0/joint/servo_joint/0/cmd_pos</topic>
      <p_gain>0.2</p_gain>
      <d_gain>0.02</d_gain>
    </plugin>
    """
    txt = txt.replace("</model>", shooter_xml + "\n</model>")

open(os.path.join(models_dir, "x500_base/model.sdf"), "w", encoding="utf-8").write(txt)

# --- 2. PATCH x500/model.sdf (DAY MOI LA NOI CHUA 4 PLUGIN DONG CO!) ---
x500_orig = open(os.path.join(models_dir, "x500/model.sdf.orig"), encoding="utf-8").read()
x500_new, n_x500 = re.subn(r'<motorConstant>[^<]+</motorConstant>', '<motorConstant>3.125e-05</motorConstant>', x500_orig)
open(os.path.join(models_dir, "x500/model.sdf"), "w", encoding="utf-8").write(x500_new)

print(f"[OK] Da cap nhat motorConstant = 3.125e-05 (125N = 12.74 kgf): x500_base={n_base}, x500={n_x500}")
print(f"[OK] Che do hien tai: GIAI DOAN {stage} ({'6.0 KG + NONG DO XOAY SERVO' if stage=='2' else '5.0 KG THAO SUNG'})!")
PYEOF
