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

# Sai khung 325mm x 325mm (duong cheo 455mm -> +/- 0.1625 m) & nang ca 4 dong co rotor len TREN mat tam Arm (Z = 0.115 m)
txt = re.sub(r'0\.174', '0.1625', txt)
txt = re.sub(r'0\.173', '0.1625', txt)
txt, n_rot = re.subn(r'(<link name="rotor_[0-3]">[\s\S]*?<pose[^>]*>\s*\S+\s+\S+\s+)\S+', r'\g<1>0.115', txt)
print(f"[OK] Da nang {n_rot}/4 cum dong co + canh quat len tren mat tam Arm (Z = 0.115 m)!")

# Tang do cung & giam chan tiep xuc mat dat cho tai 5-6 kg -> HET HAN NHUN NHAY / LUN XUONG TREN MAT DAT!
txt = re.sub(r'<min_depth>[^<]+</min_depth>', '<min_depth>0.002</min_depth>', txt)
txt = re.sub(r'<max_vel>[^<]+</max_vel>', '<max_vel>0.0</max_vel>', txt)
txt = re.sub(r'<kp>[^<]+</kp>', '<kp>500000.0</kp>', txt)
txt = re.sub(r'<kd>[^<]+</kd>', '<kd>50.0</kd>', txt)

# Tang motorConstant trong x500_base (neu co)
txt, n_base = re.subn(r'<motorConstant>[^<]+</motorConstant>', '<motorConstant>3.125e-05</motorConstant>', txt)

# --- THAY THE TOAN BO KHUNG HIEN THI <visual> CUA x500_base BANG FULL CAD SOLIDWORKS THAT CUA NHOM! ---
import shutil
cad_src = "/mnt/f/Dự án Drone bắn hạt giống/Simulation_Realistic_Hill_100Seeds/cad_meshes"
mesh_dst = os.path.join(models_dir, "x500_base/meshes")
os.makedirs(mesh_dst, exist_ok=True)

full_frame_src = os.path.join(cad_src, "uav_frame_carbon.stl")
full_red_src   = os.path.join(cad_src, "uav_plate_red.stl")
full_green_src = os.path.join(cad_src, "uav_skids_green.stl")

if os.path.exists(full_frame_src) and os.path.exists(full_red_src) and os.path.exists(full_green_src):
    f_dst = os.path.join(mesh_dst, "uav_frame_carbon.stl")
    r_dst = os.path.join(mesh_dst, "uav_plate_red.stl")
    g_dst = os.path.join(mesh_dst, "uav_skids_green.stl")
    shutil.copy2(full_frame_src, f_dst)
    shutil.copy2(full_red_src, r_dst)
    shutil.copy2(full_green_src, g_dst)
    rp_src = os.path.join(cad_src, "uav_rplidar_a1m8.stl")
    if os.path.exists(rp_src):
        shutil.copy2(rp_src, os.path.join(mesh_dst, "uav_rplidar_a1m8.stl"))

    # Xoa cac the <visual> mac dinh CHI ben trong <link name="base_link"> (giu nguyen <collision> va 4 canh quat quay!)
    def replace_base_visuals(m):
        block = m.group(0)
        block = re.sub(r'<visual\b[^>]*>[\s\S]*?</visual>', '', block)
        cad_vis = f"""
      <visual name="uav_full_carbon_vis">
        <pose>0 0 0 0 0 0</pose>
        <geometry><mesh><uri>file://{f_dst}</uri><scale>1 1 1</scale></mesh></geometry>
        <material><ambient>0.18 0.20 0.23 1</ambient><diffuse>0.26 0.29 0.33 1</diffuse><specular>0.35 0.35 0.38 1</specular></material>
      </visual>
      <visual name="uav_red_lidar_plate_vis">
        <pose>0 0 0 0 0 0</pose>
        <geometry><mesh><uri>file://{r_dst}</uri><scale>1 1 1</scale></mesh></geometry>
        <material><ambient>0.82 0.10 0.10 1</ambient><diffuse>0.92 0.15 0.14 1</diffuse><specular>0.3 0.2 0.2 1</specular></material>
      </visual>
      <visual name="uav_green_skids_vis">
        <pose>0 0 0 0 0 0</pose>
        <geometry><mesh><uri>file://{g_dst}</uri><scale>1 1 1</scale></mesh></geometry>
        <material><ambient>0.32 0.56 0.24 1</ambient><diffuse>0.42 0.68 0.30 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>
      </visual>
    </link>"""
        return block[:-len("</link>")] + cad_vis

    txt = re.sub(r'<link name="base_link">[\s\S]*?</link>', replace_base_visuals, txt, count=1)
    print("[OK] Da thay the TOAN BO KHUNG x500 bang FULL CAD SOLIDWORKS THAT (Carbon + Tam do + Mut xanh + RPLIDAR + Jetson + TF-Luna + RunCam)!")

# Luon gan cam bien TF-Luna LiDAR huong thang xuong dat (SDF 1.9 <lidar>) cho ca GD 1 va GD 2!
tfluna_xml = f"""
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

    <!-- CAMERA 1: CSI IMX219-77 HUONG VUONG GOC 90 DO DUOI THAN DRONE (CAM0 -> /cam90/image) -->
    <link name="cam90_link">
      <pose>0.07 0 -0.015 0 1.570796 0</pose>
      <inertial><mass>0.01</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>
      <visual name="cam90_pcb">
        <geometry><box><size>0.004 0.025 0.025</size></box></geometry>
        <material><ambient>0.08 0.28 0.72 1</ambient><diffuse>0.12 0.38 0.88 1</diffuse></material>
      </visual>
      <visual name="cam90_lens">
        <pose>0.008 0 0 0 1.570796 0</pose>
        <geometry><cylinder><radius>0.007</radius><length>0.014</length></cylinder></geometry>
        <material><ambient>0.05 0.05 0.06 1</ambient><diffuse>0.10 0.10 0.12 1</diffuse></material>
      </visual>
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

    <!-- CAMERA 2: PI CAM V2 HUONG CHEO 45 DO GAN NGAY DUOI MAT DUOI TAM DO GPS MAU DO (CAM1 -> /cam45/image) -->
    <link name="cam45_link">
      <pose>0.082 0 0.140 0 0.785398 0</pose>
      <inertial><mass>0.01</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>
      <visual name="cam45_pcb">
        <geometry><box><size>0.004 0.025 0.024</size></box></geometry>
        <material><ambient>0.08 0.55 0.18 1</ambient><diffuse>0.12 0.72 0.25 1</diffuse></material>
      </visual>
      <visual name="cam45_lens">
        <pose>0.007 0 0 0 1.570796 0</pose>
        <geometry><cylinder><radius>0.006</radius><length>0.012</length></cylinder></geometry>
        <material><ambient>0.05 0.05 0.06 1</ambient><diffuse>0.10 0.10 0.12 1</diffuse></material>
      </visual>
      <sensor name="cam45_piv2" type="camera">
        <always_on>true</always_on>
        <update_rate>15</update_rate>
        <topic>/cam45/image</topic>
        <camera>
          <horizontal_fov>1.086</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>60.0</far></clip>
        </camera>
      </sensor>
    </link>
    <joint name="cam45_joint" type="fixed">
      <parent>base_link</parent><child>cam45_link</child>
    </joint>

    <!-- CAMERA 3: RUNCAM FPV + VTX 5.8GHZ GIAM SAT TRUC TIEP CO CAU BAN (/runcam/image) -->
    <link name="runcam_link">
      <pose>-0.084 0 -0.033 0 0.96 0</pose>
      <inertial><mass>0.01</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>
      <sensor name="runcam_fpv" type="camera">
        <always_on>true</always_on>
        <update_rate>15</update_rate>
        <topic>/runcam/image</topic>
        <camera>
          <horizontal_fov>1.80</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.04</near><far>40.0</far></clip>
        </camera>
      </sensor>
    </link>
    <joint name="runcam_joint" type="fixed">
      <parent>base_link</parent><child>runcam_link</child>
    </joint>

    <!-- RPLIDAR A1M8: DE CO DINH, CHI PHAN DAU QUET TRON PHI 70MM QUAY 5.5 HZ (34.5 rad/s) & QUET 360 DO (/rplidar/scan)! -->
    <link name="rplidar_a1m8_link">
      <pose>0.00693 -0.00002 0.1777 0 0 0</pose>
      <inertial><mass>0.005</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>
      <visual name="rplidar_cad_vis">
        <geometry><mesh><uri>file://{os.path.join(mesh_dst, 'uav_rplidar_a1m8.stl')}</uri><scale>1 1 1</scale></mesh></geometry>
        <material><ambient>0.10 0.11 0.13 1</ambient><diffuse>0.16 0.18 0.21 1</diffuse><specular>0.4 0.4 0.45 1</specular></material>
      </visual>
      <visual name="rplidar_spin_marker">
        <pose>0.022 0 0.024 0 0 0</pose>
        <geometry><box><size>0.018 0.005 0.004</size></box></geometry>
        <material><ambient>0.95 0.15 0.10 1</ambient><diffuse>1.0 0.20 0.12 1</diffuse></material>
      </visual>
      <sensor name="rplidar_a1m8_360" type="gpu_lidar">
        <pose>0 0 0.015 0 0 0</pose>
        <always_on>true</always_on>
        <update_rate>10</update_rate>
        <topic>/rplidar/scan</topic>
        <lidar>
          <scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan>
          <range><min>0.15</min><max>12.0</max><resolution>0.01</resolution></range>
        </lidar>
      </sensor>
    </link>
    <joint name="rplidar_spin_joint" type="revolute">
      <parent>base_link</parent><child>rplidar_a1m8_link</child>
      <axis><xyz>0 0 1</xyz></axis>
    </joint>
    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>rplidar_spin_joint</joint_name>
      <initial_velocity>34.5</initial_velocity>
    </plugin>
"""
txt = txt.replace("</model>", tfluna_xml + "\n</model>")

if stage == "2":
    up_src = os.path.join(cad_src, "uav_shooter_upper.stl")
    nz_src = os.path.join(cad_src, "uav_shooter_nozzle.stl")
    fw1_src = os.path.join(cad_src, "uav_flywheel_1.stl")
    fw2_src = os.path.join(cad_src, "uav_flywheel_2.stl")
    if os.path.exists(up_src) and os.path.exists(nz_src):
        up_dst = os.path.join(mesh_dst, "uav_shooter_upper.stl")
        nz_dst = os.path.join(mesh_dst, "uav_shooter_nozzle.stl")
        fw1_dst = os.path.join(mesh_dst, "uav_flywheel_1.stl")
        fw2_dst = os.path.join(mesh_dst, "uav_flywheel_2.stl")
        shutil.copy2(up_src, up_dst)
        shutil.copy2(nz_src, nz_dst)
        shutil.copy2(fw1_src, fw1_dst)
        shutil.copy2(fw2_src, fw2_dst)
        shooter_xml = f"""
    <!-- CUM CO CAU BAN CAD SOLIDWORKS THAT CUA NHOM (Binh chua + Banh phan hat + 2 Servo MG996R + Khoa) -->
    <link name="shooter_upper_link">
      <pose>0 0 0 0 0 0</pose>
      <inertial>
        <mass>0.01</mass>
        <inertia><ixx>0.0002</ixx><iyy>0.0002</iyy><izz>0.0002</izz></inertia>
      </inertial>
      <visual name="upper_cad_vis">
        <geometry><mesh><uri>file://{up_dst}</uri><scale>1 1 1</scale></mesh></geometry>
        <material><ambient>0.55 0.58 0.62 1</ambient><diffuse>0.72 0.75 0.78 1</diffuse><specular>0.4 0.4 0.42 1</specular></material>
      </visual>
    </link>
    <joint name="shooter_upper_joint" type="fixed">
      <parent>base_link</parent><child>shooter_upper_link</child>
    </joint>

    <!-- CUM NOZZLE CAD SOLIDWORKS THAT XOAY QUANH TRUC SERVO (+Y) -->
    <link name="shooter_link">
      <pose>0 0 -0.1206 0 0 0</pose>
      <inertial>
        <mass>0.02</mass>
        <inertia><ixx>0.0005</ixx><iyy>0.0005</iyy><izz>0.0005</izz></inertia>
      </inertial>
      <visual name="nozzle_cad_vis">
        <geometry><mesh><uri>file://{nz_dst}</uri><scale>1 1 1</scale></mesh></geometry>
        <material><ambient>0.85 0.16 0.10 1</ambient><diffuse>0.95 0.22 0.14 1</diffuse><specular>0.3 0.25 0.25 1</specular></material>
      </visual>
    </link>

    <!-- DONG CO BANH DA 1 (dat dung trong hoc motor ben phai -Y cua Nozzle, dung yen 0 rad/s & chi quay khi ban!) -->
    <link name="flywheel_1_link">
      <pose relative_to="shooter_link">0.0147 -0.00035 -0.0628 0 0 0</pose>
      <inertial><mass>0.002</mass><inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz></inertia></inertial>
      <visual name="fw1_cad">
        <geometry><mesh><uri>file://{fw1_dst}</uri><scale>1 1 1</scale></mesh></geometry>
        <material><ambient>0.15 0.55 0.90 1</ambient><diffuse>0.20 0.68 1.0 1</diffuse></material>
      </visual>
      <visual name="motor1_bell">
        <pose>0 -0.024 0 1.570796 0 0</pose>
        <geometry><cylinder><radius>0.012</radius><length>0.026</length></cylinder></geometry>
        <material><ambient>0.12 0.12 0.14 1</ambient><diffuse>0.20 0.20 0.24 1</diffuse><specular>0.5 0.5 0.5 1</specular></material>
      </visual>
      <visual name="motor1_stripe">
        <pose>0.008 -0.024 0 0 0 0</pose>
        <geometry><box><size>0.012 0.027 0.003</size></box></geometry>
        <material><ambient>1.0 0.85 0.05 1</ambient><diffuse>1.0 0.90 0.10 1</diffuse></material>
      </visual>
    </link>
    <joint name="flywheel_1_joint" type="revolute">
      <parent>shooter_link</parent><child>flywheel_1_link</child>
      <axis><xyz>0 1 0</xyz></axis>
    </joint>

    <!-- DONG CO BANH DA 2 (dat dung trong hoc motor -Y cua Nozzle, quay nguoc chieu khi ban!) -->
    <link name="flywheel_2_link">
      <pose relative_to="shooter_link">-0.0094 -0.00035 -0.0641 0 0 0</pose>
      <inertial><mass>0.002</mass><inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz></inertia></inertial>
      <visual name="fw2_cad">
        <geometry><mesh><uri>file://{fw2_dst}</uri><scale>1 1 1</scale></mesh></geometry>
        <material><ambient>0.15 0.55 0.90 1</ambient><diffuse>0.20 0.68 1.0 1</diffuse></material>
      </visual>
      <visual name="motor2_bell">
        <pose>0 -0.024 0 1.570796 0 0</pose>
        <geometry><cylinder><radius>0.012</radius><length>0.026</length></cylinder></geometry>
        <material><ambient>0.12 0.12 0.14 1</ambient><diffuse>0.20 0.20 0.24 1</diffuse><specular>0.5 0.5 0.5 1</specular></material>
      </visual>
      <visual name="motor2_stripe">
        <pose>-0.008 -0.024 0 0 0 0</pose>
        <geometry><box><size>0.012 0.027 0.003</size></box></geometry>
        <material><ambient>0.10 0.95 0.35 1</ambient><diffuse>0.15 1.0 0.45 1</diffuse></material>
      </visual>
    </link>
    <joint name="flywheel_2_joint" type="revolute">
      <parent>shooter_link</parent><child>flywheel_2_link</child>
      <axis><xyz>0 1 0</xyz></axis>
    </joint>

    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>flywheel_1_joint</joint_name>
      <initial_velocity>0.0</initial_velocity>
    </plugin>
    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>flywheel_2_joint</joint_name>
      <initial_velocity>0.0</initial_velocity>
    </plugin>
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
        print("[OK] Da gan CO CAU BAN 3D CAD SOLIDWORKS THAT (Binh chua + 2 Servo + 2 Banh da + Nozzle) vao bung UAV!")
    else:
        shooter_xml = """
    <link name="shooter_link">
      <pose>0 0 -0.06 0 0 0</pose>
      <inertial><mass>0.02</mass><inertia><ixx>0.0005</ixx><iyy>0.0005</iyy><izz>0.0005</izz></inertia></inertial>
      <visual name="barrel_vis">
        <geometry><cylinder><radius>0.025</radius><length>0.16</length></cylinder></geometry>
        <material><ambient>0.85 0.12 0.10 1</ambient><diffuse>0.95 0.18 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="servo_joint" type="revolute">
      <parent>base_link</parent><child>shooter_link</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-0.65</lower><upper>0.65</upper></limit><dynamics><damping>0.01</damping><friction>0.0</friction></dynamics></axis>
    </joint>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>servo_joint</joint_name><topic>/model/x500_0/joint/servo_joint/0/cmd_pos</topic><p_gain>0.2</p_gain><d_gain>0.02</d_gain>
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
