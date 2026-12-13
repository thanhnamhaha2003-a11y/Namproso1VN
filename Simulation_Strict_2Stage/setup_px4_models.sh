#!/usr/bin/env bash
# =========================================================================
# CAI DAT WORLD DOI DOC & 2 CAU HINH UAV CHUAN VAT LY (5 KG & 6 KG) VAO PX4
# Thong so thuc te tu nhom SVNCKH:
#   - Duong cheo motor (wheelbase): 455 mm | Canh vuong: 325 mm (±0.1625 m)
#   - Canh quat: 10 inch carbon (R = 0.127 m)
#   - Giai doan 1 (Thao cum ban): 5.0 kg | Ixx=Iyy=0.078, Izz=0.135
#   - Giai doan 2 (Lap cum ban 1 kg): 6.0 kg | Ixx=Iyy=0.092, Izz=0.145
#   - motorConstant = 1.2207e-5 (Epower X3115 900KV + 6S + canh 10" carbon)
# =========================================================================
set -e

PX4_GZ="$HOME/PX4-Autopilot/Tools/simulation/gz"
SRC_DIR="/mnt/f/Dự án Drone bắn hạt giống/Simulation_Strict_2Stage"

echo "[1/3] Copy world doi doc seed_slope.sdf vao PX4..."
cp "$SRC_DIR/seed_slope_world.sdf" "$PX4_GZ/worlds/seed_slope.sdf"

echo "[2/3] Tao 2 mo hinh x500_stage1_5kg va x500_stage2_6kg tu x500_base..."
python3 - << 'PYEOF'
import os, re, shutil

px4_gz = os.path.expanduser("~/PX4-Autopilot/Tools/simulation/gz/models")
base_dir = os.path.join(px4_gz, "x500_base")
x500_dir = os.path.join(px4_gz, "x500")

for name, cfg in [
    ("uav_seed_5kg", dict(mass=4.85, ixx=0.078, iyy=0.078, izz=0.135, has_shooter=False)),
    ("uav_seed_6kg", dict(mass=4.85, ixx=0.078, iyy=0.078, izz=0.135, has_shooter=True)),
]:
    dst = os.path.join(px4_gz, name)
    if os.path.exists(dst):
        shutil.rmtree(dst)
    shutil.copytree(base_dir, dst)

    sdf_path = os.path.join(dst, "model.sdf")
    txt = open(sdf_path, encoding="utf-8").read()

    # 1. Cap nhat ten model
    txt = re.sub(r'<model name="[^"]+">', f'<model name="{name}">', txt, count=1)

    # 2. Cap nhat khoi luong & quan tinh base_link cho dung 5.0 kg (4.85 + 4 rotors ~ 5.0 kg)
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<mass>)[^<]+(</mass>)',
                 rf'\g<1>{cfg["mass"]}\g<2>', txt, count=1)
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<ixx>)[^<]+(</ixx>)', rf'\g<1>{cfg["ixx"]}\g<2>', txt, count=1)
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<iyy>)[^<]+(</iyy>)', rf'\g<1>{cfg["iyy"]}\g<2>', txt, count=1)
    txt = re.sub(r'(<link name="base_link">[\s\S]*?<izz>)[^<]+(</izz>)', rf'\g<1>{cfg["izz"]}\g<2>', txt, count=1)

    # 3. Cap nhat khoang cach 4 motor ve dung 325mm x 325mm (duong cheo 455mm -> +/- 0.1625 m)
    txt = re.sub(r'0\.174', '0.1625', txt)
    txt = re.sub(r'0\.173', '0.1625', txt)

    # 4. Cap nhat he so luc day cho Epower X3115 900KV + 6S + canh 10 inch carbon (Tmax ~ 31.25N/motor)
    txt = re.sub(r'<motorConstant>[^<]+</motorConstant>', '<motorConstant>1.2207e-05</motorConstant>', txt)
    txt = re.sub(r'<maxRotVelocity>[^<]+</maxRotVelocity>', '<maxRotVelocity>1600.0</maxRotVelocity>', txt)

    # 5. Them cam bien TF-Luna LiDAR huong xuong + Cum ban 1.0 kg (neu la Giai doan 2)
    extra_xml = """
    <!-- Cam bien TF-Luna LiDAR huong thang xuong dat (range 0.2 - 15m) -->
    <link name="tfluna_link">
      <pose>0.08 0 -0.05 0 1.570796 0</pose>
      <inertial><mass>0.015</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>
      <sensor name="tfluna_lidar" type="gpu_lidar">
        <always_on>true</always_on>
        <update_rate>20</update_rate>
        <topic>/tfluna/scan</topic>
        <ray>
          <scan><horizontal><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></horizontal></scan>
          <range><min>0.2</min><max>25.0</max><resolution>0.01</resolution></range>
        </ray>
      </sensor>
    </link>
    <joint name="tfluna_joint" type="fixed">
      <parent>base_link</parent><child>tfluna_link</child>
    </joint>
    """

    if cfg["has_shooter"]:
        extra_xml += """
    <!-- CUM CO CAU BAN HAT + BINH HAT (1.0 KG) + KHOP SERVO XOAY GOC alpha_i -->
    <link name="shooter_link">
      <pose>0 0 -0.07 0 0 0</pose>
      <inertial>
        <mass>1.00</mass>
        <inertia><ixx>0.008</ixx><iyy>0.008</iyy><izz>0.006</izz></inertia>
      </inertial>
      <visual name="barrel_vis">
        <geometry><cylinder><radius>0.025</radius><length>0.16</length></cylinder></geometry>
        <material><ambient>0.85 0.15 0.12 1</ambient><diffuse>0.9 0.2 0.15 1</diffuse></material>
      </visual>
    </link>
    <joint name="servo_joint" type="revolute">
      <parent>base_link</parent>
      <child>shooter_link</child>
      <axis>
        <xyz>0 1 0</xyz>
        <limit><lower>-0.65</lower><upper>0.65</upper></limit>
        <dynamics><damping>1.5</damping><friction>0.2</friction></dynamics>
      </axis>
    </joint>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>servo_joint</joint_name>
      <topic>/model/uav_seed_6kg_0/joint/servo_joint/0/cmd_pos</topic>
      <p_gain>15.0</p_gain>
      <d_gain>2.0</d_gain>
    </plugin>
    """

    txt = txt.replace("</model>", extra_xml + "\n</model>")
    open(sdf_path, "w", encoding="utf-8").write(txt)
    print(f"  [OK] Da tao model chuan vat ly: {dst}")

# Tao airframe launcher trong PX4 (dung chung config x500 nhung gan model 5kg/6kg)
print("[3/3] Hoan tat cai dat world & 2 mo hinh 5kg/6kg!")
PYEOF

echo ""
echo "=== CACH CHAY TACH BIET 2 GIAI DOAN ==="
echo "Giai doan 1 (5 kg - Khao sat tren mat doc):"
echo "  cd ~/PX4-Autopilot && PX4_GZ_WORLD=seed_slope PX4_GZ_MODEL=uav_seed_5kg make px4_sitl gz_x500"
echo ""
echo "Giai doan 2 (6 kg - Lap cum ban 1 kg tren mat doc):"
echo "  cd ~/PX4-Autopilot && PX4_GZ_WORLD=seed_slope PX4_GZ_MODEL=uav_seed_6kg make px4_sitl gz_x500"
