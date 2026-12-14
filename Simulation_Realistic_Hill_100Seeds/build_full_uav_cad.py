#!/usr/bin/env python3
"""
Chuyen doi TOAN BO 120 file SolidWorks ASSEMBLY DONE (F:\Du an Drone ban hat giong\STL ket cau)
thanh bo 5 luoi 3D CAD chuan mau sac cho Gazebo Sim (PX4 x500):
  1. uav_frame_carbon.stl  : Khung carbon, 4 tay arm, chan dap, RPLIDAR A1M8, pin, VTX, TF-Luna, RunCam, GPS...
  2. uav_plate_red.stl     : Tam do RPLIDAR mau do noi bat tren dinh
  3. uav_skids_green.stl   : 4 ong mut chan dap mau xanh la
  4. uav_shooter_upper.stl : Cum co cau ban co dinh (Binh chua hat, Banh phan hat, Nap, Khoa, 2 Servo MG996R) -> bat o GD 2
  5. uav_shooter_nozzle.stl: Cum xoay 1 truc (NOZZLE + 2 Banh da doi xung) dat tam tai khop servo_joint -> xoay 90 deg o GD 2!

Canh toa do chinh xac den 1mm:
  - Tam 4 dong co SolidWorks: X0 = 255.15 mm, Z0 = 204.90 mm, Y_MOTORS = 341.3 mm
  - Dat Y_MOTORS -> Z_gz = +0.060 m (trung khit 4 canh quat quay cua PX4 x500 tai +/-0.162m, Z=+0.06m!)
  - Day mut chan dap (Y = 37.6 mm) -> Z_gz = -0.2437 m (dung khit mat tham ArUco Z=0!)
  - Khop xoay servo_joint (Y = 135.7 mm) -> Z_gz = -0.1456 m!
"""
import glob, math, os, struct

SRC_DIR = r"f:\Dự án Drone bắn hạt giống\STL kết cấu"
OUT_DIR = r"f:\Dự án Drone bắn hạt giống\Simulation_Realistic_Hill_100Seeds\cad_meshes"
os.makedirs(OUT_DIR, exist_ok=True)

X0, Z0 = 255.15, 204.90
Y_MOTORS = 341.3
Z_MOTORS_GZ = 0.085   # Nang +2.5cm de 4 mut chan dap xanh dung khit tren mat tham ArUco Z=0!
Y_PIVOT = 135.7
Z_PIVOT_GZ = Z_MOTORS_GZ - (Y_MOTORS - Y_PIVOT) * 0.001  # -0.1206 m

def sw_to_gz(x, y, z, z_origin_sw, z_offset_gz):
    # Pure proper rotation (det = +1): SolidWorks (X_lat, Y_up, Z_fwd) -> Gazebo (X_fwd, Y_lat, Z_up)
    return ((z - Z0) * 0.001, (x - X0) * 0.001, (y - z_origin_sw) * 0.001 + z_offset_gz)

def read_stl_tris(fp, y_ref, z_off, decimate_step=1):
    tris = []
    sz = os.path.getsize(fp)
    with open(fp, "rb") as f:
        f.read(80)
        ntri = struct.unpack("<I", f.read(4))[0]
        if 84 + ntri * 50 != sz:
            return tris
        for i in range(ntri):
            raw = f.read(50)
            if decimate_step > 1 and (i % decimate_step != 0):
                continue
            d = struct.unpack("<12fH", raw)
            v1 = sw_to_gz(d[3], d[4], d[5], y_ref, z_off)
            v2 = sw_to_gz(d[6], d[7], d[8], y_ref, z_off)
            v3 = sw_to_gz(d[9], d[10], d[11], y_ref, z_off)
            ux, uy, uz = v2[0]-v1[0], v2[1]-v1[1], v2[2]-v1[2]
            vx, vy, vz = v3[0]-v1[0], v3[1]-v1[1], v3[2]-v1[2]
            nx, ny, nz = uy*vz - uz*vy, uz*vx - ux*vz, ux*vy - uy*vx
            nl = math.sqrt(nx*nx + ny*ny + nz*nz) or 1.0
            tris.append((nx/nl, ny/nl, nz/nl, v1, v2, v3))
    return tris

def write_stl(out_path, tris, label):
    with open(out_path, "wb") as f:
        f.write(f"Full UAV SolidWorks CAD {label}".encode("ascii").ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for nx, ny, nz, v1, v2, v3 in tris:
            f.write(struct.pack("<12fH", nx, ny, nz, *v1, *v2, *v3, 0))
    mb = os.path.getsize(out_path) / (1024 * 1024)
    print(f"[OK] {os.path.basename(out_path):24s}: {len(tris):7d} tris ({mb:4.2f} MB)")

def main():
    files = sorted(set(glob.glob(os.path.join(SRC_DIR, "*.STL")) + glob.glob(os.path.join(SRC_DIR, "*.stl"))))
    groups = {
        "frame": [], "red_plate": [], "green_skids": [],
        "shooter_upper": [], "shooter_nozzle": [], "fw1": [], "fw2": [], "rplidar": []
    }
    # Tam truc quay RPLIDAR A1M8 trong he SolidWorks (mm): X=255.1, Y=430.6, Z=198.8 -> GZ (-0.0061, 0.0, +0.1743)
    skipped = 0
    for fp in files:
        name = os.path.basename(fp)
        nl = name.lower()
        # Bo qua file roi khong thuoc ASSEMBLY DONE va 4 vong bi an ben trong banh da (180k tam giac)
        if not name.startswith("ASSEMBLY DONE"):
            skipped += 1; continue
        if "bearing" in nl:
            skipped += 1; continue
        # Giam nhe tam giac cua bo mach Jetson Nano 2GB (295k -> ~74k) de Gazebo sieu muot ma van giu nguyen dang!
        step = 4 if "jetson nano 2gb" in nl else 1

        if "cơ cấu chấp hành" in nl:
            if "bánh đà-5" in nl:
                tris = read_stl_tris(fp, 72.9, 0.0, step)
                groups["fw1"].extend([(n[0],n[1],n[2], (v1[0]-0.0147,v1[1]+0.00035,v1[2]), (v2[0]-0.0147,v2[1]+0.00035,v2[2]), (v3[0]-0.0147,v3[1]+0.00035,v3[2])) for n0,n1,n2,v1,v2,v3 in tris for n in [(n0,n1,n2)]])
            elif "bánh đà-7" in nl:
                tris = read_stl_tris(fp, 71.6, 0.0, step)
                groups["fw2"].extend([(n[0],n[1],n[2], (v1[0]+0.0094,v1[1]+0.00035,v1[2]), (v2[0]+0.0094,v2[1]+0.00035,v2[2]), (v3[0]+0.0094,v3[1]+0.00035,v3[2])) for n0,n1,n2,v1,v2,v3 in tris for n in [(n0,n1,n2)]])
            elif "nozzle" in nl:
                groups["shooter_nozzle"].extend(read_stl_tris(fp, Y_PIVOT, 0.0, step))
            else:
                groups["shooter_upper"].extend(read_stl_tris(fp, Y_MOTORS, Z_MOTORS_GZ, step))
        elif "lidar a1m8" in nl:
            # Tach CHINH XAC chi phan dau quet tron phi 70mm (Y>433, r<=36mm quanh tam X=255.13, Z=211.83) de quay 5.5 Hz;
            # phan de duoi + motor + day dai giu CO DINH trong uav_frame_carbon.stl!
            sz = os.path.getsize(fp)
            with open(fp, "rb") as f:
                f.read(80); ntri = struct.unpack("<I", f.read(4))[0]
                if 84 + ntri * 50 == sz:
                    for _ in range(ntri):
                        d = struct.unpack("<12fH", f.read(50))
                        xm = (d[3]+d[6]+d[9])/3.0
                        ym = (d[4]+d[7]+d[10])/3.0
                        zm = (d[5]+d[8]+d[11])/3.0
                        is_turret = (ym > 433.0 and math.hypot(xm - 255.13, zm - 211.83) <= 36.0)
                        if is_turret:
                            v1 = ((d[5]-211.83)*0.001, (d[3]-255.13)*0.001, (d[4]-434.0)*0.001)
                            v2 = ((d[8]-211.83)*0.001, (d[6]-255.13)*0.001, (d[7]-434.0)*0.001)
                            v3 = ((d[11]-211.83)*0.001, (d[9]-255.13)*0.001, (d[10]-434.0)*0.001)
                        else:
                            v1 = sw_to_gz(d[3], d[4], d[5], Y_MOTORS, Z_MOTORS_GZ)
                            v2 = sw_to_gz(d[6], d[7], d[8], Y_MOTORS, Z_MOTORS_GZ)
                            v3 = sw_to_gz(d[9], d[10], d[11], Y_MOTORS, Z_MOTORS_GZ)
                        ux, uy, uz = v2[0]-v1[0], v2[1]-v1[1], v2[2]-v1[2]
                        vx, vy, vz = v3[0]-v1[0], v3[1]-v1[1], v3[2]-v1[2]
                        nx, ny, nz = uy*vz - uz*vy, uz*vx - ux*vz, ux*vy - uy*vx
                        nl_v = math.sqrt(nx*nx + ny*ny + nz*nz) or 1.0
                        tri = (nx/nl_v, ny/nl_v, nz/nl_v, v1, v2, v3)
                        if is_turret:
                            groups["rplidar"].append(tri)
                        else:
                            groups["frame"].append(tri)
        elif "tấm đỡ lidar" in nl:
            groups["red_plate"].extend(read_stl_tris(fp, Y_MOTORS, Z_MOTORS_GZ, step))
        elif "lót chân gear" in nl:
            groups["green_skids"].extend(read_stl_tris(fp, Y_MOTORS, Z_MOTORS_GZ, step))
        else:
            groups["frame"].extend(read_stl_tris(fp, Y_MOTORS, Z_MOTORS_GZ, step))

    print(f"Processed {len(files)-skipped} ASSEMBLY DONE parts (skipped {skipped} loose/bearing parts). Pivot Z_gz = {Z_PIVOT_GZ:.4f} m")
    write_stl(os.path.join(OUT_DIR, "uav_frame_carbon.stl"),   groups["frame"],          "Frame_Carbon")
    write_stl(os.path.join(OUT_DIR, "uav_plate_red.stl"),      groups["red_plate"],      "Red_LiDAR_Plate")
    write_stl(os.path.join(OUT_DIR, "uav_skids_green.stl"),    groups["green_skids"],    "Green_Foam_Skids")
    write_stl(os.path.join(OUT_DIR, "uav_rplidar_a1m8.stl"),   groups["rplidar"],        "RPLIDAR_A1M8_Spin")
    write_stl(os.path.join(OUT_DIR, "uav_shooter_upper.stl"),  groups["shooter_upper"],  "Shooter_Upper")
    write_stl(os.path.join(OUT_DIR, "uav_shooter_nozzle.stl"), groups["shooter_nozzle"], "Shooter_Nozzle_Body")
    write_stl(os.path.join(OUT_DIR, "uav_flywheel_1.stl"),     groups["fw1"],            "Flywheel_1")
    write_stl(os.path.join(OUT_DIR, "uav_flywheel_2.stl"),     groups["fw2"],            "Flywheel_2")

if __name__ == "__main__":
    main()
