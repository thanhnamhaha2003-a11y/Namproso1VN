#!/usr/bin/env python3
"""
Chuyen doi & ghep bo file CAD SolidWorks (.STL) that cua nhom thanh 2 cum luoi 3D chuan Gazebo Sim:
  1. cad_meshes/shooter_upper_cad.stl  : Cum co dinh duoi bung UAV (Binh chua hat, Banh phan hat, Nap,
                                         Co cau khoa, 2x Servo MG996R, Gia do RunCam)
  2. cad_meshes/shooter_nozzle_cad.stl : Cum xoay 1 truc (NOZZLE + 2x Banh da doi xung) dat tam tai khop servo_joint!
He toa do: SolidWorks (mm, Y-up, truc xoay X) -> Gazebo (m, Z-up, truc xoay Y):
  (X_gz, Y_gz, Z_gz) = ((Z_sw - Z0), (X_sw - X0), (Y_sw - Y0)) * 0.001   (det = +1, giu nguyen phap tuyen!)
"""
import math, os, struct

SRC_DIR = r"C:\Users\NAM\.gemini\antigravity\brain\a4a9e467-c17c-49a0-9128-d62bdfc13890\.user_uploaded"
OUT_DIR = r"f:\Dự án Drone bắn hạt giống\Simulation_Realistic_Hill_100Seeds\cad_meshes"
os.makedirs(OUT_DIR, exist_ok=True)

# Tam tham chieu trong he SolidWorks (mm):
# - X0 = 70.8 (tam doi xung 2 banh da & binh chua)
# - Z0 = 126.0 (tam giua 2 banh da 115.4 & 139.5 va khop xoay Servo MG996R-5)
# - Y_TOP = 211.4 (dinh co cau khoa gan vao day khung UAV)
# - Y_PIVOT = 92.0 (tam truc xoay cua Servo MG996R-5 & co ong NOZZLE)
X0, Z0 = 70.8, 126.0
Y_TOP = 211.4
Y_PIVOT = 92.0

UPPER_FILES = [
    "media_1797197754361_acfb95b4.stl",  # Binh chua hat
    "media_1797197754356_273abca2.stl",  # Banh phan hat
    "media_1797197754359_657b0c6f.stl",  # Nap cua buong phan hat
    "media_1797197754357_609678c4.stl",  # Co cau khoa
    "media_1797197754358_cd5e6629.stl",  # Servo MG996R-4 (nap hat)
    "media_1797197754358_e352eebd.stl",  # Servo MG996R-5 (xoay nong)
    "media_1797197754357_d7ac3041.stl",  # Gia do RunCam
    "media_1797197949449_4c7fd289.stl",  # RunCam Camera
    "media_1797197949449_d426b5fe.stl",  # Tam do pin
    "media_1797197754356_dd718bb9.stl",  # Cam bien do cao TF-Luna LiDAR
]

NOZZLE_FILES = [
    "media_1797197754358_a2e1152e.stl",  # NOZZLE
    "media_1797197754354_f79ef4d5.stl",  # Banh da 1
    "media_1797197754354_c77e70db.stl",  # Banh da 2
]

def sw_to_gz(x, y, z, y_ref):
    return ((z - Z0) * 0.001, (x - X0) * 0.001, (y - y_ref) * 0.001)

def merge_stls(file_list, out_path, y_ref, label):
    tris = []
    mn = [1e9, 1e9, 1e9]; mx = [-1e9, -1e9, -1e9]
    for fn in file_list:
        fp = os.path.join(SRC_DIR, fn)
        with open(fp, "rb") as f:
            f.read(80)
            ntri = struct.unpack("<I", f.read(4))[0]
            for _ in range(ntri):
                d = struct.unpack("<12fH", f.read(50))
                v1 = sw_to_gz(d[3], d[4], d[5], y_ref)
                v2 = sw_to_gz(d[6], d[7], d[8], y_ref)
                v3 = sw_to_gz(d[9], d[10], d[11], y_ref)
                ux, uy, uz = v2[0]-v1[0], v2[1]-v1[1], v2[2]-v1[2]
                vx, vy, vz = v3[0]-v1[0], v3[1]-v1[1], v3[2]-v1[2]
                nx, ny, nz = uy*vz - uz*vy, uz*vx - ux*vz, ux*vy - uy*vx
                nl = math.sqrt(nx*nx + ny*ny + nz*nz) or 1.0
                tris.append((nx/nl, ny/nl, nz/nl, v1, v2, v3))
                for v in (v1, v2, v3):
                    for j in range(3):
                        if v[j] < mn[j]: mn[j] = v[j]
                        if v[j] > mx[j]: mx[j] = v[j]
    with open(out_path, "wb") as f:
        f.write(f"Real SolidWorks CAD {label} for UAV Gazebo".encode("ascii").ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for nx, ny, nz, v1, v2, v3 in tris:
            f.write(struct.pack("<12fH", nx, ny, nz, *v1, *v2, *v3, 0))
    print(f"[OK] {os.path.basename(out_path)}: {len(tris)} tris | "
          f"X=[{mn[0]:.3f},{mx[0]:.3f}]m Y=[{mn[1]:.3f},{mx[1]:.3f}]m Z=[{mn[2]:.3f},{mx[2]:.3f}]m")

def main():
    merge_stls(UPPER_FILES, os.path.join(OUT_DIR, "shooter_upper_cad.stl"), Y_TOP, "Upper_Module")
    merge_stls(NOZZLE_FILES, os.path.join(OUT_DIR, "shooter_nozzle_cad.stl"), Y_PIVOT, "Nozzle_Flywheels")

if __name__ == "__main__":
    main()
