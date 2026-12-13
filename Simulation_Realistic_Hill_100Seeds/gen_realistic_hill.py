#!/usr/bin/env python3
"""
Tao luoi dia hinh doi nui tu nhien 3D (realistic_hill.stl) cho Gazebo Sim:
  - Bai cat/ha canh bang phang tai chan doi: X in [-6, 4], Y in [-6, 36], Z = 0
  - Suon doi cong uon luon tu nhien: X in [4, 44], Y in [-2, 36], do doc bien thien 8 deg -> 28 deg!
  - Xuat luon file Mission_Hill_Stage1_Survey.plan (bay quet khao sat GD 1 - 5.0 kg)
"""
import json, math, os, struct

OUT_DIR = r"f:\Dự án Drone bắn hạt giống\Simulation_Realistic_Hill_100Seeds"
os.makedirs(OUT_DIR, exist_ok=True)

def hill_z(x, y):
    if x <= 4.0:
        return 0.0
    dx = x - 4.0
    blend = min(1.0, dx / 8.0)
    # Suon doi cong muot: do doc tang dan tu ~8 deg (x=8) -> ~18 deg (x=22) -> ~27 deg (x=38)
    z = 0.0052 * (dx ** 2) + 0.10 * dx + 1.4 * math.sin((y - 4.0) / 7.0) * blend
    return max(0.0, z)

def hill_slope_deg(x, y):
    eps = 0.1
    dzdx = (hill_z(x + eps, y) - hill_z(x - eps, y)) / (2 * eps)
    dzdy = (hill_z(x, y + eps) - hill_z(x, y - eps)) / (2 * eps)
    return math.degrees(math.atan(math.hypot(dzdx, dzdy)))

def write_binary_stl(path, triangles):
    with open(path, 'wb') as f:
        f.write(b'Realistic 3D Hill Terrain for UAV Seed-Shooting (0-28 deg)'.ljust(80, b' '))
        f.write(struct.pack('<I', len(triangles)))
        for v1, v2, v3 in triangles:
            # Compute normal
            ux, uy, uz = v2[0]-v1[0], v2[1]-v1[1], v2[2]-v1[2]
            vx, vy, vz = v3[0]-v1[0], v3[1]-v1[1], v3[2]-v1[2]
            nx, ny, nz = uy*vz - uz*vy, uz*vx - ux*vz, ux*vy - uy*vx
            nl = math.sqrt(nx*nx + ny*ny + nz*nz) or 1.0
            f.write(struct.pack('<3f3f3f3fH',
                nx/nl, ny/nl, nz/nl,
                v1[0], v1[1], v1[2],
                v2[0], v2[1], v2[2],
                v3[0], v3[1], v3[2], 0))

def main():
    # Build 3D terrain mesh grid (1m resolution -> super smooth & fast collision in Gazebo!)
    xs = [float(x) for x in range(4, 46, 1)]
    ys = [float(y) for y in range(-2, 38, 1)]
    tris = []
    for i in range(len(xs) - 1):
        for j in range(len(ys) - 1):
            x0, x1 = xs[i], xs[i+1]
            y0, y1 = ys[j], ys[j+1]
            p00 = (x0, y0, hill_z(x0, y0))
            p10 = (x1, y0, hill_z(x1, y0))
            p11 = (x1, y1, hill_z(x1, y1))
            p01 = (x0, y1, hill_z(x0, y1))
            tris.append((p00, p10, p11))
            tris.append((p00, p11, p01))

    stl_path = os.path.join(OUT_DIR, "realistic_hill.stl")
    write_binary_stl(stl_path, tris)

    # Verify slope range across the 110-point planting zone X in [8..38], Y in [4..31]
    slopes = [hill_slope_deg(x, y) for x in range(8, 39, 3) for y in range(4, 32, 3)]
    print(f"[OK] Da tao luoi dia hinh doi 3D: {stl_path} ({len(tris)} tam giac)")
    print(f"     Do doc vung gieo 110 diem: Min = {min(slopes):.1f} deg | Max = {max(slopes):.1f} deg | Z_max = {hill_z(44, 15):.2f} m")

    # Generate Mission_Hill_Stage1_Survey.plan (5 duong quet phu kin 38m x 34m, cao do Z = 22m)
    HOME_LAT, HOME_LON, HOME_ALT = 47.397971, 8.546164, 488.0
    R_earth = 6378137.0
    Z_survey = 22.0
    y_lines = [4, 11, 18, 25, 32]
    x_ends  = [6, 40]
    items = [{
        'AMSLAltAboveTerrain': 10, 'Altitude': 10, 'AltitudeMode': 1, 'autoContinue': True,
        'command': 22, 'doJumpId': 1, 'frame': 3, 'params': [0, 0, 0, None, HOME_LAT, HOME_LON, 10], 'type': 'SimpleItem'
    }]
    seq = 1
    for iy, y in enumerate(y_lines):
        xs_seq = x_ends if iy % 2 == 0 else list(reversed(x_ends))
        for x in xs_seq:
            seq += 1
            lat = HOME_LAT + (y / R_earth) * (180.0 / math.pi)
            lon = HOME_LON + (x / (R_earth * math.cos(math.radians(HOME_LAT)))) * (180.0 / math.pi)
            items.append({
                'AMSLAltAboveTerrain': Z_survey, 'Altitude': Z_survey, 'AltitudeMode': 1, 'autoContinue': True,
                'command': 16, 'doJumpId': seq, 'frame': 3, 'params': [0, 0.5, 0, None, lat, lon, Z_survey], 'type': 'SimpleItem'
            })
    # Diem tiep can ve bai dap gia lap sai so GPS ~1.9m tai (1.5, -1.2, Z=8m) de CAM0 ArUco tu can tam & ha canh!
    seq += 1
    lat_app = HOME_LAT + (-1.2 / R_earth) * (180.0 / math.pi)
    lon_app = HOME_LON + (1.5 / (R_earth * math.cos(math.radians(HOME_LAT)))) * (180.0 / math.pi)
    items.append({
        'AMSLAltAboveTerrain': 8.0, 'Altitude': 8.0, 'AltitudeMode': 1, 'autoContinue': True,
        'command': 16, 'doJumpId': seq, 'frame': 3, 'params': [8.0, 0.5, 0, None, lat_app, lon_app, 8.0], 'type': 'SimpleItem'
    })
    seq += 1
    items.append({'autoContinue': True, 'command': 20, 'doJumpId': seq, 'frame': 2, 'params': [0, 0, 0, 0, 0, 0, 0], 'type': 'SimpleItem'})

    plan1 = {
        'fileType': 'Plan', 'geoFence': {'circles': [], 'polygons': [], 'version': 2},
        'groundStation': 'QGroundControl',
        'mission': {'cruiseSpeed': 4.0, 'firmwareType': 12, 'globalPlanAltitudeMode': 1, 'hoverSpeed': 2.0,
                    'items': items, 'plannedHomePosition': [HOME_LAT, HOME_LON, HOME_ALT], 'vehicleType': 2, 'version': 2},
        'rallyPoints': {'points': [], 'version': 2}, 'version': 1
    }
    p1_path = os.path.join(OUT_DIR, "Mission_Hill_Stage1_Survey.plan")
    with open(p1_path, 'w', encoding='utf-8') as f:
        json.dump(plan1, f, indent=2)
    print(f"[OK] Da tao ke hoach bay quet GD 1: {p1_path}")

if __name__ == '__main__':
    main()
