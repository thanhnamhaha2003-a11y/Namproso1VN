#!/usr/bin/env python3
"""
GIAI DOAN 1 (UAV 5.0 KG - THAO CUM BAN):
  - Doc truc tiep toa do UAV & khoang cach cam bien LiDAR TF-Luna (/tfluna/scan) tu Gazebo
  - Tinh cao do mat dat thuc Z_ground = Z_uav - d_lidar tren mat doc 20 do
  - Tu dong phat hien tang da vat can (obstacle_rock_1) -> loai bo vung cam
  - Tu dong sinh ra stage1_scanned_targets.csv & Mission_Stage2_Shooting.plan cho Giai doan 2!
"""
import csv, json, math, os, subprocess, threading, time
import numpy as np

BASE_DIR = "/mnt/f/Dự án Drone bắn hạt giống/Simulation_Strict_2Stage"
LOG1_CSV = os.path.join(BASE_DIR, "stage1_5kg_log.csv")
TGT_CSV  = os.path.join(BASE_DIR, "stage1_scanned_targets.csv")
PLAN2    = os.path.join(BASE_DIR, "Mission_Stage2_Shooting.plan")

HOME_LAT, HOME_LON, HOME_ALT = 47.397971, 8.546164, 488.0
H_SHOOT = 7.0  # Do cao ban cach mat dat thuc (m)

shared = {'lock': threading.Lock(), 'running': True, 'lidar_d': float('nan'), 'pose': None}

def lidar_thread():
    p = subprocess.Popen(
        ["gz", "topic", "-e", "-t", "/tfluna/scan"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
    )
    try:
        for line in p.stdout:
            if not shared['running']:
                break
            s = line.strip()
            if s.startswith('ranges:'):
                try:
                    val = float(s.split(':', 1)[1])
                    if 0.2 < val < 24.5:
                        with shared['lock']:
                            shared['lidar_d'] = val
                except ValueError:
                    pass
    finally:
        p.terminate()

def ransac_plane_fit(arr, n_iter=300, dist_thresh=0.25, seed=42):
    """
    Thuat toan RANSAC Plane Fitting (Random Sample Consensus):
      1. Chon ngau nhien 3 diem -> dung mat phang thu Z = a*x + b*y + c
      2. Dem so diem noi lai (inliers) thoa |Z_k - (a*x_k + b*y_k + c)| <= dist_thresh
      3. Chon mat phang co nhieu inliers nhat (loai bo hoan toan da tang / cay coi outliers)
      4. Khop tinh chinh (OLS refit) CHI tren tap inliers mat dat de dat do chinh xac cao nhat!
    """
    rng = np.random.default_rng(seed)
    N = len(arr)
    best_inliers = np.zeros(N, dtype=bool)
    best_cnt = 0

    for _ in range(n_iter):
        idx = rng.choice(N, size=3, replace=False)
        pts = arr[idx]
        A3 = np.column_stack([pts[:, 0], pts[:, 1], np.ones(3)])
        if abs(np.linalg.det(A3)) < 1e-6:
            continue
        coef_try = np.linalg.solve(A3, pts[:, 2])
        resid = np.abs(arr[:, 2] - (coef_try[0]*arr[:, 0] + coef_try[1]*arr[:, 1] + coef_try[2]))
        inliers = resid <= dist_thresh
        cnt = int(np.sum(inliers))
        if cnt > best_cnt:
            best_cnt = cnt
            best_inliers = inliers

    # Refit chinh xac tren tap inliers mat dat (da loai bo 100% outliers da/cay!)
    inlier_pts = arr[best_inliers]
    A_in = np.column_stack([inlier_pts[:, 0], inlier_pts[:, 1], np.ones(len(inlier_pts))])
    coef_opt, _, _, _ = np.linalg.lstsq(A_in, inlier_pts[:, 2], rcond=None)
    return coef_opt, best_inliers

def generate_stage2_plan(dem_pts):
    # Noi suy mat doc thuc bang RANSAC Plane Fitting (chong nhieu da tang / cay coi!)
    arr = np.array(dem_pts)  # [x, y, z_ground]
    coef, inlier_mask = ransac_plane_fit(arr, n_iter=300, dist_thresh=0.25)
    n_in = int(np.sum(inlier_mask))
    n_out = len(arr) - n_in
    slope_deg_fit = math.degrees(math.atan(math.hypot(coef[0], coef[1])))
    print(f"[RANSAC DEM] Inliers mat dat = {n_in}/{len(arr)} | Outliers vat can = {n_out}")
    print(f"[RANSAC DEM] Do doc uoc luong tu RANSAC: beta = {slope_deg_fit:.2f} deg (Chuan world = 20.00 deg)")

    # Tao luoi diem gieo 4 x 3 tren mat doc (X in [10..34], Y in [6..24])
    xs_grid = [10, 18, 26, 34]
    ys_grid = [6, 15, 24]
    targets = []
    wp_id = 0
    for iy, y in enumerate(ys_grid):
        xs = xs_grid if iy % 2 == 0 else list(reversed(xs_grid))
        for x in xs:
            wp_id += 1
            z_plane = coef[0]*x + coef[1]*y + coef[2]
            # Kiem tra cac diem LiDAR gan (x,y) trong ban kinh 3.5m xem co vat can nho cao > 0.65m khong
            dists = np.hypot(arr[:, 0] - x, arr[:, 1] - y)
            near = arr[dists < 3.5]
            allow = 1
            if len(near) > 0:
                max_excess = float(np.max(near[:, 2] - (coef[0]*near[:, 0] + coef[1]*near[:, 1] + coef[2])))
                if max_excess > 0.65:
                    allow = 0  # Phat hien tang da/vat can bang LiDAR that!
            z_uav = max(7.0, z_plane + H_SHOOT)
            targets.append({
                'ID': wp_id, 'X_m': x, 'Y_m': y, 'Z_ground_m': round(z_plane, 3),
                'Z_UAV_m': round(z_uav, 3), 'Beta_deg': round(slope_deg_fit, 2),
                'Alpha_Servo_deg': round(slope_deg_fit if allow else 0.0, 2),
                'Allow_Shoot': allow
            })

    with open(TGT_CSV, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(targets[0].keys()))
        w.writeheader()
        w.writerows(targets)

    # Xuat file .plan Giai doan 2 cho QGC (dung 4s tai diem hop le de hover & ban)
    R_earth = 6378137.0
    items = [{
        'AMSLAltAboveTerrain': 10, 'Altitude': 10, 'AltitudeMode': 1, 'autoContinue': True,
        'command': 22, 'doJumpId': 1, 'frame': 3, 'params': [0, 0, 0, None, HOME_LAT, HOME_LON, 10], 'type': 'SimpleItem'
    }]
    seq = 1
    for t in targets:
        seq += 1
        lat = HOME_LAT + (t['Y_m'] / R_earth) * (180.0 / math.pi)
        lon = HOME_LON + (t['X_m'] / (R_earth * math.cos(math.radians(HOME_LAT)))) * (180.0 / math.pi)
        hold = 4.0 if t['Allow_Shoot'] == 1 else 0.0
        items.append({
            'AMSLAltAboveTerrain': H_SHOOT, 'Altitude': t['Z_UAV_m'], 'AltitudeMode': 1, 'autoContinue': True,
            'command': 16, 'doJumpId': seq, 'frame': 3, 'params': [hold, 0.5, 0, None, lat, lon, t['Z_UAV_m']], 'type': 'SimpleItem'
        })
    seq += 1
    items.append({
        'autoContinue': True, 'command': 20, 'doJumpId': seq, 'frame': 2, 'params': [0, 0, 0, 0, 0, 0, 0], 'type': 'SimpleItem'
    })
    plan = {
        'fileType': 'Plan', 'geoFence': {'circles': [], 'polygons': [], 'version': 2},
        'groundStation': 'QGroundControl',
        'mission': {'cruiseSpeed': 2.5, 'firmwareType': 12, 'globalPlanAltitudeMode': 1, 'hoverSpeed': 1.2,
                    'items': items, 'plannedHomePosition': [HOME_LAT, HOME_LON, HOME_ALT], 'vehicleType': 2, 'version': 2},
        'rallyPoints': {'points': [], 'version': 2}, 'version': 1
    }
    with open(PLAN2, 'w', encoding='utf-8') as f:
        json.dump(plan, f, indent=2)
    ok_cnt = sum(t['Allow_Shoot'] for t in targets)
    print(f"[OK] Da xuat {TGT_CSV} ({ok_cnt}/{len(targets)} diem hop le) & {PLAN2} cho Giai doan 2!")

def main():
    print("[GD 1 - UAV 5.0 KG] Dang doc toa do & LiDAR TF-Luna tu Gazebo (world seed_slope)...", flush=True)
    threading.Thread(target=lidar_thread, daemon=True).start()

    proc = subprocess.Popen(
        ["gz", "topic", "-e", "-t", "/world/seed_slope/dynamic_pose/info"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
    )
    t0 = None
    last_t = -1.0
    log_rows = []
    dem_pts  = []
    in_uav = in_pos = False
    px = py = pz = 0.0

    try:
        for line in proc.stdout:
            s = line.strip()
            if s.startswith('name:'):
                in_uav = ('"uav_seed_5kg_0"' in s or '"x500_0"' in s)
                in_pos = False
            elif in_uav and s.startswith('position {'):
                in_pos = True
            elif in_uav and in_pos:
                if s.startswith('x:'): px = float(s.split(':', 1)[1])
                elif s.startswith('y:'): py = float(s.split(':', 1)[1])
                elif s.startswith('z:'): pz = float(s.split(':', 1)[1])
                elif s == '}':
                    in_pos = in_uav = False
                    now = time.time()
                    if t0 is None:
                        t0 = now
                        print(f"[OK] Bat song UAV 5.0 kg tai ({px:.2f}, {py:.2f}, {pz:.2f})! Hay nap Mission_Stage1_Survey.plan vao QGC va bay!", flush=True)
                    t = now - t0
                    if t - last_t < 0.15:
                        continue
                    last_t = t
                    with shared['lock']:
                        d_lid = shared['lidar_d']
                    z_g = (pz - d_lid) if not math.isnan(d_lid) else float('nan')
                    log_rows.append((t, px, py, pz, d_lid, z_g))
                    if pz > 5.0 and not math.isnan(z_g) and 5.0 <= px <= 40.0 and 1.0 <= py <= 29.0:
                        dem_pts.append((px, py, z_g))
                        if len(dem_pts) % 25 == 0:
                            print(f"[t={t:5.1f}s] Quet DEM: {len(dem_pts)} diem | UAV=({px:.1f},{py:.1f},{pz:.1f}) | LiDAR={d_lid:.2f}m -> Z_dat={z_g:.2f}m", flush=True)
    except KeyboardInterrupt:
        print("\n[STOP] Ket thuc bay khao sat Giai doan 1 -> Dang xu ly DEM & xuat Mission Giai doan 2...", flush=True)
    finally:
        shared['running'] = False
        proc.terminate()
        with open(LOG1_CSV, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['Time_s', 'X_m', 'Y_m', 'Z_m', 'LiDAR_m', 'Z_ground_m'])
            w.writerows(log_rows)
        print(f"[SAVED] {LOG1_CSV} ({len(log_rows)} mau)")
        if len(dem_pts) >= 10:
            generate_stage2_plan(dem_pts)
        else:
            print("[WARN] Chua du diem quet LiDAR tren mat doc (can >= 10 mau)!")

if __name__ == '__main__':
    main()
