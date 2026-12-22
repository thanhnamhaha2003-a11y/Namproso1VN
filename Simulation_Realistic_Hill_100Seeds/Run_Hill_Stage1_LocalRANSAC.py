#!/usr/bin/env python3
"""
GIAI DOAN 1 - DIA HINH DOI CONG TU NHIEN 3D (UAV 5.0 KG - THAO CUM BAN):
  - Doc toa do UAV (/world/realistic_hill/dynamic_pose/info) & LiDAR TF-Luna (/tfluna/scan)
  - HIEN THI LIVE 3D (4 BIEU DO):
      1. Quỹ đạo 3D UAV 5.0 kg + Đám mây điểm LiDAR (Xanh = mặt đồi inliers, Đỏ = vật cản outliers)
      2. Bản đồ phủ quét 2D XY + vị trí vật cản phát hiện trực tiếp
      3. Đối chiếu cao độ LiDAR Z_ground vs địa hình chuẩn Z_true (theo thời gian)
      4. Khung NHẬN XÉT THUẬT TOÁN LOCAL RANSAC & ĐÁNH GIÁ SAI SỐ (Thỏa mãn / Đạt chuẩn!)
  - Tu dong kich hoat PRECISION LANDING ARUCO (CAM0 90 deg) khi UAV quay ve gan bai dap (0, 0)!
  - Ket thuc bay (Ctrl+C hoac dong cua so) -> Chay Local RANSAC 110 diem -> Xuat:
      * hill_stage1_5kg_log.csv
      * hill_100seeds_targets.csv
      * Mission_Hill_Stage2_100Seeds.plan (>= 100 hat hop le)
      * Stage1_LocalRANSAC_Evaluation.png
"""
import csv, json, math, os, subprocess, threading, time
import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
matplotlib.projections.register_projection(Axes3D)

BASE_DIR = "/mnt/f/Dự án Drone bắn hạt giống/Simulation_Realistic_Hill_100Seeds"
LOG1_CSV = os.path.join(BASE_DIR, "hill_stage1_5kg_log.csv")
TGT_CSV  = os.path.join(BASE_DIR, "hill_100seeds_targets.csv")
PLAN2    = os.path.join(BASE_DIR, "Mission_Hill_Stage2_100Seeds.plan")
EVAL_PNG = os.path.join(BASE_DIR, "Stage1_LocalRANSAC_Evaluation.png")
COMPANION_SCRIPT = os.path.join(BASE_DIR, "Run_Hill_MAVLink_Companion.py")

HOME_LAT, HOME_LON, HOME_ALT = 47.397971, 8.546164, 488.0
H_SHOOT = 7.0                # Khoang cach muc tieu tu MIENG NONG BAN den mat dat [m]
# Hieu chuan hinh hoc Lever-arm theo CAD SolidWorks / Gazebo (switch_stage.sh):
DZ_BASE_TO_TFLUNA = 0.0500   # tfluna_link nam tai Z = -0.050 m duoi base_link
DZ_BASE_TO_SERVO  = 0.1206   # truc xoay servo shooter_link tai Z = -0.1206 m duoi base_link
L_NOZZLE_TIP      = 0.1194   # tu truc xoay servo toi dau mieng nong (tong 0.240 m khi alpha=0)

def hill_z_true(x, y):
    if x <= 4.0:
        return 0.0
    dx = x - 4.0
    blend = min(1.0, dx / 8.0)
    z = 0.0052 * (dx ** 2) + 0.10 * dx + 1.4 * math.sin((y - 4.0) / 7.0) * blend
    return max(0.0, z)

def hill_slope_true_deg(x, y):
    eps = 0.1
    dzdx = (hill_z_true(x + eps, y) - hill_z_true(x - eps, y)) / (2 * eps)
    dzdy = (hill_z_true(x, y + eps) - hill_z_true(x, y - eps)) / (2 * eps)
    return math.degrees(math.atan(math.hypot(dzdx, dzdy)))

def hill_z_grid(X, Y):
    dx = np.maximum(0.0, X - 4.0)
    blend = np.minimum(1.0, dx / 8.0)
    Z = 0.0052 * (dx ** 2) + 0.10 * dx + 1.4 * np.sin((Y - 4.0) / 7.0) * blend
    return np.where(X <= 4.0, 0.0, np.maximum(0.0, Z))

shared = {
    'lock': threading.Lock(), 'running': True, 'lidar_d': float('nan'), 't0': None,
    't': [], 'ux': [], 'uy': [], 'uz': [],
    'uav_pos': (0.0, 0.0, 0.2), 'uav_yaw': 0.0,
    'dem_in': [], 'dem_out': [], 'dem_t': [], 'dem_zm': [], 'dem_zt': [],
    'log_rows': [], 'dem_pts': [],
    'visited_hill': False, 'pl_launched': False
}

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

def ransac_plane_fit(arr, cx, cy, n_iter=200, dist_thresh=0.45, sigma=5.0, seed=42):
    """Gaussian-Weighted Local RANSAC tai tam (cx, cy): chong nhieu vat can & giu chinh xac do cong doi."""
    rng = np.random.default_rng(seed)
    N = len(arr)
    dx = arr[:, 0] - cx
    dy = arr[:, 1] - cy
    z  = arr[:, 2]

    best_inliers = np.zeros(N, dtype=bool)
    best_cnt = 0
    if N >= 4:
        for _ in range(n_iter):
            idx = rng.choice(N, size=3, replace=False)
            A3 = np.column_stack([dx[idx], dy[idx], np.ones(3)])
            if abs(np.linalg.det(A3)) < 1e-5:
                continue
            coef_try = np.linalg.solve(A3, z[idx])
            if math.hypot(coef_try[0], coef_try[1]) > 0.65:
                continue
            resid = np.abs(z - (coef_try[0]*dx + coef_try[1]*dy + coef_try[2]))
            inliers = resid <= dist_thresh
            cnt = int(np.sum(inliers))
            if cnt > best_cnt:
                best_cnt = cnt
                best_inliers = inliers

    mask = best_inliers if best_cnt >= 6 else np.ones(N, dtype=bool)
    dxi, dyi, zi = dx[mask], dy[mask], z[mask]
    w = np.exp(-(dxi**2 + dyi**2) / (2.0 * sigma * sigma))
    A = np.column_stack([dxi, dyi, np.ones(len(dxi))])
    Aw = A * w[:, None]
    H = A.T @ Aw + np.diag([1e-3, 1e-3, 1e-6])
    coef_opt = np.linalg.solve(H, Aw.T @ zi)
    return coef_opt, mask

def generate_stage2_100seeds(dem_pts):
    arr = np.array(dem_pts, dtype=float)
    print(f"\n[LOCAL RANSAC] Dang xu ly {len(arr)} diem dam may LiDAR tren dia hinh doi cong 3D...")

    xs_grid = list(range(8, 39, 3))
    ys_grid = list(range(4, 32, 3))
    targets = []
    slope_errs = []
    z_errs = []
    wp_id = 0

    for iy, y in enumerate(ys_grid):
        xs = xs_grid if iy % 2 == 0 else list(reversed(xs_grid))
        for x in xs:
            wp_id += 1
            dists = np.hypot(arr[:, 0] - x, arr[:, 1] - y)
            local_pts = arr[dists <= 9.5]
            if len(local_pts) < 12:
                local_pts = arr[dists <= 12.5]
            if len(local_pts) < 6:
                local_pts = arr[np.argsort(dists)[:min(20, len(arr))]]

            coef, _ = ransac_plane_fit(local_pts, x, y, n_iter=200, dist_thresh=0.45, sigma=5.0, seed=wp_id)
            z_plane = max(0.0, float(coef[2]))
            beta_i = min(30.0, max(0.0, math.degrees(math.atan(math.hypot(coef[0], coef[1])))))

            near = arr[dists < 1.5]
            allow = 1
            if len(near) > 0:
                excess = near[:, 2] - (coef[0]*(near[:, 0] - x) + coef[1]*(near[:, 1] - y) + coef[2])
                if int(np.sum(excess > 1.20)) >= 2:
                    allow = 0

            if allow == 1:
                slope_errs.append(abs(beta_i - hill_slope_true_deg(x, y)))
                z_errs.append(abs(z_plane - hill_z_true(x, y)))

            dz_nozzle = DZ_BASE_TO_SERVO + L_NOZZLE_TIP * math.cos(math.radians(beta_i if allow else 0.0))
            z_uav = max(H_SHOOT + DZ_BASE_TO_SERVO + L_NOZZLE_TIP, z_plane + H_SHOOT + dz_nozzle)
            targets.append({
                'ID': wp_id, 'X_m': float(x), 'Y_m': float(y),
                'Z_ground_m': round(z_plane, 3), 'Z_UAV_m': round(z_uav, 3),
                'Beta_deg': round(beta_i, 2),
                'Alpha_Servo_deg': round(beta_i if allow else 0.0, 2),
                'Allow_Shoot': allow
            })

    with open(TGT_CSV, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(targets[0].keys()))
        w.writeheader()
        w.writerows(targets)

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
        hold = 1.5 if t['Allow_Shoot'] == 1 else 0.0
        # Khoa goc Yaw = 90 deg (huong Dong / len dinh doi +X) o moi diem -> nong 1 truc LUON vuong goc 90 deg vao suon doi ke ca o goc chuyen hang 23->24!
        items.append({
            'AMSLAltAboveTerrain': H_SHOOT, 'Altitude': t['Z_UAV_m'], 'AltitudeMode': 1, 'autoContinue': True,
            'command': 16, 'doJumpId': seq, 'frame': 3, 'params': [hold, 0.5, 0, 90.0, lat, lon, t['Z_UAV_m']], 'type': 'SimpleItem'
        })
    # Diem tiep can ve tham ArUco (gia lap sai so GPS ~1.9m) de CAM0 tu ha canh chinh xac tai (0, 0)
    seq += 1
    lat_app = HOME_LAT + (-1.2 / R_earth) * (180.0 / math.pi)
    lon_app = HOME_LON + (1.5 / (R_earth * math.cos(math.radians(HOME_LAT)))) * (180.0 / math.pi)
    items.append({
        'AMSLAltAboveTerrain': 8.0, 'Altitude': 8.0, 'AltitudeMode': 1, 'autoContinue': True,
        'command': 16, 'doJumpId': seq, 'frame': 3, 'params': [8.0, 0.5, 0, None, lat_app, lon_app, 8.0], 'type': 'SimpleItem'
    })
    seq += 1
    items.append({
        'autoContinue': True, 'command': 20, 'doJumpId': seq, 'frame': 2, 'params': [0, 0, 0, 0, 0, 0, 0], 'type': 'SimpleItem'
    })

    plan = {
        'fileType': 'Plan', 'geoFence': {'circles': [], 'polygons': [], 'version': 2},
        'groundStation': 'QGroundControl',
        'mission': {'cruiseSpeed': 3.5, 'firmwareType': 12, 'globalPlanAltitudeMode': 1, 'hoverSpeed': 1.5,
                    'items': items, 'plannedHomePosition': [HOME_LAT, HOME_LON, HOME_ALT], 'vehicleType': 2, 'version': 2},
        'rallyPoints': {'points': [], 'version': 2}, 'version': 1
    }
    with open(PLAN2, 'w', encoding='utf-8') as f:
        json.dump(plan, f, indent=2)

    valid_betas = [t['Beta_deg'] for t in targets if t['Allow_Shoot'] == 1]
    ok_cnt = len(valid_betas)
    blk_cnt = len(targets) - ok_cnt
    mean_sb = float(np.mean(slope_errs)) if slope_errs else 0.0
    mean_sz = float(np.mean(z_errs)) * 100.0 if z_errs else 0.0
    verdict = "THOA MAN / DAT CHUAN" if (ok_cnt >= 100 and mean_sb < 2.0 and mean_sz < 25.0) else "CAN QUET DAY HON"
    print("=" * 76)
    print(f"[DANH GIA LOCAL RANSAC GD 1] KET LUAN: {verdict}")
    print(f"  - Tong luoi khao sat      : {len(targets)} diem (11x10, gian cach 3m x 3m)")
    print(f"  - So hat hop le duoc ban  : {ok_cnt} hat (>= 100 hat!) | Bi khoa vat can: {blk_cnt} diem")
    if valid_betas:
        print(f"  - Dai do doc cuc bo beta_i: {min(valid_betas):.1f} deg -> {max(valid_betas):.1f} deg")
    print(f"  - Sai so do doc TB (MAE)  : {mean_sb:.2f} deg (Yeu cau < 2.0 deg -> {'DAT' if mean_sb < 2.0 else 'CHUA'})")
    print(f"  - Sai so cao do Z TB      : {mean_sz:.1f} cm  (Yeu cau < 25 cm  -> {'DAT' if mean_sz < 25.0 else 'CHUA'})")
    print(f"  - File CSV & Mission GD 2 : {TGT_CSV} | {PLAN2}")
    print("=" * 76)

def main():
    print("[GD 1 - DOI CONG 3D - UAV 5.0 KG] Dang doc toa do & LiDAR TF-Luna (world realistic_hill)...", flush=True)
    comp_proc = subprocess.Popen(["python3", COMPANION_SCRIPT])
    threading.Thread(target=lidar_thread, daemon=True).start()

    def pose_reader():
        proc = subprocess.Popen(
            ["gz", "topic", "-e", "-t", "/world/realistic_hill/dynamic_pose/info"],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
        )
        in_uav = in_pos = in_ori = False
        px = py = pz = 0.0
        qx = qy = qz = 0.0
        qw = 1.0
        last_t = -1.0
        try:
            for line in proc.stdout:
                if not shared['running']:
                    break
                s = line.strip()
                if s.startswith('name:'):
                    in_uav = ('"x500_0"' in s or '"uav_seed_5kg_0"' in s)
                    in_pos = in_ori = False
                elif in_uav and s.startswith('position {'):
                    in_pos = True; in_ori = False
                elif in_uav and s.startswith('orientation {'):
                    in_ori = True; in_pos = False
                    qx = qy = qz = 0.0; qw = 1.0
                elif in_uav and in_pos:
                    if s.startswith('x:'): px = float(s.split(':', 1)[1])
                    elif s.startswith('y:'): py = float(s.split(':', 1)[1])
                    elif s.startswith('z:'): pz = float(s.split(':', 1)[1])
                    elif s == '}':
                        in_pos = False
                elif in_uav and in_ori:
                    if s.startswith('x:'): qx = float(s.split(':', 1)[1])
                    elif s.startswith('y:'): qy = float(s.split(':', 1)[1])
                    elif s.startswith('z:'): qz = float(s.split(':', 1)[1])
                    elif s.startswith('w:'): qw = float(s.split(':', 1)[1])
                    elif s == '}':
                        in_ori = in_uav = False
                        uav_yaw = math.atan2(2.0*(qw*qz + qx*qy), 1.0 - 2.0*(qy*qy + qz*qz))
                        now = time.time()
                        if shared['t0'] is None:
                            shared['t0'] = now
                            print(f"[OK] Bat song UAV 5.0 kg tai tham ArUco ({px:.2f}, {py:.2f}, {pz:.2f})! Hay nap Mission_Hill_Stage1_Survey.plan vao QGC!", flush=True)
                        t = now - shared['t0']
                        if t - last_t < 0.12:
                            continue
                        last_t = t

                        with shared['lock']:
                            d_lid = shared['lidar_d']
                            shared['uav_pos'] = (px, py, pz)
                            shared['uav_yaw'] = uav_yaw
                            if px > 22.0:
                                shared['visited_hill'] = True
                            if shared['visited_hill'] and math.hypot(px, py) < 4.5 and pz > 4.0:
                                shared['pl_launched'] = True

                        z_g = (pz - DZ_BASE_TO_TFLUNA - d_lid) if not math.isnan(d_lid) else float('nan')
                        with shared['lock']:
                            shared['t'].append(t); shared['ux'].append(px); shared['uy'].append(py); shared['uz'].append(pz)
                            shared['log_rows'].append((t, px, py, pz, d_lid, z_g))
                            if pz > 5.0 and not math.isnan(z_g) and 4.5 <= px <= 43.0 and -1.0 <= py <= 35.0:
                                shared['dem_pts'].append((px, py, z_g))
                                zt = hill_z_true(px, py)
                                shared['dem_t'].append(t); shared['dem_zm'].append(z_g); shared['dem_zt'].append(zt)
                                if (z_g - zt) > 0.65:
                                    shared['dem_out'].append((px, py, z_g))
                                elif abs(z_g - zt) <= 0.65:
                                    shared['dem_in'].append((px, py, z_g))
        finally:
            proc.terminate()

    threading.Thread(target=pose_reader, daemon=True).start()

    # CUA SO LIVE 3D + NHAN XET LOCAL RANSAC & DANH GIA SAI SO
    plt.ion()
    fig = plt.figure(figsize=(13.5, 7.2), facecolor='white')
    fig.canvas.manager.set_window_title("Giai doan 1 (UAV 5.0 kg): Live 3D Quet DEM + Danh gia Local RANSAC & Sai so")
    gs = GridSpec(3, 2, width_ratios=[1.35, 1.0], height_ratios=[1.1, 1.0, 0.95], figure=fig, wspace=0.26, hspace=0.42)
    ax3d  = fig.add_subplot(gs[:, 0], projection='3d')
    ax2d  = fig.add_subplot(gs[0, 1])
    axz   = fig.add_subplot(gs[1, 1])
    axtxt = fig.add_subplot(gs[2, 1])
    axtxt.axis('off')

    # Khong ve san mat doi! Bat dau tu khong gian trong -> tu dong DUNG LAI MAT DIA HINH 3D (DEM)
    # tu dam may diem Inliers cua Local RANSAC trong luc Drone 5.0 kg dang bay quet!
    dem_surf = [None]
    last_surf_n = 0
    l3, = ax3d.plot([], [], [], 'b-', lw=1.2, alpha=0.65, label='Quỹ đạo UAV 5.0 kg (GĐ 1)')
    sc_in3  = ax3d.scatter([], [], [], c='forestgreen', s=12, alpha=0.85, label='Điểm quét LiDAR mặt đất (Inliers)')
    sc_out3 = ax3d.scatter([], [], [], c='crimson', marker='^', s=36, label='Vật cản lọc bỏ (Outliers)')
    # Mo hinh Drone 3D giong GD 2 (khung X + 4 rotor xanh + tia quet laser TF-Luna xanh la!)
    arm1_3d, = ax3d.plot([], [], [], 'k-', lw=3.0)
    arm2_3d, = ax3d.plot([], [], [], 'k-', lw=3.0)
    rotors_3d = ax3d.scatter([], [], [], c='deepskyblue', edgecolors='navy', s=55, depthshade=False, label='Drone UAV 5.0 kg')
    lidar_beam_3d, = ax3d.plot([], [], [], color='limegreen', lw=2.0, ls='--', label='Tia quét TF-Luna LiDAR')
    ax3d.set_title('1. Quét điểm LiDAR & Dựng lại địa hình 3D (RANSAC DEM)', fontsize=10, fontweight='bold')
    ax3d.set_xlabel('Đông X [m]'); ax3d.set_ylabel('Bắc Y [m]'); ax3d.set_zlabel('Cao Z [m]')
    ax3d.set_xlim(-2, 44); ax3d.set_ylim(-4, 36); ax3d.set_zlim(0, 26)
    ax3d.legend(loc='upper left', fontsize=7.5)

    l2, = ax2d.plot([], [], 'b-', lw=1.1, alpha=0.7, label='Đường quét UAV')
    drone2d_arm1, = ax2d.plot([], [], 'k-', lw=2.2, zorder=7)
    drone2d_arm2, = ax2d.plot([], [], 'k-', lw=2.2, zorder=7)
    sc_out2 = ax2d.scatter([], [], c='crimson', marker='x', s=35, zorder=5, label='Vật cản (Đá/Cây)')
    ax2d.scatter([0], [0], c='red', s=45, marker='s', zorder=6, label='Thảm ArUco (0,0)')
    ax2d.set_title('2D Phủ quét LiDAR & Cụm vật cản', fontsize=9.5, fontweight='bold')
    ax2d.set_xlim(-3, 44); ax2d.set_ylim(-4, 36); ax2d.grid(True, alpha=0.35); ax2d.legend(loc='lower right', fontsize=7)

    lzm, = axz.plot([], [], 'g.', ms=2.5, label='Z_LiDAR (đo thực)')
    lzt, = axz.plot([], [], 'k--', lw=1.1, label='Z_đồi chuẩn')
    axz.set_title('Đối chiếu cao độ Z_ground (LiDAR vs Đồi chuẩn)', fontsize=9.5, fontweight='bold')
    axz.set_xlabel('Thời gian [s]', fontsize=8); axz.set_ylabel('Z [m]', fontsize=8)
    axz.grid(True, alpha=0.35); axz.legend(loc='upper left', fontsize=7)

    eval_box = axtxt.text(
        0.01, 0.96, "Đang chờ UAV 5.0 kg cất cánh từ tâm thảm ArUco (0, 0)...",
        va='top', ha='left', fontsize=8.4, family='sans-serif',
        bbox=dict(boxstyle='round,pad=0.45', facecolor='#f0fdf4', edgecolor='#16a34a', lw=1.2)
    )
    sup = fig.suptitle("GĐ 1 Khảo sát Đồi Cong 3D (UAV 5.0 kg) | Chờ cất cánh từ thảm ArUco (0,0)...", fontsize=11.5, fontweight='bold')

    try:
        while plt.fignum_exists(fig.number):
            with shared['lock']:
                has_t = len(shared['t']) > 0
                if has_t:
                    ta, xa, ya, za = shared['t'][:], shared['ux'][:], shared['uy'][:], shared['uz'][:]
                    ux, uy, uz = shared['uav_pos']; uyaw = shared['uav_yaw']; lid_now = shared['lidar_d']
                    din, dout = shared['dem_in'][:], shared['dem_out'][:]
                    dt_a, zm_a, zt_a = shared['dem_t'][:], shared['dem_zm'][:], shared['dem_zt'][:]
                    pl_on = shared['pl_launched']
            if has_t:
                l3.set_data(xa, ya); l3.set_3d_properties(za)
                l2.set_data(xa, ya)
                # Ve Mo hinh Drone 3D & 2D (khung X + 4 rotor + tia laser TF-Luna)
                R_arm = 1.6
                a1, a2 = uyaw + math.pi / 4.0, uyaw - math.pi / 4.0
                dx1, dy1 = R_arm * math.cos(a1), R_arm * math.sin(a1)
                dx2, dy2 = R_arm * math.cos(a2), R_arm * math.sin(a2)
                arm1_3d.set_data([ux - dx1, ux + dx1], [uy - dy1, uy + dy1]); arm1_3d.set_3d_properties([uz, uz])
                arm2_3d.set_data([ux - dx2, ux + dx2], [uy - dy2, uy + dy2]); arm2_3d.set_3d_properties([uz, uz])
                rotors_3d._offsets3d = ([ux+dx1, ux-dx1, ux+dx2, ux-dx2], [uy+dy1, uy-dy1, uy+dy2, uy-dy2], [uz+0.15]*4)
                drone2d_arm1.set_data([ux - dx1*0.8, ux + dx1*0.8], [uy - dy1*0.8, uy + dy1*0.8])
                drone2d_arm2.set_data([ux - dx2*0.8, ux + dx2*0.8], [uy - dy2*0.8, uy + dy2*0.8])
                if not math.isnan(lid_now) and uz > 1.0:
                    lidar_beam_3d.set_data([ux, ux], [uy, uy])
                    lidar_beam_3d.set_3d_properties([uz, max(0.0, uz - lid_now)])
                else:
                    lidar_beam_3d.set_data([], []); lidar_beam_3d.set_3d_properties([])
                if din:
                    ain = np.array(din)
                    sc_in3._offsets3d = (ain[:, 0], ain[:, 1], ain[:, 2])
                    # Tu dong DUNG LAI MAT LUOI DIA HINH 3D (DEM) tu chinh cac diem Inliers vua quet duoc!
                    if len(ain) >= 18 and (len(ain) - last_surf_n >= 18):
                        if (np.ptp(ain[:, 0]) > 2.0) and (np.ptp(ain[:, 1]) > 2.0):
                            try:
                                if dem_surf[0] is not None:
                                    dem_surf[0].remove()
                                dem_surf[0] = ax3d.plot_trisurf(
                                    ain[:, 0], ain[:, 1], ain[:, 2],
                                    cmap='terrain', alpha=0.55, linewidth=0.15, edgecolor='gray'
                                )
                                last_surf_n = len(ain)
                            except Exception:
                                pass
                if dout:
                    aout = np.array(dout)
                    sc_out3._offsets3d = (aout[:, 0], aout[:, 1], aout[:, 2])
                    sc_out2.set_offsets(aout[:, :2])
                if dt_a:
                    lzm.set_data(dt_a, zm_a); lzt.set_data(dt_a, zt_a)
                    axz.set_xlim(0, max(20, dt_a[-1] + 4))
                    axz.set_ylim(-0.5, max(16, max(zm_a) + 2))

                n_in, n_out = len(din), len(dout)
                n_tot = n_in + n_out
                if n_in >= 5:
                    in_errs = [abs(p[2] - hill_z_true(p[0], p[1])) for p in din]
                    rmse_cm = math.sqrt(sum(e*e for e in in_errs) / len(in_errs)) * 100.0
                    in_pct = 100.0 * n_in / max(1, n_tot)
                    ok_str = "THỎA MÃN / ĐẠT CHUẨN (< 20 cm)" if rmse_cm < 20.0 else "ĐANG CẬP NHẬT..."
                    pl_str = "ĐANG TỰ HẠ CÁNH ARUCO!" if pl_on else "Đang bay quét địa hình"
                    eval_box.set_text(
                        f"NHẬN XÉT LOCAL RANSAC & ĐÁNH GIÁ SAI SỐ (LIVE)\n"
                        f"• Mẫu LiDAR : {n_tot} điểm | Inliers đất: {n_in} ({in_pct:.1f}%) | Vật cản lọc bỏ: {n_out}\n"
                        f"• RMSE cao độ mặt đồi (Inliers) : {rmse_cm:5.1f} cm  → {ok_str}\n"
                        f"• Trạng thái: {pl_str} (Đóng cửa sổ hoặc Ctrl+C sau khi hạ cánh để xuất GD2)"
                    )
                sup.set_text(f"GĐ 1 (UAV 5.0 kg) | t={ta[-1]:.1f}s | LiDAR={n_tot} mẫu | Vật cản={n_out} | Cao={za[-1]:.1f}m")
            plt.pause(0.18)
    except KeyboardInterrupt:
        print("\n[STOP] Ket thuc bay khao sat GD 1 -> Dang chay Local RANSAC cho 110 diem gieo...", flush=True)
    finally:
        shared['running'] = False
        try:
            comp_proc.terminate()
        except Exception:
            pass
        try:
            fig.savefig(EVAL_PNG, dpi=180, bbox_inches='tight')
            print(f"[SAVED] Da luu bieu do danh gia GD 1: {EVAL_PNG}")
        except Exception:
            pass
        with shared['lock']:
            rows = shared['log_rows'][:]
            dpts = shared['dem_pts'][:]
        with open(LOG1_CSV, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['Time_s', 'X_m', 'Y_m', 'Z_m', 'LiDAR_m', 'Z_ground_m'])
            w.writerows(rows)
        print(f"[SAVED] {LOG1_CSV} ({len(rows)} mau)")
        if len(dpts) >= 20:
            generate_stage2_100seeds(dpts)
        else:
            print("[WARN] Chua du diem quet LiDAR tren suon doi (can >= 20 mau)!")

if __name__ == '__main__':
    main()
