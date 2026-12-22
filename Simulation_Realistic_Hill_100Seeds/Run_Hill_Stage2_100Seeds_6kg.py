#!/usr/bin/env python3
"""
GIAI DOAN 2 - DIA HINH DOI CONG TU NHIEN 3D (UAV 6.0 KG - GIEO 102 HAT):
  - Doc bang muc tieu 110 diem tu Local RANSAC (hill_100seeds_targets.csv)
  - Tu dong chay Companion Node (cau noi TF-Luna -> QGC DISTANCE_SENSOR + Tu ha canh ArUco)
  - Hien thi MO HINH DRONE 3D THAT (khung X + 4 canh quat + nong do xoay vuong goc 90 deg!) bay tren bieu do Live 3D!
  - MO PHONG BAN HAT & DO AN SAU VAO DAT (Mo hinh co hoc dat Poncelet):
      * Ve tia ban hat tu nong do cam vuong goc xuong mat doi 3D + sinh vien hat giong vang cam tren mat doi trong Gazebo!
      * Tinh toan van toc cham dat V_impact (co can khi dong) & do an sau vao dat d_pen (cm)
        so sanh giua CO XOAY NONG (alpha_i = beta_i) vs KHONG XOAY NONG (alpha = 0)!
      * Luu log hill_stage2_100seeds_log.csv & hill_stage2_shots_penetration.csv cho MATLAB!
"""
import argparse, csv, math, os, subprocess, sys, threading, time
import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
matplotlib.projections.register_projection(Axes3D)

BASE_DIR = "/mnt/f/Dự án Drone bắn hạt giống/Simulation_Realistic_Hill_100Seeds"
TGT_CSV  = os.path.join(BASE_DIR, "hill_100seeds_targets.csv")
LOG2_CSV = os.path.join(BASE_DIR, "hill_stage2_100seeds_log.csv")
SHOT_CSV = os.path.join(BASE_DIR, "hill_stage2_shots_penetration.csv")
COMPANION_SCRIPT = os.path.join(BASE_DIR, "Run_Hill_MAVLink_Companion.py")
WP_TOL_TIGHT = 0.18    # Tang 1: ban ngay khi vao sat tam <= 18 cm & hover on dinh
WP_TOL_FALLBACK = 0.38 # Tang 2: chong sot hat 100% tai diem gan tam nhat (phu hop ca NAV_ACC_RAD 0.15->0.30m)

# Thong so vat ly VIEN NANG HAT GIONG DAU NHON (Phuong an A: D=10mm, dai 24mm, m=3.0g, rho~1.85 g/cm^3)
V0_MUZZLE = 38.8       # Van toc dau nong 2 banh da (m/s)
M_SEED    = 0.003      # Khoi luong vien nang hat boc dat set sinh hoc (3.0 g)
D_SEED    = 0.010      # Duong kinh vien nang (10 mm - khop khe 2 banh da CAD SolidWorks)
A_SEED    = math.pi * (D_SEED ** 2) / 4.0
RHO_AIR   = 1.225      # Mat do khong khi (kg/m^3)
CD_AIR    = 0.28       # He so can khi dong vien nang dau nhon
RHO_SOIL  = 1550.0     # Mat do dat doi rung (kg/m^3)
CS_SOIL   = 0.55       # He so can xuyen dat mui nhon (Poncelet)
RS_SOIL   = 650000.0   # Suc khang xuyen dat doi rung am (0.65 MPa)

# Hieu chuan hinh hoc Lever-arm theo CAD SolidWorks / Gazebo (switch_stage.sh):
DZ_BASE_TO_TFLUNA = 0.0500   # Cam bien TF-Luna nam duoi base_link 5.0 cm (Z = -0.050 m)
DZ_BASE_TO_SERVO  = 0.1206   # Truc xoay Servo nam duoi base_link 12.06 cm (Z = -0.1206 m)
L_NOZZLE_TIP      = 0.1194   # Chieu dai tu truc xoay Servo toi dau mieng nong (tong 24.0 cm khi alpha=0)

def nozzle_lever_arm(alpha_deg: float):
    """Tra ve (dx_nozzle, dz_base_to_nozzle, dz_tfluna_to_nozzle) theo goc xoay nong alpha_deg."""
    a = math.radians(alpha_deg)
    dx_noz = L_NOZZLE_TIP * math.sin(a)
    dz_base_noz = DZ_BASE_TO_SERVO + L_NOZZLE_TIP * math.cos(a)
    dz_tfluna_noz = dz_base_noz - DZ_BASE_TO_TFLUNA
    return dx_noz, dz_base_noz, dz_tfluna_noz

state = {
    'lock': threading.Lock(), 'running': True, 't0': None,
    't': [], 'x': [], 'y': [], 'z': [], 'agl': [], 'alpha_hist': [], 'shot_hist': [],
    'fired_xy': [], 'impact_3d': [], 'last_beam': None, 'shot_records': [],
    'uav_pos': (0.0, 0.0, 0.2), 'uav_yaw': 0.0,
    'servo_deg': 0.0, 'shot_cnt': 0, 'blocked_cnt': 0, 'last_depth_cm': 0.0,
    'lidar_d': float('nan')
}

def hill_z_scalar(x: float, y: float) -> float:
    if x <= 4.0:
        return 0.0
    dx = x - 4.0
    blend = min(1.0, dx / 8.0)
    return max(0.0, 0.0052 * (dx ** 2) + 0.10 * dx + 1.4 * math.sin((y - 4.0) / 7.0) * blend)

def hill_z_grid(X, Y):
    dx = np.maximum(0.0, X - 4.0)
    blend = np.minimum(1.0, dx / 8.0)
    Z = 0.0052 * (dx ** 2) + 0.10 * dx + 1.4 * np.sin((Y - 4.0) / 7.0) * blend
    return np.where(X <= 4.0, 0.0, np.maximum(0.0, Z))

def compute_soil_penetration(agl_m: float, beta_deg: float, alpha_deg: float = None):
    """
    Mo hinh vat ly bay trong khong khi + xuyen dat Poncelet (CO BU LEVER-ARM TF-LUNA -> MIENG NONG):
      - H_nozzle = AGL_tfluna - dz_tfluna_to_nozzle (khoang cach thuc tu MIENG NONG den mat dat)
      - Tinh van toc cham dat V_impact sau quang duong bay L = H_nozzle / cos(beta)
      - Tinh do an sau d_pen (cm) khi CO XOAY NONG (goc cham 90 deg -> Vn = V_impact)
      - So sanh voi KHONG XOAY NONG (goc lech beta -> Vn = V_impact * cos(beta), de nay bat khi beta > 20 deg!)
    """
    beta_rad = math.radians(beta_deg)
    ang_used = beta_deg if alpha_deg is None else alpha_deg
    _, _, dz_tfluna_noz = nozzle_lever_arm(ang_used)
    h_eff = (agl_m - dz_tfluna_noz) if (not math.isnan(agl_m) and 2.0 < agl_m < 15.0) else 7.0
    h_eff = max(1.5, h_eff)
    L_flight = h_eff / max(0.75, math.cos(beta_rad))
    k_drag = (RHO_AIR * CD_AIR * A_SEED) / (2.0 * M_SEED)
    v_imp = V0_MUZZLE * math.exp(-k_drag * L_flight) + 0.25 * 9.81 * (L_flight / V0_MUZZLE)

    # Co xoay nong alpha_i = beta_i -> hat cam vuong goc 90 deg vao dat (sai so < 1.5 deg)
    vn_servo = v_imp * math.cos(math.radians(1.0))
    coef_p = M_SEED / (CS_SOIL * RHO_SOIL * A_SEED)
    depth_servo_cm = coef_p * math.log(1.0 + (CS_SOIL * RHO_SOIL * (vn_servo ** 2)) / (2.0 * RS_SOIL)) * 100.0

    # Khong xoay nong (alpha = 0) -> thanh phan phap tuyen bi giam theo cos(beta) + ton hao truot tiep tuyen
    vn_noservo = v_imp * math.cos(beta_rad)
    slip_loss = max(0.45, 1.0 - 0.65 * (math.sin(beta_rad) ** 2))
    depth_noservo_cm = coef_p * math.log(1.0 + (CS_SOIL * RHO_SOIL * (vn_noservo ** 2)) / (2.0 * RS_SOIL)) * 100.0 * slip_loss

    return v_imp, depth_servo_cm, depth_noservo_cm

def spawn_seed_in_gazebo(shot_id: int, ix: float, iy: float, iz: float, beta_deg: float = 0.0, depth_cm: float = 3.0):
    """Spawn vien nang hat giong DUNG KICH THUOC THAT (D=10mm, dai 24mm) cam lun xuong dat theo do sau Poncelet,
    kem 1 vong mieng ho dat nho (r=3.5cm, mong 3mm) tren mat doi de quan sat vi tri cam."""
    depth_m = max(0.01, depth_cm / 100.0)
    z_seed = iz - depth_m + 0.012
    pitch_rad = math.radians(beta_deg)
    sdf = (
        f"<sdf version='1.9'><model name='seed_{shot_id}'><static>true</static>"
        f"<pose>{ix:.3f} {iy:.3f} {iz:.3f} 0 0 0</pose>"
        f"<link name='l'>"
        f"<visual name='seed_body'><pose>0 0 {z_seed - iz:.4f} 0 {pitch_rad:.4f} 0</pose>"
        f"<geometry><cylinder><radius>0.005</radius><length>0.024</length></cylinder></geometry>"
        f"<material><ambient>0.95 0.55 0.05 1</ambient><diffuse>1.0 0.65 0.05 1</diffuse></material></visual>"
        f"<visual name='impact_hole'><pose>0 0 0.002 0 {pitch_rad:.4f} 0</pose>"
        f"<geometry><cylinder><radius>0.035</radius><length>0.003</length></cylinder></geometry>"
        f"<material><ambient>0.32 0.20 0.08 1</ambient><diffuse>0.42 0.26 0.10 1</diffuse></material></visual>"
        f"</link></model></sdf>"
    )
    req = f'sdf: "{sdf}"'
    subprocess.Popen(
        ["gz", "service", "-s", "/world/realistic_hill/create", "--reqtype", "gz.msgs.EntityFactory",
         "--reptype", "gz.msgs.Boolean", "--timeout", "300", "--req", req],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )

def lidar_thread():
    p = subprocess.Popen(
        ["gz", "topic", "-e", "-t", "/tfluna/scan"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
    )
    try:
        for line in p.stdout:
            if not state['running']:
                break
            s = line.strip()
            if s.startswith('ranges:'):
                try:
                    val = float(s.split(':', 1)[1])
                    if 0.15 < val < 24.8:
                        with state['lock']:
                            state['lidar_d'] = val
                except ValueError:
                    pass
    finally:
        p.terminate()

def set_flywheels_vel(vel: float):
    """Bat/tat 2 dong co banh da quay nguoc chieu (+vel / -vel) CHI khi ban hat!"""
    for jname, v in (("flywheel_1_joint", vel), ("flywheel_2_joint", -vel)):
        subprocess.Popen(
            ["gz", "topic", "-t", f"/model/x500_0/joint/{jname}/cmd_vel",
             "-m", "gz.msgs.Double", "-p", f"data: {v:.2f}"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )

def send_servo_and_recoil(alpha_deg: float, uav_yaw_rad: float):
    beta_rad = math.radians(alpha_deg)
    sign_dir = 1.0 if math.cos(uav_yaw_rad) >= 0.0 else -1.0
    servo_cmd_rad = -sign_dir * beta_rad
    subprocess.Popen(
        ["gz", "topic", "-t", "/model/x500_0/joint/servo_joint/0/cmd_pos",
         "-m", "gz.msgs.Double", "-p", f"data: {servo_cmd_rad:.4f}"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    # 1. Khoi dong 2 dong co banh da quay nguoc chieu (+35 / -35 rad/s)
    set_flywheels_vel(35.0)
    def apply_recoil_and_stop():
        time.sleep(0.45)
        fx = -11.6 * math.sin(beta_rad)
        fz =  11.6 * math.cos(beta_rad)
        req = f'entity: {{name: "x500_0::base_link", type: LINK}}, wrench: {{force: {{x: {fx:.2f}, y: 0.0, z: {fz:.2f}}}}}'
        subprocess.Popen(
            ["gz", "service", "-s", "/world/realistic_hill/wrench", "--reqtype", "gz.msgs.EntityWrench",
             "--reptype", "gz.msgs.Boolean", "--timeout", "300", "--req", req],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        # 2. Sau khi phong hat xong -> tat 2 dong co banh da ve 0 rad/s (tiet kiem pin 3S nhu thuc te!)
        time.sleep(0.45)
        set_flywheels_vel(0.0)
    threading.Thread(target=apply_recoil_and_stop, daemon=True).start()

def main():
    parser = argparse.ArgumentParser(description="Giai doan 2: UAV 6.0 kg gieo 102 hat tren doi cong 3D")
    parser.add_argument("--case", default="default", help="Ten kich ban de luu log rieng (vd: KB3_opt, KB4_noservo, wind35)")
    parser.add_argument("--compensate", action="store_true", help="Bat bu toa do don ban phap tuyen X_uav = X_t - 7*sin(beta)")
    parser.add_argument("--no-servo", action="store_true", help="Khoa cung nong alpha = 0 deg (ban thang dung khong xoay)")
    parser.add_argument("--wind", type=float, default=0.0, help="Toc do gio ngang that trong Gazebo [m/s] (vd: 3.5)")
    args = parser.parse_args()

    if not os.path.exists(TGT_CSV):
        print(f"[LOI] Chua co {TGT_CSV}! Hay chay Giai doan 1 (Run_Hill_Stage1_LocalRANSAC.py) truoc.")
        sys.exit(1)

    wps = []
    with open(TGT_CSV, 'r', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            xt, yt, zt = float(row['X_m']), float(row['Y_m']), float(row['Z_ground_m'])
            beta = float(row['Beta_deg'])
            allow = int(float(row['Allow_Shoot']))
            if args.compensate and (not args.no_servo) and allow == 1:
                dx_n, dz_bn, _ = nozzle_lever_arm(beta)
                xh = max(4.5, xt - 7.0 * math.sin(math.radians(beta)) - dx_n)
                zh = max(7.0 + dz_bn, zt + 7.0 * math.cos(math.radians(beta)) + dz_bn)
            else:
                xh = xt
                zh = float(row['Z_UAV_m'])
            wps.append({
                'id': int(float(row['ID'])), 'x_tgt': xt, 'y_tgt': yt, 'x': xh, 'y': yt,
                'z': zh, 'beta': beta,
                'alpha': 0.0 if args.no_servo else float(row['Alpha_Servo_deg']),
                'allow': allow, 'done': False, 'min_d': 999.0
            })
    total_valid = sum(w['allow'] for w in wps)
    mode_tag = "KHONG XOAY (alpha=0)" if args.no_servo else ("CO XOAY + BU TOA DO" if args.compensate else "CO XOAY (chua bu)")
    print(f"[GD 2 - {args.case} | {mode_tag}] Da nap {len(wps)} diem ({total_valid} hat hop le)!", flush=True)
    comp_proc = subprocess.Popen(["python3", COMPANION_SCRIPT])
    threading.Thread(target=lidar_thread, daemon=True).start()

    if args.wind > 0.05:
        def wind_gust_thread():
            """Tac dong luc gio ngang thuc te (mean + gio giat Dryden) len than UAV 6.0 kg trong Gazebo."""
            cd_uav, area_uav = 1.15, 0.16  # Dien tich can ngang than + pin 6S + cum ban
            t_w = 0.0
            print(f"[WIND GAZEBO] Da bat gio ngang {args.wind:.1f} m/s (+ gio giat +-1.0 m/s) len than UAV 6.0 kg!", flush=True)
            while state['running']:
                with state['lock']:
                    pz_now = state['uav_pos'][2]
                if pz_now > 1.5:
                    # Mo hinh gio giat (mean + song Dryden da tan)
                    v_gust = args.wind + 0.65 * math.sin(0.7 * t_w) + 0.35 * math.cos(1.9 * t_w)
                    fy = 0.5 * RHO_AIR * cd_uav * area_uav * (v_gust ** 2)
                    fx = 0.25 * fy * math.sin(0.45 * t_w)
                    req = f'entity: {{name: "x500_0::base_link", type: LINK}}, wrench: {{force: {{x: {fx:.3f}, y: {fy:.3f}, z: 0.0}}}}'
                    subprocess.Popen(
                        ["gz", "service", "-s", "/world/realistic_hill/wrench", "--reqtype", "gz.msgs.EntityWrench",
                         "--reptype", "gz.msgs.Boolean", "--timeout", "200", "--req", req],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                    )
                time.sleep(0.25)
                t_w += 0.25
        threading.Thread(target=wind_gust_thread, daemon=True).start()

    def reader():
        proc = subprocess.Popen(
            ["gz", "topic", "-e", "-t", "/world/realistic_hill/dynamic_pose/info"],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
        )
        in_uav = in_pos = in_ori = False
        px = py = pz = 0.0
        qx = qy = qz = 0.0
        qw = 1.0
        uav_yaw = 0.0
        prev_p = None
        last_t = -1.0
        try:
            for line in proc.stdout:
                if not state['running']:
                    break
                s = line.strip()
                if s.startswith('name:'):
                    in_uav = ('"x500_0"' in s or '"uav_seed_6kg_0"' in s)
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
                        if state['t0'] is None:
                            state['t0'] = now
                            print(f"[OK] Bat song UAV 6.0 kg tai ({px:.2f}, {py:.2f}, {pz:.2f})! Hay nap Mission_Hill_Stage2_100Seeds.plan vao QGC!", flush=True)
                        t = now - state['t0']
                        if t - last_t < 0.14:
                            continue
                        dt = max(0.05, t - last_t)
                        speed = 0.0 if prev_p is None else math.hypot(px - prev_p[0], py - prev_p[1]) / dt
                        prev_p = (px, py, pz)
                        last_t = t

                        with state['lock']:
                            agl_now = state['lidar_d']
                            state['uav_pos'] = (px, py, pz)
                            state['uav_yaw'] = uav_yaw

                        for wp in wps:
                            if not wp['done'] and pz > 3.0:
                                d = math.hypot(px - wp['x'], py - wp['y'])
                                if d < wp['min_d']:
                                    wp['min_d'] = d
                                # Tang 1: vao sat tam <= 16cm & cham (<0.5m/s)
                                tier1 = (wp['allow'] == 1 and d <= WP_TOL_TIGHT and speed < 0.50)
                                # Tang 2: da di vao <= 28cm va bat dau roi xa diem gan tam nhat -> ban ngay chong sot hat!
                                tier2 = (wp['allow'] == 1 and wp['min_d'] <= WP_TOL_FALLBACK and d > wp['min_d'] + 0.02)
                                blk_hit = (wp['allow'] == 0 and d <= 1.2)
                                if tier1 or tier2 or blk_hit:
                                    wp['done'] = True
                                    if wp['allow'] == 1:
                                        send_servo_and_recoil(wp['alpha'], uav_yaw)
                                        # Tinh diem cham dat cua vien hat TU DUNG MIENG NONG (co bu Lever-arm + gio ngang)
                                        brad = math.radians(wp['alpha'])
                                        dx_n, dz_bn, _ = nozzle_lever_arm(0.0 if args.no_servo else wp['alpha'])
                                        x_noz = px + (0.0 if args.no_servo else dx_n)
                                        z_noz = pz - dz_bn
                                        h_drop = max(2.0, z_noz - hill_z_scalar(wp['x_tgt'], wp['y_tgt']))
                                        ix = x_noz + (0.0 if args.no_servo else h_drop * math.tan(brad))
                                        # Lech ngang do gio tren quang duong roi 7m (tu ket qua RK4: ~0.0028 m per m/s)
                                        iy = py + (0.0028 * args.wind if args.wind > 0.0 else 0.0)
                                        iz = hill_z_scalar(ix, iy)
                                        seed_err_xy = math.hypot(ix - wp['x_tgt'], iy - wp['y_tgt'])
                                        v_imp, d_srv, d_nosrv = compute_soil_penetration(agl_now, wp['beta'], 0.0 if args.no_servo else wp['alpha'])
                                        d_actual = d_nosrv if args.no_servo else d_srv
                                        with state['lock']:
                                            state['servo_deg'] = wp['alpha']
                                            state['shot_cnt'] += 1
                                            state['last_depth_cm'] = d_actual
                                            state['fired_xy'].append((ix, iy))
                                            state['impact_3d'].append((ix, iy, iz))
                                            state['last_beam'] = ((x_noz, py, z_noz), (ix, iy, iz), now)
                                            sc = state['shot_cnt']
                                            state['shot_records'].append({
                                                'Shot_ID': sc, 'WP_ID': wp['id'], 'Time_s': round(t, 2),
                                                'X_target_m': wp['x_tgt'], 'Y_target_m': wp['y_tgt'],
                                                'X_impact_m': round(ix, 2), 'Y_impact_m': round(iy, 2), 'Z_impact_m': round(iz, 2),
                                                'Seed_Err_XY_m': round(seed_err_xy, 3),
                                                'Beta_deg': wp['beta'], 'Alpha_Used_deg': wp['alpha'],
                                                'AGL_m': round(agl_now if not math.isnan(agl_now) else 7.0, 2),
                                                'V_impact_ms': round(v_imp, 2),
                                                'Depth_Actual_cm': round(d_actual, 2),
                                                'Depth_WithServo_cm': round(d_srv, 2),
                                                'Depth_NoServo_cm': round(d_nosrv, 2),
                                                'Optimal_2to35cm': 1 if (2.0 <= d_actual <= 3.5) else 0
                                            })
                                        spawn_seed_in_gazebo(sc, ix, iy, iz, wp['beta'], d_actual)
                                        print(f"[t={t:5.1f}s] Hat #{sc:3d}/{total_valid} | alpha={wp['alpha']:4.1f} deg | Lech hat={seed_err_xy*100:4.1f}cm | AN SAU: {d_actual:.2f} cm!", flush=True)
                                    else:
                                        with state['lock']:
                                            state['blocked_cnt'] += 1
                                        print(f"[t={t:5.1f}s] WP {wp['id']:3d} | VUNG CAM VAT CAN (Local RANSAC) -> KHOA BAN!", flush=True)

                        with state['lock']:
                            state['t'].append(t); state['x'].append(px); state['y'].append(py); state['z'].append(pz)
                            state['agl'].append(state['lidar_d'])
                            state['alpha_hist'].append(state['servo_deg']); state['shot_hist'].append(state['shot_cnt'])
        finally:
            proc.terminate()

    threading.Thread(target=reader, daemon=True).start()

    # Live 3D Plotter voi MO HINH DRONE 3D THAT + TIA BAN HAT + VIEN HAT CAM TREN DOI
    plt.ion()
    fig = plt.figure(figsize=(13.5, 7.0), facecolor='white')
    fig.canvas.manager.set_window_title("Giai doan 2: Mo Hinh Drone 3D Ban 102 Hat An Sau Vao Dat Tren Doi Cong 3D")
    gs = GridSpec(2, 2, width_ratios=[1.4, 1.0], figure=fig, wspace=0.26, hspace=0.36)
    ax3d = fig.add_subplot(gs[:, 0], projection='3d')
    ax2d = fig.add_subplot(gs[0, 1])
    axal = fig.add_subplot(gs[1, 1])

    Xg, Yg = np.meshgrid(np.linspace(4, 44, 24), np.linspace(-1, 35, 20))
    Zg = hill_z_grid(Xg, Yg)
    ax3d.plot_surface(Xg, Yg, Zg, cmap='YlGn', alpha=0.38, linewidth=0)

    ok_w = [w for w in wps if w['allow'] == 1]
    ng_w = [w for w in wps if w['allow'] == 0]
    ax3d.scatter([w['x'] for w in ok_w], [w['y'] for w in ok_w], [hill_z_scalar(w['x'], w['y']) + 0.15 for w in ok_w],
                 c='limegreen', s=10, alpha=0.45, label=f'Vị trí hover UAV ({len(ok_w)})')
    if ng_w:
        ax3d.scatter([w['x'] for w in ng_w], [w['y'] for w in ng_w], [hill_z_scalar(w['x'], w['y']) + 0.4 for w in ng_w],
                     c='crimson', marker='x', s=50, linewidths=2.0, label=f'Vật cản khóa bắn ({len(ng_w)})')
    l3, = ax3d.plot([], [], [], 'b-', lw=1.1, alpha=0.55, label='Quỹ đạo bay UAV 6.0 kg')
    sc_seeds3 = ax3d.scatter([], [], [], c='darkorange', edgecolors='saddlebrown', s=26, label='Điểm rơi thực hạt (+ΔX=H·tanβ)')
    # Mo hinh Drone 3D (2 canh chu X + 4 rotor + nong ban do + tia dan ban hat!)
    arm1_3d, = ax3d.plot([], [], [], 'k-', lw=3.0)
    arm2_3d, = ax3d.plot([], [], [], 'k-', lw=3.0)
    rotors_3d = ax3d.scatter([], [], [], c='deepskyblue', edgecolors='navy', s=55, depthshade=False, label='Drone UAV 6.0 kg')
    barrel_3d, = ax3d.plot([], [], [], 'r-', lw=3.2, label='Nòng bắn vuông góc 90°')
    beam_3d,   = ax3d.plot([], [], [], color='gold', lw=2.2, ls='--')

    ax3d.set_xlabel('Đông X [m]'); ax3d.set_ylabel('Bắc Y [m]'); ax3d.set_zlabel('Cao Z [m]')
    ax3d.set_xlim(-2, 44); ax3d.set_ylim(-4, 36); ax3d.set_zlim(0, 26)
    ax3d.legend(loc='upper left', fontsize=7.5)

    ax2d.scatter([w['x'] for w in ok_w], [w['y'] for w in ok_w], c='lightgreen', edgecolors='forestgreen', s=18, label='Hover UAV (lưới 3×3m)')
    if ng_w:
        ax2d.scatter([w['x'] for w in ng_w], [w['y'] for w in ng_w], c='crimson', marker='x', s=38, label='Cấm bắn')
    fired_sc = ax2d.scatter([], [], c='darkorange', edgecolors='black', s=26, zorder=5, label='Điểm rơi thực hạt (+ΔX)')
    l2, = ax2d.plot([], [], 'b-', lw=1.0, alpha=0.55)
    drone2d_arm1, = ax2d.plot([], [], 'k-', lw=2.2, zorder=7)
    drone2d_arm2, = ax2d.plot([], [], 'k-', lw=2.2, zorder=7)
    ax2d.set_title('Bản đồ 2D Drone & Hạt giống đã cắm đất', fontsize=9.5, fontweight='bold')
    ax2d.grid(True, alpha=0.35); ax2d.set_aspect('equal', 'box'); ax2d.legend(loc='lower right', fontsize=7)

    la, = axal.plot([], [], 'darkorange', lw=1.6, label='Góc Servo α_i [°]')
    lz, = axal.plot([], [], 'b-', lw=1.2, alpha=0.75, label='Alt(Rel) [m]')
    lagl, = axal.plot([], [], 'g--', lw=1.4, label='AGL TF-Luna [m]')
    axal.set_title('Biến thiên góc nòng α_i, Alt(Rel) & AGL TF-Luna', fontsize=9.5, fontweight='bold')
    axal.set_xlabel('Thời gian [s]'); axal.set_ylabel('Độ [°] / Cao [m]')
    axal.grid(True, alpha=0.35); axal.legend(loc='upper left', fontsize=7.5)

    sup = fig.suptitle("GĐ 2 Đồi Cong 3D (UAV 6.0 kg) | Đang chờ cất cánh...", fontsize=11, fontweight='bold')
    try:
        while plt.fignum_exists(fig.number):
            now = time.time()
            with state['lock']:
                if state['t']:
                    ta = state['t'][:]; xa = state['x'][:]; ya = state['y'][:]; za = state['z'][:]
                    agla = state['agl'][:]; aa = state['alpha_hist'][:]
                    fxy = state['fired_xy'][:]; imp3 = state['impact_3d'][:]
                    ux, uy, uz = state['uav_pos']; uyaw = state['uav_yaw']
                    srv, scnt, dep = state['servo_deg'], state['shot_cnt'], state['last_depth_cm']
                    lbeam = state['last_beam']; lid_now = state['lidar_d']
                else:
                    ta = None
            if ta:
                l3.set_data(xa, ya); l3.set_3d_properties(za)
                l2.set_data(xa, ya)

                # Ve Mo hinh Drone 3D (khung X kich thuoc phong dai 1.6m de nhin ro tren toan canh doi 40m!)
                R_arm = 1.6
                a1 = uyaw + math.pi / 4.0
                a2 = uyaw - math.pi / 4.0
                dx1, dy1 = R_arm * math.cos(a1), R_arm * math.sin(a1)
                dx2, dy2 = R_arm * math.cos(a2), R_arm * math.sin(a2)
                arm1_3d.set_data([ux - dx1, ux + dx1], [uy - dy1, uy + dy1]); arm1_3d.set_3d_properties([uz, uz])
                arm2_3d.set_data([ux - dx2, ux + dx2], [uy - dy2, uy + dy2]); arm2_3d.set_3d_properties([uz, uz])
                rx_4 = [ux + dx1, ux - dx1, ux + dx2, ux - dx2]
                ry_4 = [uy + dy1, uy - dy1, uy + dy2, uy - dy2]
                rz_4 = [uz + 0.15] * 4
                rotors_3d._offsets3d = (rx_4, ry_4, rz_4)
                # Nong ban do duoi bung Drone nghieng vuong goc 90 deg vao suon doi (+X)
                brad = math.radians(srv)
                L_bar = 1.8
                barrel_3d.set_data([ux, ux + L_bar * math.sin(brad)], [uy, uy])
                barrel_3d.set_3d_properties([uz, uz - L_bar * math.cos(brad)])
                # Drone 2D chu X
                drone2d_arm1.set_data([ux - dx1*0.8, ux + dx1*0.8], [uy - dy1*0.8, uy + dy1*0.8])
                drone2d_arm2.set_data([ux - dx2*0.8, ux + dx2*0.8], [uy - dy2*0.8, uy + dy2*0.8])

                # Hien thi tia ban hat vang trong 1.2s sau moi phat ban
                if lbeam and (now - lbeam[2] < 1.2):
                    p0, p1, _ = lbeam
                    beam_3d.set_data([p0[0], p1[0]], [p0[1], p1[1]])
                    beam_3d.set_3d_properties([p0[2], p1[2]])
                else:
                    beam_3d.set_data([], []); beam_3d.set_3d_properties([])

                if imp3:
                    a3 = np.array(imp3)
                    sc_seeds3._offsets3d = (a3[:, 0], a3[:, 1], a3[:, 2] + 0.25)
                if fxy:
                    fired_sc.set_offsets(np.array(fxy))

                la.set_data(ta, aa); lz.set_data(ta, za); lagl.set_data(ta, agla)
                axal.set_xlim(0, max(30, ta[-1] + 5))
                axal.set_ylim(0, max(28, max(za) + 3, max(aa) + 3))
                agl_s = f"{lid_now:.1f}m" if not math.isnan(lid_now) else "---"
                sup.set_text(
                    f"GĐ 2 (UAV 6.0 kg) | t={ta[-1]:.1f}s | Đã bắn: {scnt}/{total_valid} hạt | "
                    f"AGL={agl_s} | Servo α={srv:.1f}° | Ăn sâu đất: {dep:.2f} cm"
                )
            plt.pause(0.16)
    except KeyboardInterrupt:
        pass
    finally:
        state['running'] = False
        try:
            comp_proc.terminate()
        except Exception:
            pass
        with state['lock']:
            rows = list(zip(state['t'], state['x'], state['y'], state['z'], state['agl'], state['alpha_hist'], state['shot_hist']))
            srecs = state['shot_records'][:]
        if rows:
            out_logs = [os.path.join(BASE_DIR, f"log_{args.case}.csv")] if (args.case != "default" and args.wind > 0.05) else (
                [LOG2_CSV, os.path.join(BASE_DIR, f"log_{args.case}.csv")] if args.case != "default" else [LOG2_CSV]
            )
            for out_p in out_logs:
                with open(out_p, 'w', newline='', encoding='utf-8') as f:
                    w = csv.writer(f)
                    w.writerow(['Time_s', 'X_m', 'Y_m', 'Z_m', 'AGL_LiDAR_m', 'Servo_Alpha_deg', 'Shot_Count'])
                    w.writerows(rows)
            print(f"[SAVED] Da luu log ({args.case}) | Tong da ban: {state['shot_cnt']}/{total_valid} hat!")
        if srecs:
            out_shots = [os.path.join(BASE_DIR, f"shots_{args.case}.csv")] if (args.case != "default" and args.wind > 0.05) else (
                [SHOT_CSV, os.path.join(BASE_DIR, f"shots_{args.case}.csv")] if args.case != "default" else [SHOT_CSV]
            )
            for out_s in out_shots:
                with open(out_s, 'w', newline='', encoding='utf-8') as f:
                    w = csv.DictWriter(f, fieldnames=list(srecs[0].keys()))
                    w.writeheader(); w.writerows(srecs)
            avg_act = sum(r['Depth_Actual_cm'] for r in srecs) / len(srecs)
            avg_err = sum(r['Seed_Err_XY_m'] for r in srecs) / len(srecs) * 100.0
            ok_pct  = 100.0 * sum(r['Optimal_2to35cm'] for r in srecs) / len(srecs)
            print(f"[SAVED] Da luu shots ({args.case}) | Do sau TB={avg_act:.2f} cm (Dat 2-3.5cm: {ok_pct:.1f}%) | Sai so diem roi hat TB={avg_err:.1f} cm!")

if __name__ == '__main__':
    main()
