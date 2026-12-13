#!/usr/bin/env python3
"""
FAST LIVE 3D UAV PLOTTER + AUTO SERVO CONTROLLER (GAZEBO + QGC + MATLAB)
Chay dong thoi cung luc voi Gazebo Sim & QGroundControl:
  - Ve LIVE 3 bieu do (3D View + 2D XY View + Sai so theo thoi gian) noi ngay tren Gazebo!
  - Tu dong xoay khop Servo nong do shooter_link (alpha_i = beta_i) tai moi diem gieo!
  - Luu san gazebo_real_flight_log.csv (da chuan hoa he toa do trung khit 100%) cho MATLAB!
"""
import csv, math, os, subprocess, sys, threading, time
import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
matplotlib.projections.register_projection(Axes3D)

BASE_DIR = "/mnt/f/Dự án Drone bắn hạt giống/Simulation_PX4_Gazebo_MATLAB"
WP_CSV   = os.path.join(BASE_DIR, "mission_waypoints.csv")
LOG_CSV  = os.path.join(BASE_DIR, "gazebo_real_flight_log.csv")
RES_CSV  = os.path.join(BASE_DIR, "gazebo_wp_results.csv")
WP_TOL_M = 2.0

# Shared real-time state
state = {
    'lock': threading.Lock(),
    'running': True,
    'origin': None,
    't0': None,
    't': [], 'x': [], 'y': [], 'z': [],
    'e_east': [], 'e_north': [], 'e_alt': [], 'e_tot': [],
    'cur_servo_deg': 0.0,
    'active_wp': 0,
    'visited_cnt': 0
}

def send_servo_rad(rad_val: float):
    for topic in [
        "/model/x500_0/joint/servo_joint/0/cmd_pos",
        "/model/x500_0/joint/seed_barrel_joint/0/cmd_pos"
    ]:
        subprocess.Popen(
            ["gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {rad_val:.4f}"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )

def load_waypoints():
    if not os.path.exists(WP_CSV):
        print(f"[LOI] Khong tim thay {WP_CSV}! Hay chay Stage1_Survey_And_MissionGen.m trong MATLAB truoc.")
        sys.exit(1)
    wps = []
    with open(WP_CSV, 'r', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            wps.append({
                'id': int(float(row['ID'])),
                'x': float(row['X_m']),
                'y': float(row['Y_m']),
                'z': float(row['Z_UAV_m']),
                'beta': float(row['Beta_deg']),
                'alpha': float(row['Alpha_Servo_deg']),
                'allow': int(float(row['Allow_Shoot'])),
                'visited': False,
                'err_m': float('nan'),
                'alpha_sent': 0.0
            })
    return wps

def nearest_path_error(xr, yr, zr, ref_pts):
    # Khoang cach tu vi tri UAV hien tai toi doan quy dao tham chieu gan nhat
    p = np.array([xr, yr, zr])
    best_e = np.array([0.0, 0.0, 0.0])
    best_d = 1e9
    for i in range(len(ref_pts) - 1):
        a = ref_pts[i]
        b = ref_pts[i + 1]
        ab = b - a
        denom = np.dot(ab, ab)
        s = 0.0 if denom < 1e-9 else np.clip(np.dot(p - a, ab) / denom, 0.0, 1.0)
        proj = a + s * ab
        diff = p - proj
        d = float(np.linalg.norm(diff))
        if d < best_d:
            best_d = d
            best_e = np.abs(diff)
    return best_e[0], best_e[1], best_e[2], best_d

def gazebo_reader_thread(wps, ref_pts):
    proc = subprocess.Popen(
        ["gz", "topic", "-e", "-t", "/world/default/dynamic_pose/info"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
    )
    in_x500 = False
    in_pos  = False
    px = py = pz = 0.0
    last_t = -1.0

    try:
        for line in proc.stdout:
            if not state['running']:
                break
            s = line.strip()
            if s.startswith('name:'):
                in_x500 = ('"x500_0"' in s)
                in_pos = False
                px = py = pz = 0.0
            elif in_x500 and s.startswith('position {'):
                in_pos = True
            elif in_x500 and in_pos:
                if s.startswith('x:'):
                    px = float(s.split(':', 1)[1])
                elif s.startswith('y:'):
                    py = float(s.split(':', 1)[1])
                elif s.startswith('z:'):
                    pz = float(s.split(':', 1)[1])
                elif s == '}':
                    in_pos = False
                    in_x500 = False
                    now = time.time()
                    if state['origin'] is None:
                        state['origin'] = (px, py, pz)
                        state['t0'] = now
                        print(f"[OK] Bat song x500_0 tai ({px:.2f}, {py:.2f}, {pz:.2f})! Hay bam START MISSION trong QGC!", flush=True)

                    # Chuan hoa goc 180 deg cua Gazebo default.sdf -> trung khit 100% he Dong-Bac MATLAB!
                    xr = -(px - state['origin'][0])
                    yr = -(py - state['origin'][1])
                    zr =  (pz - state['origin'][2])
                    t  = now - state['t0']

                    if t - last_t < 0.12:
                        continue
                    last_t = t

                    # Tinh sai so bam quy dao khi UAV dang bay (z > 2m)
                    if zr > 2.0:
                        ee, en, ez, et = nearest_path_error(xr, yr, zr, ref_pts)
                    else:
                        ee = en = ez = et = 0.0

                    # Kiem tra den tung diem gieo -> tu dong xoay Servo alpha_i
                    for wp in wps:
                        if not wp['visited'] and zr > 2.0:
                            d_xy = math.hypot(xr - wp['x'], yr - wp['y'])
                            if d_xy <= WP_TOL_M:
                                wp['visited'] = True
                                wp['err_m'] = d_xy
                                wp['alpha_sent'] = wp['alpha'] if wp['allow'] == 1 else 0.0
                                send_servo_rad(math.radians(wp['alpha_sent']))
                                with state['lock']:
                                    state['cur_servo_deg'] = wp['alpha_sent']
                                    state['active_wp'] = wp['id']
                                    state['visited_cnt'] = sum(1 for w in wps if w['visited'])
                                print(f"[t={t:5.1f}s] Den WP {wp['id']:2d} | Sai so={d_xy:.2f}m | Xoay Servo={wp['alpha_sent']:.1f} deg | Ban={wp['allow']}", flush=True)

                    with state['lock']:
                        state['t'].append(t)
                        state['x'].append(xr)
                        state['y'].append(yr)
                        state['z'].append(zr)
                        state['e_east'].append(ee)
                        state['e_north'].append(en)
                        state['e_alt'].append(ez)
                        state['e_tot'].append(et)
    finally:
        proc.terminate()

def save_csv(wps):
    with state['lock']:
        rows = list(zip(state['t'], state['x'], state['y'], state['z']))
    if not rows:
        return
    with open(LOG_CSV, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['Time_s', 'X_m', 'Y_m', 'Z_m'])
        w.writerows(rows)
    with open(RES_CSV, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['ID', 'Beta_deg', 'Alpha_Sent_deg', 'Allow_Shoot', 'Visited', 'Real_Err_m'])
        for wp in wps:
            w.writerow([wp['id'], wp['beta'], wp['alpha_sent'], wp['allow'], int(wp['visited']), wp['err_m']])
    print(f"[SAVED] Da luu {LOG_CSV} ({len(rows)} mau) & {RES_CSV} (cho MATLAB)!", flush=True)

def main():
    wps = load_waypoints()
    ref_x = [w['x'] for w in wps]
    ref_y = [w['y'] for w in wps]
    ref_z = [w['z'] for w in wps]
    ref_pts = np.column_stack([ref_x, ref_y, ref_z])

    th = threading.Thread(target=gazebo_reader_thread, args=(wps, ref_pts), daemon=True)
    th.start()

    # Tao cua so 3 bieu do LIVE giong het anh mau!
    plt.ion()
    fig = plt.figure(figsize=(12.5, 6.8), facecolor='white')
    fig.canvas.manager.set_window_title("Fast 3D Seed-Shooting UAV Live Plotter (Gazebo + PX4 + QGC)")
    gs = GridSpec(2, 2, width_ratios=[1.25, 1.0], height_ratios=[1.0, 1.0], figure=fig, wspace=0.28, hspace=0.34)

    ax3d  = fig.add_subplot(gs[:, 0], projection='3d')
    ax2d  = fig.add_subplot(gs[0, 1])
    axerr = fig.add_subplot(gs[1, 1])

    # Ve mat dia hinh doc nhe trong 3D
    Xg, Yg = np.meshgrid(np.linspace(0, 40, 20), np.linspace(0, 30, 16))
    Zg = 0.25*Xg + 0.004*(Xg**2) + 1.8*np.sin(Yg/8.0)
    ax3d.plot_surface(Xg, Yg, Zg, cmap='terrain', alpha=0.28, linewidth=0)
    ax3d.plot(ref_x, ref_y, ref_z, 'b--o', lw=1.4, ms=4, label='Tham chiếu (MATLAB)')
    line3d, = ax3d.plot([], [], [], 'r-', lw=2.2, label='Bay thực tế (PX4 SITL)')
    dot3d,  = ax3d.plot([], [], [], 'ko', ms=7, mfc='yellow')
    ax3d.set_xlabel('Đông X [m]'); ax3d.set_ylabel('Bắc Y [m]'); ax3d.set_zlabel('Cao Z [m]')
    ax3d.set_title('3D view: Địa hình dốc + Quỹ đạo UAV', fontsize=10, fontweight='bold')
    ax3d.set_xlim(-5, 42); ax3d.set_ylim(-5, 32); ax3d.set_zlim(0, 32)
    ax3d.legend(loc='upper left', fontsize=8)

    ax2d.plot(ref_x, ref_y, 'b--o', lw=1.4, ms=4, label='Tham chiếu')
    line2d, = ax2d.plot([], [], 'r-', lw=2.0, label='PX4 SITL')
    dot2d,  = ax2d.plot([], [], 'ko', ms=7, mfc='yellow')
    ax2d.set_xlabel('Đông X [m]'); ax2d.set_ylabel('Bắc Y [m]')
    ax2d.set_title('2D XY view', fontsize=10, fontweight='bold')
    ax2d.grid(True, alpha=0.35); ax2d.set_aspect('equal', 'box')
    ax2d.set_xlim(-5, 42); ax2d.set_ylim(-5, 30)
    ax2d.legend(loc='upper left', fontsize=8)

    le_e, = axerr.plot([], [], lw=1.3, label='e Đông')
    le_n, = axerr.plot([], [], lw=1.3, label='e Bắc')
    le_z, = axerr.plot([], [], lw=1.3, label='e Cao')
    le_t, = axerr.plot([], [], 'r-', lw=1.8, label='e tổng')
    axerr.set_xlabel('Thời gian [s]'); axerr.set_ylabel('Sai số [m]')
    axerr.set_title('Sai số bám quỹ đạo theo các phương', fontsize=10, fontweight='bold')
    axerr.grid(True, alpha=0.35)
    axerr.legend(loc='upper left', fontsize=8, ncol=2)

    title_sup = fig.suptitle("Fast 3D Seed-Shooting UAV Plotter | Đang chờ UAV cất cánh...", fontsize=11.5, fontweight='bold')

    try:
        while plt.fignum_exists(fig.number):
            with state['lock']:
                if state['t']:
                    t_arr = state['t'][:]
                    x_arr = state['x'][:]
                    y_arr = state['y'][:]
                    z_arr = state['z'][:]
                    ee = state['e_east'][:]
                    en = state['e_north'][:]
                    ez = state['e_alt'][:]
                    et = state['e_tot'][:]
                    srv = state['cur_servo_deg']
                    vcnt = state['visited_cnt']
                else:
                    t_arr = None

            if t_arr:
                line3d.set_data(x_arr, y_arr)
                line3d.set_3d_properties(z_arr)
                dot3d.set_data([x_arr[-1]], [y_arr[-1]])
                dot3d.set_3d_properties([z_arr[-1]])

                line2d.set_data(x_arr, y_arr)
                dot2d.set_data([x_arr[-1]], [y_arr[-1]])

                # Hien thi cua so 90 giay gan nhat cho bieu do sai so
                t_now = t_arr[-1]
                le_e.set_data(t_arr, ee)
                le_n.set_data(t_arr, en)
                le_z.set_data(t_arr, ez)
                le_t.set_data(t_arr, et)
                axerr.set_xlim(max(0, t_now - 90), max(15, t_now + 2))
                axerr.set_ylim(0, max(1.0, min(8.0, max(et[-60:]) * 1.25 if et else 1.0)))

                title_sup.set_text(
                    f"Fast 3D Seed-Shooting UAV Plotter | t={t_now:.1f}s | WP={vcnt}/{len(wps)} | "
                    f"Servo α={srv:.1f}° | e_tổng={et[-1]:.2f} m"
                )
            plt.pause(0.15)
    except KeyboardInterrupt:
        pass
    finally:
        state['running'] = False
        save_csv(wps)

if __name__ == '__main__':
    main()
