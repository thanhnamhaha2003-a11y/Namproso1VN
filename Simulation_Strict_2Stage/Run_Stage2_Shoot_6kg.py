#!/usr/bin/env python3
"""
GIAI DOAN 2 (UAV 6.0 KG - LAP CUM BAN 1.0 KG):
  - Doc danh sach diem gieo sach tu Giai doan 1 (stage1_scanned_targets.csv)
  - Chi ban khi UAV 6.0 kg da den dung diem & ON DINH HOVER (v < 0.35 m/s)
  - Xoay nong do shooter_link goc alpha_i = beta_i + TAC DUNG XUNG LUC GIAT LUI THAT len than UAV trong Gazebo!
  - Ve cua so Live 3 bieu do + luu log stage2_6kg_log.csv de doi chieu voi Giai doan 1 (5 kg) trong MATLAB!
"""
import csv, math, os, subprocess, sys, threading, time
import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
matplotlib.projections.register_projection(Axes3D)

BASE_DIR = "/mnt/f/Dự án Drone bắn hạt giống/Simulation_Strict_2Stage"
TGT_CSV  = os.path.join(BASE_DIR, "stage1_scanned_targets.csv")
LOG2_CSV = os.path.join(BASE_DIR, "stage2_6kg_log.csv")
WP_TOL_M = 1.6

state = {
    'lock': threading.Lock(), 'running': True, 't0': None,
    't': [], 'x': [], 'y': [], 'z': [], 'err': [],
    'servo_deg': 0.0, 'shot_cnt': 0
}

def send_servo_and_recoil(alpha_deg: float):
    rad = math.radians(alpha_deg)
    subprocess.Popen(
        ["gz", "topic", "-t", "/model/x500_0/joint/servo_joint/0/cmd_pos",
         "-m", "gz.msgs.Double", "-p", f"data: {rad:.4f}"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    # Sau 0.8s cho servo xoay xong -> tac dung xung luc giat lui that (m_s*V_out = 0.003*38.8 = 0.116 N.s -> F ~ 11.6 N)
    def apply_recoil():
        time.sleep(0.8)
        fx =  11.6 * math.sin(rad)
        fz =  11.6 * math.cos(rad)
        req = f'entity: {{name: "x500_0::base_link", type: LINK}}, wrench: {{force: {{x: {fx:.2f}, y: 0.0, z: {fz:.2f}}}}}'
        subprocess.Popen(
            ["gz", "service", "-s", "/world/seed_slope/wrench", "--reqtype", "gz.msgs.EntityWrench",
             "--reptype", "gz.msgs.Boolean", "--timeout", "300", "--req", req],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
    threading.Thread(target=apply_recoil, daemon=True).start()

def main():
    if not os.path.exists(TGT_CSV):
        print(f"[LOI] Chua co {TGT_CSV}! Hay chay Giai doan 1 (Run_Stage1_Survey_5kg.py) truoc.")
        sys.exit(1)

    wps = []
    with open(TGT_CSV, 'r', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            wps.append({
                'id': int(float(row['ID'])), 'x': float(row['X_m']), 'y': float(row['Y_m']),
                'z': float(row['Z_UAV_m']), 'beta': float(row['Beta_deg']),
                'alpha': float(row['Alpha_Servo_deg']), 'allow': int(float(row['Allow_Shoot'])),
                'done': False
            })

    def reader():
        proc = subprocess.Popen(
            ["gz", "topic", "-e", "-t", "/world/seed_slope/dynamic_pose/info"],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
        )
        in_uav = in_pos = False
        px = py = pz = 0.0
        prev_p = None
        last_t = -1.0
        try:
            for line in proc.stdout:
                if not state['running']:
                    break
                s = line.strip()
                if s.startswith('name:'):
                    in_uav = ('"uav_seed_6kg_0"' in s or '"x500_0"' in s)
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
                        if state['t0'] is None:
                            state['t0'] = now
                            print(f"[OK] Bat song UAV 6.0 kg tai ({px:.2f}, {py:.2f}, {pz:.2f})! Hay nap Mission_Stage2_Shooting.plan vao QGC!", flush=True)
                        t = now - state['t0']
                        if t - last_t < 0.12:
                            continue
                        # He toa do thuc te Gazebo khop truc tiep (+X Dong, +Y Bac) voi bang diem gieo!
                        xr, yr, zr = px, py, pz
                        dt = max(0.05, t - last_t)
                        speed = 0.0 if prev_p is None else math.hypot(xr - prev_p[0], yr - prev_p[1]) / dt
                        prev_p = (xr, yr, zr)
                        last_t = t

                        # Kiem tra dung diem & da on dinh hover (v < 0.45 m/s) -> xoay Servo & ban co giat lui!
                        cur_err = 0.0
                        for wp in wps:
                            if not wp['done'] and zr > 3.0:
                                d = math.hypot(xr - wp['x'], yr - wp['y'])
                                if d <= WP_TOL_M and speed < 0.45:
                                    wp['done'] = True
                                    cur_err = d
                                    if wp['allow'] == 1:
                                        send_servo_and_recoil(wp['alpha'])
                                        with state['lock']:
                                            state['servo_deg'] = wp['alpha']
                                            state['shot_cnt'] += 1
                                        print(f"[t={t:5.1f}s] WP {wp['id']:2d} | HOVER ON DINH (v={speed:.2f}m/s) -> Xoay Servo {wp['alpha']:.1f} deg & BAN HAT (co giat lui)!", flush=True)
                                    else:
                                        print(f"[t={t:5.1f}s] WP {wp['id']:2d} | VUNG CAM (Tang da phat hien tu GD1) -> KHOA BAN!", flush=True)
                        with state['lock']:
                            state['t'].append(t); state['x'].append(xr); state['y'].append(yr); state['z'].append(zr); state['err'].append(cur_err)
        finally:
            proc.terminate()

    threading.Thread(target=reader, daemon=True).start()

    # Live 3D Plotter tren nen mat doc 20 do thuc te
    plt.ion()
    fig = plt.figure(figsize=(12, 6.5), facecolor='white')
    fig.canvas.manager.set_window_title("Giai doan 2: UAV 6.0 kg Gieo Hat Tren Mat Doc 20 do (Gazebo + PX4)")
    gs = GridSpec(2, 2, width_ratios=[1.3, 1.0], figure=fig, wspace=0.28, hspace=0.34)
    ax3d = fig.add_subplot(gs[:, 0], projection='3d')
    ax2d = fig.add_subplot(gs[0, 1])
    axz  = fig.add_subplot(gs[1, 1])

    # Mat phang nghieng 20 do khop world seed_slope_world.sdf
    Xg, Yg = np.meshgrid(np.linspace(4, 42, 16), np.linspace(0, 30, 12))
    Zg = np.maximum(0, (Xg - 4.0) * math.tan(math.radians(20.0)))
    ax3d.plot_surface(Xg, Yg, Zg, color='olivedrab', alpha=0.35, linewidth=0)
    rx = [w['x'] for w in wps]; ry = [w['y'] for w in wps]; rz = [w['z'] for w in wps]
    ax3d.plot(rx, ry, rz, 'b--o', lw=1.5, ms=4, label='Điểm gieo từ GĐ 1')
    l3, = ax3d.plot([], [], [], 'r-', lw=2.2, label='UAV 6.0 kg (PX4 SITL)')
    ax3d.set_xlabel('Đông X [m]'); ax3d.set_ylabel('Bắc Y [m]'); ax3d.set_zlabel('Cao Z [m]')
    ax3d.set_xlim(-2, 44); ax3d.set_ylim(-2, 32); ax3d.set_zlim(0, 26)
    ax3d.legend(loc='upper left', fontsize=8)

    ax2d.plot(rx, ry, 'b--o', lw=1.4, ms=4)
    l2, = ax2d.plot([], [], 'r-', lw=2.0)
    ax2d.set_title('2D XY trên mặt dốc 20°', fontsize=10, fontweight='bold')
    ax2d.grid(True, alpha=0.35); ax2d.set_aspect('equal', 'box')

    lz, = axz.plot([], [], 'r-', lw=2.0)
    axz.set_title('Cao độ Z thực tế của UAV 6.0 kg', fontsize=10, fontweight='bold')
    axz.set_xlabel('Thời gian [s]'); axz.set_ylabel('Z [m]'); axz.grid(True, alpha=0.35)

    sup = fig.suptitle("Giai đoạn 2 (UAV 6.0 kg) | Đang chờ cất cánh...", fontsize=11.5, fontweight='bold')
    try:
        while plt.fignum_exists(fig.number):
            with state['lock']:
                if state['t']:
                    ta, xa, ya, za = state['t'][:], state['x'][:], state['y'][:], state['z'][:]
                    srv, scnt = state['servo_deg'], state['shot_cnt']
                else:
                    ta = None
            if ta:
                l3.set_data(xa, ya); l3.set_3d_properties(za)
                l2.set_data(xa, ya)
                lz.set_data(ta, za)
                axz.set_xlim(0, max(20, ta[-1] + 5)); axz.set_ylim(0, max(12, max(za) + 3))
                sup.set_text(f"GĐ 2 (UAV 6.0 kg) | t={ta[-1]:.1f}s | Đã bắn={scnt} hạt | Servo α={srv:.1f}°")
            plt.pause(0.15)
    except KeyboardInterrupt:
        pass
    finally:
        state['running'] = False
        with state['lock']:
            rows = list(zip(state['t'], state['x'], state['y'], state['z']))
        if rows:
            with open(LOG2_CSV, 'w', newline='', encoding='utf-8') as f:
                w = csv.writer(f)
                w.writerow(['Time_s', 'X_m', 'Y_m', 'Z_m'])
                w.writerows(rows)
            print(f"[SAVED] Da luu {LOG2_CSV} ({len(rows)} mau)!")

if __name__ == '__main__':
    main()
