#!/usr/bin/env python3
"""
Doc truc tiep toa do 3D thuc te cua x500_0 tu Gazebo (/world/default/dynamic_pose/info)
va gui lenh goc nghieng Servo (alpha_i) truc tiep vao khop nong ban trong Gazebo!
KHONG phu thuoc ros_gz_bridge hay px4_msgs -> Chay on dinh 100%!
"""
import csv, math, os, re, subprocess, sys, time

BASE_DIR = "/mnt/f/Dự án Drone bắn hạt giống/Simulation_PX4_Gazebo_MATLAB"
WP_CSV   = os.path.join(BASE_DIR, "mission_waypoints.csv")
LOG_CSV  = os.path.join(BASE_DIR, "gazebo_real_flight_log.csv")
RES_CSV  = os.path.join(BASE_DIR, "gazebo_wp_results.csv")
WP_TOL_M = 2.0

def send_servo_rad(rad_val: float):
    # Gui vao ca 2 topic khop servo (de tuong thich mo hinh x500_0 cua anh)
    for topic in [
        "/model/x500_0/joint/servo_joint/0/cmd_pos",
        "/model/x500_0/joint/seed_barrel_joint/0/cmd_pos"
    ]:
        subprocess.Popen(
            ["gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {rad_val:.4f}"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )

def save_files(log_rows, wps):
    with open(LOG_CSV, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['Time_s', 'X_m', 'Y_m', 'Z_m'])
        w.writerows(log_rows)
    with open(RES_CSV, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['ID', 'Beta_deg', 'Alpha_Sent_deg', 'Allow_Shoot', 'Visited', 'Real_Err_m'])
        for wp in wps:
            w.writerow([wp['id'], wp['beta'], wp['alpha_sent'], wp['allow'], int(wp['visited']), wp['err_m']])
    print(f"\n[SAVED] Da luu {LOG_CSV} ({len(log_rows)} mau) & {RES_CSV}", flush=True)

def main():
    if not os.path.exists(WP_CSV):
        print(f"[LOI] Khong tim thay {WP_CSV}! Hay chay Stage1 trong MATLAB truoc.")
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

    print(f"[OK] Da nap {len(wps)} diem gieo. Dang doc truc tiep toa do x500_0 tu Gazebo...", flush=True)
    proc = subprocess.Popen(
        ["gz", "topic", "-e", "-t", "/world/default/dynamic_pose/info"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
    )

    origin = None
    t0 = None
    last_log_t = -1.0
    has_taken_off = False
    log_rows = []

    in_x500 = False
    in_pos = False
    px = py = pz = 0.0

    try:
        for line in proc.stdout:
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
                    if origin is None:
                        origin = (px, py, pz)
                        t0 = now
                        print(f"[OK] Da bat duoc toa do x500_0: ({px:.2f}, {py:.2f}, {pz:.2f})! Hay bam START MISSION trong QGC!", flush=True)

                    # Chuan hoa goc 180 deg cua Gazebo default.sdf -> trung khit he Dong-Bac MATLAB!
                    xr = -(px - origin[0])
                    yr = -(py - origin[1])
                    zr =  (pz - origin[2])
                    t = now - t0

                    if zr > 2.0:
                        has_taken_off = True

                    if t - last_log_t >= 0.12:
                        log_rows.append((t, xr, yr, zr))
                        last_log_t = t

                    for wp in wps:
                        if not wp['visited'] and zr > 2.0:
                            d_xy = math.hypot(xr - wp['x'], yr - wp['y'])
                            if d_xy <= WP_TOL_M:
                                wp['visited'] = True
                                wp['err_m'] = d_xy
                                wp['alpha_sent'] = wp['alpha'] if wp['allow'] == 1 else 0.0
                                send_servo_rad(math.radians(wp['alpha_sent']))
                                print(f"[t={t:5.1f}s] Den WP {wp['id']:2d} | Sai so={d_xy:.2f}m | Xoay Servo={wp['alpha_sent']:.1f} deg | Ban={wp['allow']}", flush=True)

                    visited_cnt = sum(1 for w in wps if w['visited'])
                    if has_taken_off and zr < 0.35 and visited_cnt >= max(1, len(wps) - 2):
                        print(f"[DONE] UAV da hoan thanh nhiem vu & ha canh sau {t:.1f}s ({visited_cnt}/{len(wps)} diem)!", flush=True)
                        break
    except KeyboardInterrupt:
        print("\n[STOP] Nguoi dung nhan Ctrl+C -> Luu du lieu da ghi...", flush=True)
    finally:
        proc.terminate()
        if log_rows:
            save_files(log_rows, wps)
        else:
            print("[WARN] Chua ghi duoc mau nao.", flush=True)

if __name__ == '__main__':
    main()
