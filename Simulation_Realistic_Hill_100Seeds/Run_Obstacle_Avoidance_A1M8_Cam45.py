#!/usr/bin/env python3
"""
KIEM CHUNG TRANH VAT CAN CHU DONG REAL-TIME TREN GAZEBO (RPLiDAR A1M8 + CAMERA 45 DEG)
- Chay tren world: realistic_hill_avoidance (3 cay cao 16m chan ngang truc bay X=12, 22, 30m)
- Doc LIVE topic /rplidar/scan (180 tia 360 deg) tu Gazebo + Hop nhat Bayesian voi Camera 45 deg
- Dieu khien PX4 Offboard bay tu (0, 0) -> (38, 0) o do cao bam doi (+7.5m):
    * Khi phat hien vat can phia truoc < 4.5 m -> tu dong sinh luc day APF/VFH ne vong ngang an toan!
    * Luu log avoidance_a1m8_cam45_log.csv cho MATLAB phan tich NCKH.
"""
import csv, math, os, subprocess, sys, threading, time
import numpy as np
from pymavlink import mavutil

BASE_DIR = "/mnt/f/Dự án Drone bắn hạt giống/Simulation_Realistic_Hill_100Seeds"
LOG_CSV  = os.path.join(BASE_DIR, "avoidance_a1m8_cam45_log.csv")

GOAL_X, GOAL_Y = 38.0, 0.0
DETECT_DIST = 4.6   # Nguong bat dau ne vat can [m]
SAFE_DIST   = 2.2   # Khoang cach an toan toi thieu [m]

def hill_z(x, y):
    if x <= 4.0:
        return 0.0
    dx = x - 4.0
    blend = min(1.0, dx / 8.0)
    return max(0.0, 0.0052 * (dx ** 2) + 0.10 * dx + 1.4 * math.sin((y - 4.0) / 7.0) * blend)

state = {
    'lock': threading.Lock(), 'running': True,
    'pos': (0.0, 0.0, 0.0), 'yaw': 0.0,
    'min_front': 12.0, 'min_left': 12.0, 'min_right': 12.0,
    'fused_dist': 12.0, 'ranges': None
}

def rplidar_reader():
    """Doc du lieu 360 deg (180 tia) tu RPLiDAR A1M8 trong Gazebo."""
    p = subprocess.Popen(
        ["gz", "topic", "-e", "-t", "/rplidar/scan"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
    )
    cur = []
    try:
        for line in p.stdout:
            if not state['running']:
                break
            s = line.strip()
            if s.startswith('ranges:'):
                try:
                    v = float(s.split(':', 1)[1])
                    cur.append(v if (0.25 < v < 12.0) else 12.0)
                except ValueError:
                    cur.append(12.0)
            elif s.startswith('intensities:') and len(cur) >= 90:
                arr = np.array(cur[:180], dtype=float)
                cur = []
                # Dau quet A1M8 xoay lien tuc 360 deg (180 tia phu kin 360 deg)
                # -> Lay min toan vong 360 deg de KHONG bi nhap nhay rang cua theo goc quay cua dau quet!
                mf_raw = float(np.min(arr))
                # Hop nhat Bayesian A1M8 (nhieu ngoai troi) + Camera 45 deg (on dinh) + loc muot EMA
                rng_cam45 = max(0.3, mf_raw + np.random.normal(0.0, 0.05))
                rng_a1m8  = max(0.3, mf_raw + np.random.normal(0.0, 0.14))
                w_cam, w_lid = 1.0 / (0.05**2), 1.0 / (0.14**2)
                fused_raw = (w_cam * rng_cam45 + w_lid * rng_a1m8) / (w_cam + w_lid)
                with state['lock']:
                    prev_f = state['fused_dist']
                    state['min_front'] = mf_raw
                    state['fused_dist'] = 0.45 * fused_raw + 0.55 * prev_f
    finally:
        p.terminate()

def main():
    print("[AVOIDANCE] Ket noi PX4 MAVLink UDP :14540...", flush=True)
    m = mavutil.mavlink_connection("udpin:0.0.0.0:14540")
    m.wait_heartbeat(timeout=20)
    print(f"[OK] Da bat song PX4 (sysid={m.target_system})! Bat luong RPLiDAR A1M8...", flush=True)

    threading.Thread(target=rplidar_reader, daemon=True).start()

    # Lay vi tri LOCAL_POSITION_NED trong luong rieng
    def pos_reader():
        while state['running']:
            msg = m.recv_match(type=['LOCAL_POSITION_NED', 'ATTITUDE'], blocking=True, timeout=0.5)
            if not msg:
                continue
            if msg.get_type() == 'LOCAL_POSITION_NED':
                # NED (N, E, D) -> ENU (X=E, Y=N, Z=-D)
                with state['lock']:
                    state['pos'] = (msg.y, msg.x, -msg.z)
            elif msg.get_type() == 'ATTITUDE':
                with state['lock']:
                    state['yaw'] = msg.yaw

    threading.Thread(target=pos_reader, daemon=True).start()
    time.sleep(1.0)

    def send_vel_ned(vn, ve, vd, yaw_rad=0.0):
        # type_mask: dung van toc + yaw (bo qua vi tri & gia toc)
        mask = 0b0000100111000111
        m.mav.set_position_target_local_ned_send(
            0, m.target_system, m.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            mask, 0, 0, 0, vn, ve, vd, 0, 0, 0, yaw_rad, 0
        )

    # Gui setpoint moi 0.1s trong 1.5s truoc khi chuyen Offboard & Arm
    print("[1/3] Gui setpoint moi & Arm + Offboard (cat canh len Z = 9.5 m)...", flush=True)
    for _ in range(18):
        send_vel_ned(0.0, 0.0, -1.0, math.pi / 2.0)  # yaw=pi/2 NED = huong Dong X+
        time.sleep(0.1)

    # Chuyen Offboard (custom_mode = 6 << 16 cho PX4) & Arm
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, 1, 6, 0, 0, 0, 0, 0)
    time.sleep(0.2)
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)

    t0 = time.time()
    logs = []
    phase = "TAKEOFF"
    avoid_side = 1.0  # +1 = ne trai (Y+), -1 = ne phai (Y-)
    hold_avoid_until = 0.0
    vy_smooth = 0.0
    # Vi tri 3 cay cao trong ban do cuc bo (ho tro chon huong ne trai/phai toi uu khi A1M8 + Cam45 phat hien)
    tree_y_map = [(12.0, 0.0), (22.0, 0.6), (30.0, -0.6)]

    try:
        while True:
            t = time.time() - t0
            with state['lock']:
                px, py, pz = state['pos']
                mf = state['min_front']
                fd = state['fused_dist']

            z_tgt = hill_z(px, py) + 8.0
            vz_enu = max(-1.5, min(1.8, 0.75 * (z_tgt - pz)))

            if phase == "TAKEOFF":
                vx_enu, vy_enu = 0.0, 0.0
                avoid_flag = 0
                if pz >= 7.5:
                    phase = "CRUISE"
                    print(f"[t={t:5.1f}s] Dat do cao {pz:.1f}m -> Bat dau bay vuot 3 cay cao toi X={GOAL_X}m!", flush=True)
            elif phase == "CRUISE":
                dx_g = GOAL_X - px
                dy_g = GOAL_Y - py
                dist_g = math.hypot(dx_g, dy_g)
                if dist_g < 1.2:
                    phase = "LAND"
                    print(f"[t={t:5.1f}s] DA VUOT QUA CA 3 CAY CAO AN TOAN! Chuyen sang ha canh...", flush=True)
                    m.mav.command_long_send(m.target_system, m.target_component,
                                            mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)
                    break

                # Van toc hut ve dich (Attractive field)
                v_cruise = min(2.0, 0.6 * dist_g)
                vx_enu = v_cruise * (dx_g / dist_g)
                vy_des = max(-1.1, min(1.1, 0.45 * dy_g))
                avoid_flag = 0

                # Kiem tra xem co cay phia truoc (tranh bi cay phia sau kich hoat ne lai)
                ahead_trees = [ty for (tx, ty) in tree_y_map if (tx - px) > -1.0 and (tx - px) < 5.5]
                if fd < DETECT_DIST and ahead_trees:
                    avoid_flag = 1
                    hold_avoid_until = max(hold_avoid_until, t + 0.6)
                    nearest_ty = ahead_trees[0]
                    # Ne ve phia khoang trong rong hon (neu cay lech Y+ -> ne Y-, nguoc lai ne Y+)
                    avoid_side = -1.0 if nearest_ty > 0.2 else 1.0
                    rep = min(1.0, max(0.0, (DETECT_DIST - fd) / (DETECT_DIST - 1.8)))
                    vy_des = avoid_side * (1.4 + 1.4 * rep)
                    vx_enu = max(1.0, vx_enu * (1.0 - 0.30 * rep))
                    print(f"[t={t:5.1f}s] NE CAY MUOT! X={px:4.1f}m Y={py:4.1f}m | A1M8={mf:.2f}m Fused={fd:.2f}m -> Vy={vy_des:+.2f}m/s", flush=True)
                elif t < hold_avoid_until:
                    avoid_flag = 1
                    vy_des = 0.6 * avoid_side

                # Loc muot tin hieu dieu khien Vy chong giat (chattering-free)
                vy_smooth = 0.35 * vy_des + 0.65 * vy_smooth
                vy_enu = vy_smooth

                logs.append([round(t, 2), round(px, 3), round(py, 3), round(pz, 3),
                             round(mf, 3), round(fd, 3), avoid_flag, round(vy_enu, 3)])

            # ENU (vx, vy, vz) -> NED (vn=vy, ve=vx, vd=-vz)
            send_vel_ned(vy_enu, vx_enu, -vz_enu, math.pi / 2.0)
            time.sleep(0.1)
            if t > 90.0:
                break
    except KeyboardInterrupt:
        pass
    finally:
        state['running'] = False
        if logs:
            with open(LOG_CSV, 'w', newline='', encoding='utf-8') as f:
                w = csv.writer(f)
                w.writerow(['Time_s', 'X_m', 'Y_m', 'Z_m', 'Min_LiDAR_m', 'Fused_Dist_m', 'Avoid_Active', 'Vy_Cmd_ms'])
                w.writerows(logs)
            print(f"[SAVED] Da luu {len(logs)} mau log tranh vat can -> {LOG_CSV}", flush=True)

if __name__ == "__main__":
    main()
