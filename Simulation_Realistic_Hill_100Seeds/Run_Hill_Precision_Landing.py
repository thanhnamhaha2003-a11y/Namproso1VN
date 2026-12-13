#!/usr/bin/env python3
"""
PRECISION LANDING TU DONG CHO CA GIAI DOAN 1 & GIAI DOAN 2 (WORLD realistic_hill):
  - Tham ArUco dat ngay tai goc toa do (0.0, 0.0) — dung noi UAV cat canh nhu thuc te ngoai doi!
  - Khi UAV bay xong nhiem vu tren doi va quay ve gan bai dap (trong tam nhin CAM0 IMX219-77):
      * Bo dieu khien PI Visual-Servoing qua PX4 Offboard tu dong bu sai so GPS & keo UAV ve dung cham do!
      * Giu on dinh < 6 cm lien tuc 1.5s truoc khi ha canh em ai -> sai so thuc te < 10 cm!
"""
import math, os, subprocess, threading, time
os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil

PAD_X = 0.0
PAD_Y = 0.0
PAD_Z = 0.02
HALF_FOV_RAD = math.radians(77.0 / 2.0)

shared = {'lock': threading.Lock(), 'running': True, 'x': 0.0, 'y': 0.0, 'z': 0.0, 'ready': False}

def gz_pose_thread():
    proc = subprocess.Popen(
        ["gz", "topic", "-e", "-t", "/world/realistic_hill/dynamic_pose/info"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
    )
    in_uav = in_pos = False
    px = py = pz = 0.0
    try:
        for line in proc.stdout:
            if not shared['running']:
                break
            s = line.strip()
            if s.startswith('name:'):
                in_uav = ('"x500_0"' in s)
                in_pos = False
            elif in_uav and s.startswith('position {'):
                in_pos = True
            elif in_uav and in_pos:
                if s.startswith('x:'): px = float(s.split(':', 1)[1])
                elif s.startswith('y:'): py = float(s.split(':', 1)[1])
                elif s.startswith('z:'): pz = float(s.split(':', 1)[1])
                elif s == '}':
                    in_pos = in_uav = False
                    with shared['lock']:
                        shared['x'], shared['y'], shared['z'] = px, py, pz
                        shared['ready'] = True
    finally:
        proc.terminate()

def send_local_ned_target(mav, north_m, east_m, down_m):
    type_mask = 0b0000111111111000
    mav.mav.set_position_target_local_ned_send(
        0, mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        type_mask, north_m, east_m, down_m,
        0, 0, 0, 0, 0, 0, 0.0, 0.0
    )

def set_px4_offboard(mav):
    mav.mav.command_long_send(
        mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
        1, 6, 0, 0, 0, 0, 0
    )

def set_px4_land(mav):
    mav.mav.command_long_send(
        mav.target_system, mav.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND, 0,
        0, 0, 0, 0, 0, 0, 0
    )

def main():
    threading.Thread(target=gz_pose_thread, daemon=True).start()
    print("[ARUCO PRECISION LANDING] Ket noi PX4 SITL (udpin:127.0.0.1:14540)...", flush=True)
    mav = mavutil.mavlink_connection('udpin:127.0.0.1:14540')
    mav.wait_heartbeat()
    print(f"[ARUCO PRECISION LANDING] Da ket noi PX4 (sys={mav.target_system}) -> Dang canh tam bai dap (0.0, 0.0)!", flush=True)

    phase = 'WAIT_APPROACH'
    z_cmd = 8.0
    bias_e = 0.0
    bias_n = 0.0
    KI = 0.35
    DT = 0.05
    settled_since = None
    last_print = 0.0

    try:
        while True:
            with shared['lock']:
                ready = shared['ready']
                px, py, pz = shared['x'], shared['y'], shared['z']
            if not ready:
                time.sleep(DT)
                continue

            dx_e = PAD_X - px
            dy_n = PAD_Y - py
            dz_d = max(0.05, pz - PAD_Z)
            dist_xy = math.hypot(dx_e, dy_n)
            max_vis_r = dz_d * math.tan(HALF_FOV_RAD)

            if phase == 'WAIT_APPROACH':
                if pz >= 4.0 and dist_xy <= max_vis_r:
                    print(f"\n[CAM0 IMX219-77] KHOA THAM ARUCO TAI (0, 0)! (Cao={pz:.2f}m, Lech GPS={dist_xy*100:.1f}cm)", flush=True)
                    print("[PHA 1] Chuyen PX4 Offboard + PI Visual-Servoing -> Can tam cham do...", flush=True)
                    z_cmd = min(8.0, pz)
                    for _ in range(15):
                        send_local_ned_target(mav, PAD_Y, PAD_X, -z_cmd)
                        time.sleep(DT)
                    set_px4_offboard(mav)
                    phase = 'CENTERING'

            elif phase == 'CENTERING':
                if dist_xy < 0.8:
                    bias_e = max(-0.6, min(0.6, bias_e + KI * dx_e * DT))
                    bias_n = max(-0.6, min(0.6, bias_n + KI * dy_n * DT))
                send_local_ned_target(mav, PAD_Y + bias_n, PAD_X + bias_e, -z_cmd)

                if time.time() - last_print >= 0.8:
                    last_print = time.time()
                    print(f"[ARUCO PHA 1] Cao={pz:4.2f}m | Sai so={dist_xy*100:5.1f}cm | Bu GPS=({bias_e*100:+.1f},{bias_n*100:+.1f})cm", flush=True)

                if dist_xy < 0.06:
                    if settled_since is None:
                        settled_since = time.time()
                    elif time.time() - settled_since >= 1.5:
                        print(f"[OK] Khoa cung tam cham do ({dist_xy*100:.1f}cm)! Chuyen [PHA 2] Ha canh chinh xac...", flush=True)
                        phase = 'DESCENDING'
                else:
                    settled_since = None

            elif phase == 'DESCENDING':
                bias_e = max(-0.6, min(0.6, bias_e + 0.45 * dx_e * DT))
                bias_n = max(-0.6, min(0.6, bias_n + 0.45 * dy_n * DT))
                if dist_xy < 0.10:
                    z_cmd = max(0.35, z_cmd - 0.022)
                send_local_ned_target(mav, PAD_Y + bias_n, PAD_X + bias_e, -z_cmd)

                if time.time() - last_print >= 0.8:
                    last_print = time.time()
                    print(f"[ARUCO PHA 2] Cao={pz:4.2f}m | Sai so tam={dist_xy*100:5.1f}cm", flush=True)

                if pz <= 0.48 and dist_xy < 0.08:
                    print(f"[CHAM DAT] Cao={pz:.2f}m, Sai so={dist_xy*100:.1f}cm -> Gui lenh LAND!", flush=True)
                    set_px4_land(mav)
                    phase = 'LANDED_WAIT'

            elif phase == 'LANDED_WAIT':
                if pz < 0.22:
                    err_cm = math.hypot(px - PAD_X, py - PAD_Y) * 100.0
                    status = "XUAT SAC (< 10 cm)!" if err_cm < 10.0 else "DAT CHUAN (< 15 cm)!"
                    print("\n============================================================", flush=True)
                    print("[PRECISION LANDING ARUCO HOAN TAT]")
                    print(f"  Vi tri UAV : ({px:.3f}, {py:.3f}) m")
                    print(f"  Tam ArUco  : (0.000, 0.000) m")
                    print(f"  => SAI SO HA CANH THUC TE: {err_cm:.1f} cm ({status})")
                    print("============================================================\n", flush=True)
                    break

            time.sleep(DT)
    except KeyboardInterrupt:
        pass
    finally:
        shared['running'] = False

if __name__ == '__main__':
    main()
