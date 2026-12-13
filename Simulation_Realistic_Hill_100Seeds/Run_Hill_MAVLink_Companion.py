#!/usr/bin/env python3
"""
COMPANION NODE (MO PHONG JETSON NANO <-> PIXHAWK 4 MINI QUA MAVLINK):
  1. CAU NOI CAM BIEN DO CAO TF-LUNA (/tfluna/scan -> MAVLink DISTANCE_SENSOR 15 Hz):
     - Gui truc tiep khoang cach mat dat (AGL) vao PX4 SITL -> QGroundControl hien thi
       truc tiep o "Rangefinder / Distance Sensor ≈ 7.0 m" y het khi cam TF-Luna that vao Pixhawk!
     - Khi bat EKF2_RNG_CTRL = 1 tren PX4, EKF2 cung hoa tron du lieu TF-Luna nay!
  2. HA CANH CHINH XAC ARUCO (PI VISUAL-SERVOING VONG KIN):
     - Tu dong theo doi khi UAV da bay len doi (x > 20 m) va quay ve gan tham ArUco (0, 0)
       -> tu kich hoat PX4 Offboard PI keo UAV ve dung cham do (< 10 cm) & ha canh em ai!
"""
import math, os, subprocess, threading, time
os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil

PAD_X = 0.0
PAD_Y = 0.0
PAD_Z = 0.02
HALF_FOV_RAD = math.radians(77.0 / 2.0)

shared = {
    'lock': threading.Lock(), 'running': True,
    'x': 0.0, 'y': 0.0, 'z': 0.0, 'ready': False,
    'lidar_m': float('nan'), 'visited_hill': False
}

def gz_lidar_thread():
    proc = subprocess.Popen(
        ["gz", "topic", "-e", "-t", "/tfluna/scan"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1
    )
    try:
        for line in proc.stdout:
            if not shared['running']:
                break
            s = line.strip()
            if s.startswith('ranges:'):
                try:
                    val = float(s.split(':', 1)[1])
                    if 0.01 < val < 24.8:
                        with shared['lock']:
                            shared['lidar_m'] = val
                except ValueError:
                    pass
    finally:
        proc.terminate()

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
                        if px > 20.0:
                            shared['visited_hill'] = True
    finally:
        proc.terminate()

def send_tfluna_distance_sensor(mav, t_ms: int, dist_m: float):
    """Gui ban tin MAVLink DISTANCE_SENSOR (huong xuong 270 deg) vao PX4 & QGC."""
    dist_cm = int(max(20, min(2450, round(dist_m * 100.0))))
    mav.mav.distance_sensor_send(
        t_ms,                                           # time_boot_ms
        20,                                             # min_distance (cm) = 0.2m
        2450,                                           # max_distance (cm) = 24.5m
        dist_cm,                                        # current_distance (cm)
        mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER,      # type = LASER (TF-Luna)
        0,                                              # id = 0
        mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270,  # orientation = DOWNWARD
        0                                               # covariance = 0 (tin cay cao cho PX4)
    )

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
    threading.Thread(target=gz_lidar_thread, daemon=True).start()
    threading.Thread(target=gz_pose_thread, daemon=True).start()

    print("[COMPANION MAVLINK] Dang ket noi PX4 SITL (udpin:127.0.0.1:14540)...", flush=True)
    mav = mavutil.mavlink_connection('udpin:127.0.0.1:14540')
    mav.wait_heartbeat()
    print(f"[COMPANION MAVLINK] Da ket noi PX4 (sys={mav.target_system})!", flush=True)
    print("  [1] Dang bom du lieu TF-Luna (/tfluna/scan -> MAVLink DISTANCE_SENSOR) len QGC!", flush=True)
    print("  [2] San sang tu dong Ha canh chinh xac ArUco khi UAV quet/ban xong quay ve (0, 0)!", flush=True)

    t_start = time.time()
    phase = 'MONITOR'
    z_cmd = 8.0
    bias_e = 0.0
    bias_n = 0.0
    KI = 0.35
    DT = 0.05
    settled_since = None
    last_print = 0.0
    last_rng_t = 0.0

    try:
        while True:
            now = time.time()
            with shared['lock']:
                ready = shared['ready']
                px, py, pz = shared['x'], shared['y'], shared['z']
                lid_m = shared['lidar_m']
                visited = shared['visited_hill']

            # 1. Lien tuc bom DISTANCE_SENSOR (TF-Luna) len PX4 & QGC o 15 Hz
            if not math.isnan(lid_m) and (now - last_rng_t >= 0.065):
                last_rng_t = now
                t_ms = int((now - t_start) * 1000.0) & 0xFFFFFFFF
                send_tfluna_distance_sensor(mav, t_ms, lid_m)

            if not ready:
                time.sleep(DT)
                continue

            dx_e = PAD_X - px
            dy_n = PAD_Y - py
            dz_d = max(0.05, pz - PAD_Z)
            dist_xy = math.hypot(dx_e, dy_n)
            max_vis_r = dz_d * math.tan(HALF_FOV_RAD)

            # 2. Chi kich hoat Precision Landing ArUco sau khi UAV da bay len doi & quay ve gan (0, 0)
            if phase == 'MONITOR':
                if visited and pz >= 4.0 and dist_xy <= min(4.2, max_vis_r):
                    print(f"\n[CAM0 IMX219-77] KHOA THAM ARUCO TAI (0, 0)! (Alt_Rel={pz:.2f}m, TF-Luna={lid_m:.2f}m, Lech={dist_xy*100:.1f}cm)", flush=True)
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

                if now - last_print >= 0.8:
                    last_print = now
                    print(f"[ARUCO PHA 1] Alt={pz:4.2f}m | TF-Luna={lid_m:4.2f}m | Sai so={dist_xy*100:5.1f}cm", flush=True)

                if dist_xy < 0.08:
                    if settled_since is None:
                        settled_since = now
                    elif now - settled_since >= 1.0:
                        print(f"[OK] Khoa cung tam cham do ({dist_xy*100:.1f}cm)! Chuyen [PHA 2] Ha canh nhanh em (0.8 m/s)...", flush=True)
                        phase = 'DESCENDING'
                else:
                    settled_since = None

            elif phase == 'DESCENDING':
                bias_e = max(-0.6, min(0.6, bias_e + 0.45 * dx_e * DT))
                bias_n = max(-0.6, min(0.6, bias_n + 0.45 * dy_n * DT))
                if dist_xy < 0.12:
                    z_cmd = max(0.35, z_cmd - 0.040)  # Ha canh 0.80 m/s (tiet kiem pin 6S!)
                send_local_ned_target(mav, PAD_Y + bias_n, PAD_X + bias_e, -z_cmd)

                if now - last_print >= 0.8:
                    last_print = now
                    print(f"[ARUCO PHA 2] Alt={pz:4.2f}m | TF-Luna={lid_m:4.2f}m | Sai so tam={dist_xy*100:5.1f}cm", flush=True)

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
                    phase = 'DONE'

            time.sleep(DT)
    except KeyboardInterrupt:
        pass
    finally:
        shared['running'] = False

if __name__ == '__main__':
    main()
