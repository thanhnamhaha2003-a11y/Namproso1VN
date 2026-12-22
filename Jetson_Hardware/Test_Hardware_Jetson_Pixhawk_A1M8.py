#!/usr/bin/env python3
"""
SCRIPT TEST PHAN CUNG THUC TE TREN NVIDIA JETSON NANO (P3450):
  1. Kiem tra ket noi MAVLink UART (/dev/ttyTHS1) <-> Pixhawk 4 Mini (PX4)
     -> Doc Heartbeat, Attitude (Roll/Pitch/Yaw), GPS, Pin 6S, TF-Luna DISTANCE_SENSOR
  2. Kiem tra ket noi USB (/dev/ttyUSB0) <-> RPLiDAR A1M8
     -> Khoi dong quay dau quet, doc khoang cach vat can gan nhat 360 deg
  3. Mo phong goi lenh UART sang ESP32 (khi chua lap cum ban ESP32)

Cach chay tren Jetson Nano:
  python3 Test_Hardware_Jetson_Pixhawk_A1M8.py --pixhawk /dev/ttyTHS1 --baud 921600 --lidar /dev/ttyUSB0
"""
import argparse, math, sys, threading, time

try:
    from pymavlink import mavutil
except ImportError:
    print("[LOI] Chua cai pymavlink! Chay: pip3 install pymavlink pyserial")
    sys.exit(1)

try:
    from rplidar import RPLidar
    HAS_RPLIDAR = True
except ImportError:
    HAS_RPLIDAR = False

state = {
    'running': True,
    'lock': threading.Lock(),
    'px4_ok': False,
    'mode': 'UNKNOWN',
    'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
    'bat_v': 0.0, 'bat_pct': -1,
    'tfluna_m': float('nan'),
    'gps_fix': 0, 'sats': 0,
    'a1m8_ok': False,
    'a1m8_min_m': float('nan'),
    'a1m8_min_deg': 0.0,
    'a1m8_pts': 0,
}

def pixhawk_thread(port: str, baud: int):
    print(f"[PX4] Dang ket noi Pixhawk 4 Mini tai {port} @ {baud}...", flush=True)
    try:
        m = mavutil.mavlink_connection(port, baud=baud)
        hb = m.wait_heartbeat(timeout=10)
        if not hb:
            print("[PX4][LOI] Khong nhan duoc Heartbeat sau 10s! Kiem tra day TX/RX cheo, GND chung, MAV_1_CONFIG=TELEM2.", flush=True)
            return
        with state['lock']:
            state['px4_ok'] = True
        print(f"[PX4][OK] Da ket noi Pixhawk 4 Mini! (sysid={m.target_system}, compid={m.target_component})", flush=True)

        while state['running']:
            msg = m.recv_match(
                type=['HEARTBEAT', 'ATTITUDE', 'SYS_STATUS', 'DISTANCE_SENSOR', 'GPS_RAW_INT'],
                blocking=True, timeout=0.5
            )
            if not msg:
                continue
            t = msg.get_type()
            with state['lock']:
                if t == 'HEARTBEAT':
                    state['mode'] = mavutil.mode_string_v10(msg)
                elif t == 'ATTITUDE':
                    state['roll']  = math.degrees(msg.roll)
                    state['pitch'] = math.degrees(msg.pitch)
                    state['yaw']   = math.degrees(msg.yaw)
                elif t == 'SYS_STATUS':
                    state['bat_v']   = msg.voltage_battery / 1000.0
                    state['bat_pct'] = msg.battery_remaining
                elif t == 'DISTANCE_SENSOR':
                    state['tfluna_m'] = msg.current_distance / 100.0
                elif t == 'GPS_RAW_INT':
                    state['gps_fix'] = msg.fix_type
                    state['sats']    = msg.satellites_visible
    except Exception as e:
        print(f"[PX4][LOI] {e}", flush=True)

def rplidar_thread(port: str):
    if not HAS_RPLIDAR:
        print("[A1M8][CANH BAO] Chua cai thu vien rplidar-roboticia! Chay: pip3 install rplidar-roboticia", flush=True)
        return
    print(f"[A1M8] Dang ket noi RPLiDAR A1M8 tai {port}...", flush=True)
    lidar = None
    try:
        lidar = RPLidar(port, baudrate=115200, timeout=3)
        info = lidar.get_info()
        health = lidar.get_health()
        print(f"[A1M8][OK] Model={info.get('model')} | Health={health}", flush=True)
        with state['lock']:
            state['a1m8_ok'] = True
        for scan in lidar.iter_scans(max_buf_meas=500):
            if not state['running']:
                break
            valid = [(ang, dist / 1000.0) for (_, ang, dist) in scan if 150.0 < dist < 12000.0]
            if valid:
                min_ang, min_d = min(valid, key=lambda x: x[1])
                with state['lock']:
                    state['a1m8_min_m']   = min_d
                    state['a1m8_min_deg'] = min_ang
                    state['a1m8_pts']     = len(valid)
    except Exception as e:
        print(f"[A1M8][LOI] {e}", flush=True)
    finally:
        if lidar:
            try:
                lidar.stop()
                lidar.stop_motor()
                lidar.disconnect()
            except Exception:
                pass

def main():
    parser = argparse.ArgumentParser(description="Test phan cung Jetson Nano + Pixhawk 4 Mini + RPLiDAR A1M8")
    parser.add_argument("--pixhawk", default="/dev/ttyTHS1", help="Cong UART Pixhawk (mac dinh /dev/ttyTHS1)")
    parser.add_argument("--baud", type=int, default=921600, help="Baudrate TELEM2 (mac dinh 921600)")
    parser.add_argument("--lidar", default="/dev/ttyUSB0", help="Cong USB RPLiDAR A1M8 (mac dinh /dev/ttyUSB0)")
    parser.add_argument("--no-lidar", action="store_true", help="Bo qua test RPLiDAR A1M8")
    args = parser.parse_args()

    print("=======================================================================")
    print("  TEST KET NOI PHAN CUNG: JETSON NANO <-> PIXHAWK 4 MINI <-> RPLIDAR A1M8")
    print("  (LUU Y AN TOAN: THAO TOAN BO CANH QUAT TRUOC KHI TEST TREN BAN!)")
    print("=======================================================================")

    threading.Thread(target=pixhawk_thread, args=(args.pixhawk, args.baud), daemon=True).start()
    if not args.no_lidar:
        threading.Thread(target=rplidar_thread, args=(args.lidar,), daemon=True).start()

    try:
        while True:
            time.sleep(0.5)
            with state['lock']:
                px_s  = "OK" if state['px4_ok'] else "WAIT"
                li_s  = "OK" if state['a1m8_ok'] else "WAIT"
                tf_s  = f"{state['tfluna_m']:.2f}m" if not math.isnan(state['tfluna_m']) else "---"
                min_s = f"{state['a1m8_min_m']:.2f}m@{state['a1m8_min_deg']:5.1f}deg" if not math.isnan(state['a1m8_min_m']) else "---"
                warn  = " [CANH BAO VAT CAN <1.5m!]" if (not math.isnan(state['a1m8_min_m']) and state['a1m8_min_m'] < 1.5) else ""
                print(
                    f"[PX4:{px_s} | {state['mode']:10s} | RPY=({state['roll']:+5.1f},{state['pitch']:+5.1f},{state['yaw']:+6.1f}) "
                    f"| Bat={state['bat_v']:.1f}V({state['bat_pct']}%) | GPS={state['sats']}sat | TF-Luna={tf_s}] "
                    f"|| [A1M8:{li_s} | Min={min_s} ({state['a1m8_pts']}pts)]{warn}",
                    flush=True
                )
    except KeyboardInterrupt:
        print("\n[STOP] Dang dung motor A1M8 va ngat ket noi an toan...", flush=True)
        state['running'] = False
        time.sleep(0.6)

if __name__ == "__main__":
    main()
