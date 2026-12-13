#!/usr/bin/env bash
# =========================================================================
# HUONG DAN KHOI CHAY 3 TERMINAL BEN UBUNTU (WSL2 / VMWARE)
# =========================================================================
# Luu y: Chay tung khoi lenh o 3 cua so Terminal Ubuntu rieng biet!

echo "=== TERMINAL 1: Chay PX4 SITL + Gazebo ==="
echo "cd ~/PX4-Autopilot"
echo "make px4_sitl gz_x500"
echo ""
echo "=== TERMINAL 2: Chay MicroXRCEAgent (ket noi PX4 <-> ROS 2) ==="
echo "MicroXRCEAgent udp4 -p 8888"
echo ""
echo "=== TERMINAL 3: Chay cau noi ros_gz_bridge cho Servo nong ban ==="
echo "ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=/mnt/f/Dự\\ án\\ Drone\\ bắn\\ hạt\\ giống/Simulation_PX4_Gazebo_MATLAB/servo_bridge.yaml"
echo ""
echo "=== TREN WINDOWS ==="
echo "1. Mo QGroundControl -> tu dong nhan UAV SITL qua UDP 14550."
echo "2. Mo MATLAB -> chay Stage1_Survey_And_MissionGen.m -> sinh ra Mission_SeedShooting_QGC.plan"
echo "3. Trong QGC: Plan View -> File -> Open -> chon Mission_SeedShooting_QGC.plan -> Upload -> Fly!"
echo "4. Trong MATLAB: doi USE_ROS2_LIVE = true trong Stage2_ROS2_Servo_And_Performance.m va chay!"
