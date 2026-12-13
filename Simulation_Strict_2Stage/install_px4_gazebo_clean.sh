#!/usr/bin/env bash
# =========================================================================
# TU DONG CAI DAT PX4-AUTOPILOT + GAZEBO + MO HINH 5KG/6KG + WORLD DOI DOC
# Chay 1 lenh duy nhat ben trong Ubuntu-22.04 (da dat tren o F:)
# =========================================================================
set -e

echo "=== [1/4] Cap nhat he thong & cai goi co ban + matplotlib ==="
sudo apt update
sudo apt install -y git curl wget build-essential python3-pip python3-matplotlib python3-numpy

echo "=== [2/4] Tai ma nguon PX4-Autopilot (nhanh, shallow clone) ==="
cd ~
if [ ! -d "$HOME/PX4-Autopilot" ]; then
    git clone --depth 1 --branch release/1.15 https://github.com/PX4/PX4-Autopilot.git --recursive
fi

echo "=== [3/4] Chay script cai moi truong PX4 + Gazebo tu dong ==="
cd ~/PX4-Autopilot
bash ./Tools/setup/ubuntu.sh

echo "=== [4/4] Cai World doi doc 20 do & 2 mo hinh UAV 5kg/6kg ==="
bash "/mnt/f/Dự án Drone bắn hạt giống/Simulation_Strict_2Stage/setup_px4_models.sh"

echo ""
echo "================================================================="
echo " HOAN TAT 100%! O C VAN TRONG NGUYEN, TOAN BO NAM TREN O F:!"
echo " Chay thu Giai doan 1 (UAV 5.0 kg tren mat doc 20 do):"
echo "   cd ~/PX4-Autopilot && PX4_GZ_WORLD=seed_slope PX4_GZ_MODEL=uav_seed_5kg make px4_sitl gz_x500"
echo "================================================================="
