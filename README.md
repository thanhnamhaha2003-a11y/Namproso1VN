# UAV Tự Hành Bắn Hạt Giống Trồng Rừng Trên Địa Hình Đồi Dốc (SVNCKH 2025–2026 — DUT)

**Nhóm thực hiện (Trường Đại học Bách khoa — Đại học Đà Nẵng):**
- Phan Thành Nam (`101210412`)
- Đàm Văn Triều (`101220431`)
- Lê Quang Quân (`101210414`)
- Nguyễn Bảo Long (`101210399`)

---

## 1. Cấu hình phần cứng UAV thực tế
- **Khung & Động lực (Bus 6S):** Khung chữ X đường chéo `455 mm` (cạnh `325 mm`), cánh carbon `10 inch`, 4× `Epower X3115 900KV`, 4× `Hobbywing Skywalker 60A V2`, `MatekSys PDB-HEX`, `PM06 V2`, `Pixhawk 4 Mini` (PX4), `2× Ovonic 6S 5300 mAh 75C` song song (`10,600 mAh`).
- **Tải trọng & Hệ thống AI/Bắn (Bus 3S cách ly):** `LiPo 3S 5000 mAh` → `Buck XL4015 5A (5.08V)` → `Jetson Nano P3450 B01`, `CAM0 IMX219-77°` (`90°` xuống đất), `CAM1 Pi Cam V2` (`45°` dưới tấm GPS), `RunCam FPV + VTX 5.8GHz` (giám sát cụm bắn), `TF-Luna LiDAR` (UART4), `RPLIDAR A1M8` (360° USB), `ESP32 DevKit V1` + cụm bắn 2 bánh đà quay ngược chiều + `2× Servo MG996R` bắn **viên nang hạt giống đầu nhọn `D = 10 mm × 24 mm, m = 3.0 g` (`V0 = 38.8 m/s`, độ xuyên đất `≥ 2.0 cm`)**.
- **Khối lượng 2 giai đoạn:** GĐ 1 (tháo cụm bắn, bay khảo sát) = **`5.0 kg`** | GĐ 2 (lắp cụm bắn `1.0 kg`) = **`6.0 kg`**.

---

## 2. Cấu trúc thư mục mã nguồn & công cụ

```text
├── Simulation_Realistic_Hill_100Seeds/   # Mô phỏng chính: Đồi cong 3D (5.8°->26.3°) + Local RANSAC + 102 hạt
│   ├── gen_realistic_hill.py             # Sinh lưới 3D realistic_hill.stl & Mission GĐ 1
│   ├── setup_realistic_hill_world.sh     # Nạp world realistic_hill.sdf (5 cụm vật cản + thảm ArUco 0,0)
│   ├── Run_Hill_Stage1_LocalRANSAC.py    # GĐ 1 (5.0 kg): Live 3D + Local RANSAC Gaussian -> xuất 102 mục tiêu
│   ├── Run_Hill_Stage2_100Seeds_6kg.py   # GĐ 2 (6.0 kg): Live 3D Drone + xoay nòng 90° + bắn hạt Poncelet
│   ├── Run_Hill_MAVLink_Companion.py     # Cầu nối TF-Luna -> MAVLink DISTANCE_SENSOR + ArUco Precision Landing
│   ├── Analyze_Hill_100Seeds_MATLAB.m    # Vẽ 6 biểu đồ phân tích quỹ đạo, góc nòng & độ ăn sâu đất
│   ├── Compare_All_Scenarios_MATLAB.m    # So sánh 5 kịch bản (KB1 -> KB5_pareto) + đối chiếu lý thuyết Poncelet
│   ├── Evaluate_LiDAR_CAM45_Fusion_MATLAB.m # Đánh giá hợp nhất RPLIDAR A1M8 + CAM1 45° (nhiễu nhiệt & phản xạ)
│   ├── Experiment_Notes_Optimization.md  # Sổ ghi chép & tổng hợp kết quả 4 kịch bản thực nghiệm
│   └── Mission_Hill_Stage2_*.plan        # Các file nhiệm vụ QGroundControl (KB1 -> KB4)
├── Simulation_Strict_2Stage/             # Mô phỏng cơ sở trên mặt dốc phẳng 20° + bài toán năng lượng
│   ├── switch_stage.sh                   # Chuyển đổi thông số vật lý UAV 5.0 kg <-> 6.0 kg trong PX4 Gazebo
│   ├── Energy_Budget_100Seeds.m          # Tính toán thời lượng pin 6S/3S & biên an toàn dòng ESC/PDB
│   └── Benchmark_OLS_vs_RANSAC.m         # So sánh thuật toán OLS vs RANSAC lọc vật cản
├── UAV_Wiring_Studio.html                # Phần mềm thiết kế sơ đồ đấu nối tương tác (26 linh kiện, ERC, 4K)
├── SoDo_ChanCam_Fritzing_UAV.html        # Sơ đồ chân cắm Fritzing chi tiết từng dây (2 trang)
└── Photo_Wiring_Builder.html             # Công cụ đi dây trực tiếp trên ảnh linh kiện thật
```

---

## 3. Hướng dẫn chạy mô phỏng (Ubuntu 22.04 WSL2 + PX4 v1.15 SITL + Gazebo Sim + QGC)

### Yêu cầu môi trường
- Ubuntu 22.04 (WSL2) đã cài `PX4-Autopilot` (v1.15), Gazebo Sim (Harmonic/Garden), Python 3 (`numpy`, `matplotlib`, `pymavlink`), QGroundControl, MATLAB.

### Bước 1 — Cài đặt World đồi cong 3D & cấu hình UAV (chạy 1 lần)
```bash
bash "Simulation_Realistic_Hill_100Seeds/setup_realistic_hill_world.sh"
```

### Bước 2 — Chạy Giai đoạn 1 (UAV 5.0 kg khảo sát LiDAR + Local RANSAC + Tự hạ cánh ArUco)
```bash
# Tab 1:
bash "Simulation_Strict_2Stage/switch_stage.sh" 1
cd ~/PX4-Autopilot && PX4_GZ_WORLD=realistic_hill make px4_sitl gz_x500

# Tab 2:
cd Simulation_Realistic_Hill_100Seeds
python3 -s Run_Hill_Stage1_LocalRANSAC.py
```
Nạp `Mission_Hill_Stage1_Survey.plan` vào QGroundControl → **Start Mission**. Sau khi UAV tự hạ cánh vào tâm thảm ArUco `(0, 0)`, đóng cửa sổ Live 3D để xuất `hill_100seeds_targets.csv`.

### Bước 3 — Chạy Giai đoạn 2 (UAV 6.0 kg gieo 102 hạt — Kịch bản tối ưu KB3)
```bash
# Tab 1:
bash "Simulation_Strict_2Stage/switch_stage.sh" 2
cd ~/PX4-Autopilot && PX4_GZ_WORLD=realistic_hill make px4_sitl gz_x500
```
Tại dấu nhắc `pxh>`:
```bash
param set EKF2_RNG_CTRL 1
param set EKF2_RNG_A_HMAX 3.0
param set NAV_ACC_RAD 0.15
param set SIM_BAT_DRAIN 770
```
```bash
# Tab 2 (KB3: Xoay nòng 90° + Bù tọa độ pháp tuyến):
cd Simulation_Realistic_Hill_100Seeds
python3 -s Run_Hill_Stage2_100Seeds_6kg.py --case KB3_opt --compensate

# Hoặc KB4 (Đối chứng khóa nòng α = 0°):
python3 -s Run_Hill_Stage2_100Seeds_6kg.py --case KB4_noservo --no-servo
```
Nạp `Mission_Hill_Stage2_KB3_Optimal_Comp.plan` (hoặc `KB4_NoServo.plan`) vào QGroundControl → **Start Mission**.

### Bước 4 — Phân tích & So sánh trên MATLAB
- Chạy `Simulation_Realistic_Hill_100Seeds/Analyze_Hill_100Seeds_MATLAB.m` để xem 6 biểu đồ chi tiết 1 lượt bay.
- Chạy `Simulation_Realistic_Hill_100Seeds/Compare_All_Scenarios_MATLAB.m` để so sánh toàn diện 4 kịch bản (`KB1 → KB4`) và đối chiếu mô hình cơ học đất Poncelet.
