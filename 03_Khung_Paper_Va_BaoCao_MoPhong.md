# KHUNG BÀI BÁO KHOA HỌC (RESEARCH PAPER) & BÁO CÁO CAPSTONE / SVNCKH
**Đề tài:** *Hệ thống UAV tự hành 2 giai đoạn khảo sát địa hình dốc (Local RANSAC DEM), tránh vật cản chủ động và gieo bắn hạt giống bù góc pháp tuyến*  
**Nền tảng phần cứng thực tế:** Pixhawk 4 Mini (PX4) + NVIDIA Jetson Nano (P3450) + ESP32 (Nguồn kép 6S/3S cách ly)  
**Tài liệu đối chiếu chuẩn quốc tế:** Melita, C. D., Guastella, D. C., Cantelli, L., Di Marco, G., Minio, I., & Muscato, G. (2020). *Low-Altitude Terrain-Following Flight Planning for Multirotors*. **Drones**, 4(2), 26. `doi:10.3390/drones4020026`.

---

## 1. Tóm tắt đóng góp mới (Key Contributions — dùng cho Abstract & Section 1)
So với phương pháp bay bám địa hình độ cao thấp từ DSM có sẵn của Melita et al. (*Drones* 2020), nghiên cứu này giải quyết trực tiếp 2 hạn chế mà tác giả đã chỉ ra ở Section 10 (*cần cảm biến đo khoảng cách + tránh vật cản cục bộ*) và mở rộng sang bài toán **canh tác chính xác chủ động**:
1. **Quy trình 2 giai đoạn tự chủ (Two-Stage Autonomous Pipeline):** GĐ 1 (UAV 5.0 kg) tự quét TF-Luna LiDAR + **Local RANSAC** dựng mô hình số độ cao (DEM), tách vật cản mặt đất (*Outliers*) và ước lượng độ dốc cục bộ $\beta_i$ (`MAE = 3.16°`), kết thúc bằng hạ cánh chính xác ArUco (`7.0 cm`).
2. **Cơ cấu bắn hạt thích nghi bù góc pháp tuyến & hiệu chuẩn Lever-arm:** GĐ 2 (UAV 6.0 kg) xoay nòng bắn theo góc $\alpha_i = \beta_i$, bù sai lệch hình học cảm biến–miệng nòng (*Lever-arm calibration*, $\Delta z = 19\text{–}24\text{ cm}$), đảm bảo viên nang hạt giống 10 mm cắm sâu ổn định vào vùng nảy mầm tối ưu (`2.0–3.5 cm`) theo mô hình Poncelet và kiểm chứng điều tốc bánh đà $v_0(R_s)$ trên 3 loại đất rừng (`0.35–1.10 MPa`, dốc `0°–35°`).
3. **Tránh vật cản cục bộ real-time & chuyển giao 1-to-1 SITL → Jetson Nano:** Hợp nhất Bayesian giữa **RPLiDAR A1M8** và **Camera 45°** kết hợp điều khiển APF/VFH né 3 thân cây cao `16 m` với khoảng cách an toàn $d_{\min} = 1.45\text{ m}$; sử dụng kiến trúc chuyển giao đồng nhất 1-to-1 mã nguồn Python MAVLink từ PX4 SITL/Gazebo sang **Jetson Nano + Pixhawk 4 Mini + ESP32**.

---

## 2. Cơ sở phương pháp luận (Section 2–3: Methodology)

### 2.1. Khung kết nối Đa Vật Lý (Multi-Physics Digital Twin) & Kiến trúc 1-to-1
* **Liên kết 4 lớp mô phỏng (Multi-Physics Coupling):**
  1. **ANSYS Topology Optimization (Khung UAV):** Tối ưu khối lượng chịu tải 6.0 kg + lực giật `11.6 N` → xuất khối lượng & tensor quán tính thật ($m, I_{xx}, I_{yy}, I_{zz}$) cho PX4/Gazebo.
  2. **ANSYS CFD (Khung + 4 cánh quạt → Hạt 10 mm):** Mô phỏng trường dòng khí *Rotor Downwash* 3D xung quanh khung & miệng nòng → xác thực & hiệu chỉnh mô hình *Downwash* ảnh hưởng đến quỹ đạo viên nang 10 mm.
  3. **DEM (Discrete Element Method — Va chạm hạt 10 mm & đất):** Mô phỏng vi mô xuyên đất góc $90^\circ$ vs. chạm xiên → hiệu chuẩn tham số đất $C_s, R_s$ và kiểm chứng mô hình giải tích **Poncelet**.
  4. **PX4 SITL + Gazebo + QGC + MATLAB:** Nhập toàn bộ tham số vật lý trên để tối ưu nhiệm vụ toàn cục (KB1–KB5 Pareto, gió `3.5 m/s`, né 3 cây cao `16 m`) rồi chuyển giao 1-to-1 sang phần cứng thật.
* **Kiến trúc chuyển giao 1-to-1 (SITL → Thực tế):** Tham chiếu cặp sơ đồ `SoDo_KienTruc_SITL_vs_ThucTe_Jetson.html` (xuất PNG 300 DPI).
  * **Mô phỏng SITL:** `Python Companion` ↔ `MAVLink UDP :14540` ↔ `PX4 SITL` ↔ `Gazebo 3D (STL thật 5.0/6.0 kg)` ↔ `QGroundControl + MATLAB`.
  * **Thực tế (On-Field):** Giữ nguyên script Python đưa lên **NVIDIA Jetson Nano (P3450)** nối **Pixhawk 4 Mini** qua `MAVLink Serial (UART)` và **ESP32** điều khiển 2× Servo MG996R + 2× Motor X2216/ESC 40A trên Bus 3S cách ly; GCS giám sát qua Telemetry `433/915 MHz`, `SSH Wi-Fi` và `FPV 5.8 GHz`.

### 2.1b. Cơ chế phân hạt định lượng & Chống kẹt hạt chủ động (Anti-Jamming trên ESP32)
* **Thiết kế cơ khí chống kẹt:** Rãnh bánh phân hạt có khe hở chuẩn `10.8–11.2 mm` cho viên nang `10 mm`, mép dẫn vát 45° kèm gạt mềm gạt hạt dư để mỗi rãnh chỉ nạp đúng **1 hạt**.
* **Điều khiển chống kẹt vòng kín (ESP32 + Cảm biến IR đếm hạt ở cổ nòng):**
  * Khi Servo MG996R #1 xoay 1 bước thả hạt, cảm biến IR kiểm tra xung hạt đi qua trong cửa sổ `350 ms`.
  * Nếu phát hiện kẹt / không có hạt rơi: ESP32 tự động kích hoạt chu trình **Auto-Unjam Oscillation** (lùi `-20°` → tiến `+25°`, tối đa 2 lần), đồng thời báo trạng thái về Jetson Nano & RunCam/FPV giám sát trực tiếp.

### 2.2. Dựng DEM & ước lượng độ dốc cục bộ (Local RANSAC — GĐ 1)
* Hiệu chuẩn cao độ mặt đất từ cảm biến TF-Luna (`Z = -0.050 m` so với `base_link`):
  $$Z_{\text{ground}} = Z_{\text{UAV}} - \Delta z_{\text{base}\to\text{tfluna}} - d_{\text{TF-Luna}}$$
* Với mỗi điểm lưới gieo $(x_i, y_i)$, chọn lân cận bán kính cục bộ, áp dụng **RANSAC** khớp mặt phẳng $z = a x + b y + c$ để tách *Inliers* (mặt đất) khỏi *Outliers* (đá tảng, tán cây) và tính độ dốc cục bộ:
  $$\beta_i = \arctan\left(\sqrt{a^2 + b^2}\right)$$

### 2.3. Hiệu chuẩn Lever-arm (TF-Luna ↔ Miệng nòng) & Mô hình đạn đạo Poncelet (GĐ 2)
* Vị trí miệng nòng khi xoay góc $\alpha_i$ (trục Servo ở $Z = -0.1206\text{ m}$, chiều dài đầu nòng $L_{\text{noz}} = 0.1194\text{ m}$):
  $$\Delta x_{\text{noz}}(\alpha_i) = L_{\text{noz}} \sin\alpha_i, \quad \Delta z_{\text{base}\to\text{noz}}(\alpha_i) = 0.1206 + 0.1194\cos\alpha_i$$
  $$H_{\text{nozzle}} = \text{AGL}_{\text{TF-Luna}} - \left(\Delta z_{\text{base}\to\text{noz}}(\alpha_i) - 0.050\right)$$
* Cao độ bay mục tiêu để miệng nòng cách mặt đất đúng `7.00 m`: $Z_{\text{UAV}} = Z_{\text{ground}} + 7.00 + \Delta z_{\text{base}\to\text{noz}}(\beta_i)$.
* **Mô hình xuyên đất Poncelet** (viên nang đầu nhọn $D = 10\text{ mm}$, $m = 3.0\text{ g}$, $v_0 = 38.8\text{ m/s}$):
  $$d_{\text{pen}} = \frac{m}{C_s \rho_s A} \ln\left(1 + \frac{C_s \rho_s v_n^2}{2 R_s}\right)$$

### 2.4. Rotor Downwash & Tránh vật cản chủ động (A1M8 + Camera 45°)
* **Rotor Downwash (chuẩn Sec. 6.1, Drones 2020):** Cánh quạt 15" ($D_r = 0.381\text{ m}$), UAV 6.0 kg → vận tốc cảm ứng $v_h = \sqrt{T_1/(2\rho A_r)} \approx 7.26\text{ m/s}$, luồng khí triệt tiêu (`< 1 m/s`) ở $z = 2.64\text{ m} \ll H_{\text{shoot}} = 7.0\text{ m}$ → hoàn toàn miễn nhiễm *Ground Effect*.
* **Hợp nhất cảm biến & APF/VFH:** Trọng số nghịch đảo phương sai giữa RPLiDAR A1M8 và Camera 45° + lọc mượt EMA + lực đẩy né ngang *chattering-free* khi khoảng cách $< 4.6\text{ m}$.

---

## 3. Quy trình thực nghiệm & Bảng kết quả tổng hợp (Section 4: Experimental Results)

### Bảng 1. Tổng hợp chỉ số định lượng (Cập nhật số mới sau khi chạy lại Lever-arm nếu có thay đổi nhỏ)
| Nhóm thực nghiệm | Chỉ tiêu đánh giá | Kết quả đạt được | Chuẩn mục tiêu / Đối chiếu *Drones* 2020 |
| :--- | :--- | :--- | :--- |
| **GĐ 1 (UAV 5.0 kg, Lever-arm)** | Thời gian bay / Pin 6S còn | `1.93 phút` / `88.2%` | An toàn > 20% |
| | Sai số DEM (Inliers) / Độ dốc RANSAC | `RMSE = 31.5 cm` / **`MAE = 2.97°`** | Đạt chuẩn `< 3°` ước lượng góc bắn |
| | Cross-track Error (2D) | `Mean = 0.10 m`, `RMSE = 0.14 m`, `Max = 0.46 m` (`95.0% ≤ 0.30 m`) | Tốt hơn *Drones* 2020 (`Max 0.84–1.37 m`) |
| | Sai số hạ cánh ArUco | `11.4 cm` | Đạt chuẩn `< 15 cm` |
| **GĐ 2 — Proposed (0 m/s, Lever-arm)** | Tỉ lệ bắn hạt hợp lệ | **`104 / 104 hạt`** (`100%`), khóa `6/6` vật cản | ≥ 100 hạt / chuyến |
| | Sai số bám điểm hover UAV (`Err XY`) | `0.08 m` (`8.0 cm`) | Đạt chuẩn `≤ 20 cm` |
| | Cross-track Error (chuẩn *Drones* 2020) | **`Mean = 0.07 m`**, `RMSE = 0.15 m`, **`97.6% ≤ 0.20 m`** (`98.6% ≤ 0.30 m`) | Vượt trội so với *Drones* 2020 |
| | Độ ăn sâu Poncelet (Có xoay vs. Không xoay) | **`3.00 cm`** (`100%` tối ưu) vs. `2.57 cm` | Vùng tối ưu `2.0–3.5 cm` |
| **GĐ 2 — Gió thật `3.5 m/s`** | `Err XY` / `CTE ≤ 0.20 m` / Poncelet | `8.0 cm` / **`98.0%`** / `2.99 cm` | Giữ nguyên độ chính xác dưới gió giật |
| | Tiêu hao Pin 6S (0 m/s vs. 3.5 m/s) | `17.8%` → `13.1%` (tốn thêm `~4.7%` chống gió) | Cơ sở chọn cấu hình Pareto KB5 |
| **Độ bền vững (3 đất / 35°)** | Điều tốc bánh đà thích nghi $v_0(R_s)$ | `23.8 / 34.9 / 47.6 m/s` → hội tụ phẳng `2.75 cm` | Đạt `100%` trên dải dốc `0°–35°` |
| **Né 3 cây cao 16 m (Gazebo)** | Khoảng cách an toàn nhỏ nhất $d_{\min}$ | **`1.45 m`** (trên ngưỡng nguy hiểm `1.0 m`) | Giải quyết *Future Work* của *Drones* 2020 |

---

## 4. Đối chiếu Mô phỏng vs. Thực tế (Sim-to-Real Validation — Pixhawk 4 Mini thật)
* Trong quá trình kiểm chứng phần cứng thật trên nguyên mẫu UAV (Pixhawk 4 Mini PX4 `1.17.0`, Pin 6S `24.5V`, GPS M8N, RPLiDAR A1M8), nhóm phát hiện **2 hiệu ứng thực tế mà Gazebo/SITL không mô phỏng** (do Gazebo không tính trường điện từ EMI và che chắn sóng RF):
  1. **Nhiễu từ dòng tải 6S lên la bàn trong (`MAG0`):** Khi kéo ga không cánh, `MAG0` nội bộ (`XOFF = 0.645 gauss`) bị kéo lệch **`17°`** (`58° → 41°`). Sau khi tắt `MAG0` (`CAL_MAG0_PRIO = Disabled`) và chỉ dùng la bàn ngoài `MAG1`, độ lệch giảm ngay hơn 2.5 lần xuống **`7°`**, đồng thời định hướng nâng cột GPS cao `12–15 cm` vượt trên động cơ nam châm A1M8.
  2. **Độ trôi GPS tự nhiên & cân bằng PID:** GPS M8N đạt `14–16` vệ tinh (`HDOP = 0.6–0.7`) với dao động tự nhiên `0.1–0.6 m`; sau khi hiệu chuẩn `Level Horizon` (`roll = -0.08°`, `pitch = -0.03°`), kiểm tra MAVLink Inspector xác nhận `RC_CHANNELS = 1500` và `SERVO_OUTPUT_RAW` cân bằng tuyệt đối (`~1220 µs`), sẵn sàng cho bước thử nghiệm trên khung test và bay thực địa.

---

## 5. Danh mục 6 cụm hình chính cần chèn vào Paper / Capstone
1. **Hình 1:** Kiến trúc SITL vs. Thực tế (`SoDo_KienTruc_SITL_vs_ThucTe_Jetson.html` → PNG 300 DPI).
2. **Hình 2:** GĐ 1 — Local RANSAC DEM & Cross-track Error (`Analyze_Stage1_LocalRANSAC_MATLAB.m`).
3. **Hình 3:** GĐ 2 — Quỹ đạo 3D, góc Servo $\alpha_i = \beta_i$, Cross-track Error & Histogram (`Analyze_Hill_100Seeds_MATLAB.m`).
4. **Hình 4:** Đối chứng độ ăn sâu Poncelet & Độ bền vững 3 loại đất + dốc 35° (`Evaluate_Soil_Slope_Robustness_MATLAB.m`).
5. **Hình 5:** Phân tích Rotor Downwash / Gió ngang MATLAB (`Evaluate_Downwash_Wind_Ballistics_MATLAB.m`) & Chống gió thật 3.5 m/s trong Gazebo (`Compare_Wind_vs_NoWind_MATLAB.m`).
6. **Hình 6:** Tránh 3 thân cây cao 16 m real-time bằng A1M8 + Camera 45° (`Analyze_Obstacle_Avoidance_MATLAB.m`).

---

## 5. Tài liệu tham khảo chuẩn (BibTeX)
```bibtex
@article{melita2020low,
  title={Low-Altitude Terrain-Following Flight Planning for Multirotors},
  author={Melita, Carmelo Donato and Guastella, Dario Calogero and Cantelli, Luciano and Di Marco, Giuseppe and Minio, Irene and Muscato, Giovanni},
  journal={Drones},
  volume={4},
  number={2},
  pages={26},
  year={2020},
  publisher={MDPI},
  doi={10.3390/drones4020026}
}
```
