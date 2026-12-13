<div align="center">

| TRƯỜNG ĐẠI HỌC BÁCH KHOA<br>**KHOA CƠ KHÍ** | CỘNG HÒA XÃ HỘI CHỦ NGHĨA VIỆT NAM<br>**Độc lập - Tự do - Hạnh phúc** |
| :---: | :---: |

---

# ĐỀ XUẤT ĐỀ TÀI
## SINH VIÊN NGHIÊN CỨU KHOA HỌC
### NĂM HỌC 2025 – 2026

</div>

---

**1. Tên đề tài:**  
**Nghiên cứu, thiết kế và mô phỏng hệ thống UAV bắn hạt giống Keo lá tràm (*Acacia auriculiformis*) tự động tích hợp cơ chế bù góc nghiêng địa hình phục vụ trồng rừng đồi dốc**

**2. Họ và tên, lớp, khoa, email và điện thoại của sinh viên chịu trách nhiệm chính:**
* Họ và tên: `[Họ và tên Chủ nhiệm đề tài]`
* Lớp: `[Lớp]`
* Khoa: Cơ khí
* Email: `[Mã SV]@sv1.dut.udn.vn`
* SĐT: `[Số điện thoại]`

**3. Các thành viên tham gia:**
* Họ và tên: `[Họ và tên Thành viên 1 – Chủ nhiệm]` — Lớp: `[Lớp]`
* Họ và tên: `[Họ và tên Thành viên 2]` — Lớp: `[Lớp]`
* Họ và tên: `[Họ và tên Thành viên 3]` — Lớp: `[Lớp]`

**4. Giảng viên hướng dẫn:** `[Học hàm, học vị. Họ và tên GVHD]`

---

**5. Tính cấp thiết:**

Việt Nam có diện tích đất đồi núi chiếm hơn 3/4 lãnh thổ, trong đó khu vực miền Trung và Tây Nguyên thường xuyên chịu tác động nặng nề của xói mòn, sạt lở và suy giảm độ che phủ rừng. Trong các loài cây trồng rừng phòng hộ và sản xuất chủ lực, Keo lá tràm (*Acacia auriculiformis*) được ưu tiên rộng rãi nhờ khả năng sinh trưởng nhanh và cải tạo đất tốt. Tuy nhiên, phương pháp trồng rừng thủ công hiện nay trên các sườn đồi có độ dốc từ $15^\circ$ đến $30^\circ$ đòi hỏi chi phí nhân công cao, tiến độ chậm và tiềm ẩn nhiều rủi ro mất an toàn lao động.

Những năm gần đây, công nghệ thiết bị bay không người lái (UAV/Drone) đã được ứng dụng mạnh mẽ trong nông lâm nghiệp chính xác để hỗ trợ rải hạt giống trên diện rộng. Tuy vậy, phần lớn các hệ thống UAV gieo hạt hiện có trên thế giới và tại Việt Nam chỉ sử dụng phương pháp thả rơi tự do hoặc văng ly tâm theo phương thẳng đứng. Phương pháp này tồn tại hai hạn chế lớn khi triển khai trên địa hình đồi núi dốc: thứ nhất, hạt giống có khối lượng nhỏ dễ bị luồng gió đập xuống từ cánh quạt (rotor downwash) và gió ngang thổi lệch xa khỏi vị trí mục tiêu; thứ hai, khi hạt rơi thẳng đứng xuống bề mặt đất nghiêng góc $\beta$, thành phần động năng pháp tuyến bị suy giảm theo quy luật $\cos^2\beta$, khiến viên hạt bị trượt nảy trên mặt dốc thay vì cắm sâu xuống tầng đất ẩm (tại độ dốc $\beta = 30^\circ$, độ sâu xuyên đất giảm tới $25\%$, không đạt độ sâu yêu cầu $D \ge 2,0\text{ cm}$ để chống rửa trôi và chim, kiến ăn hạt).

Điểm khác biệt và là tính mới cốt lõi của nghiên cứu này nằm ở việc đề xuất **quy trình vận hành hai giai đoạn** kết hợp **cơ cấu phóng hạt tốc độ cao bằng hai bánh đà (dual-flywheel) có khả năng bù góc nghiêng địa hình chủ động ($\alpha_i = \beta_i$)**. Ở Giai đoạn 1, UAV bay khảo sát không tải nhằm thu thập đồng bộ dữ liệu địa hình (TF-Luna LiDAR, GPS, RPLIDAR A1M8) và ảnh bề mặt (Camera CSI IMX219), kết hợp thị giác máy tính (YOLOv8) để phân loại đất trống và dựng bản đồ độ dốc 3D (DEM), từ đó tính toán chính xác độ cao làm việc ($H = 7\text{ m}$) và góc nghiêng $\beta_i$ tại từng điểm mục tiêu. Ở Giai đoạn 2, UAV lắp cơ cấu bắn, bay bám địa hình theo tệp nhiệm vụ `Shooting_Mission.csv`, tự động xoay nòng súng theo góc bù $\alpha_i = \beta_i$ để phóng viên hạt bọc (Seed Ball, $d_s = 10\text{ mm}, m_s = 3\text{ g}$) với vận tốc đầu nòng $V_{\text{launch}} = 22\text{ m/s}$ vuông góc hoàn toàn với mặt đất nghiêng.

Trong bối cảnh chuyển đổi số nông lâm nghiệp và mục tiêu phát triển bền vững, việc làm chủ công nghệ thiết kế, mô phỏng liên hoàn (CFD – Va chạm FEM – Điều khiển SITL Gazebo/PX4/MATLAB) và chế tạo nguyên mẫu UAV gieo hạt thích nghi địa hình dốc không chỉ có ý nghĩa khoa học thiết thực trong lĩnh vực cơ điện tử – hàng không không người lái, mà còn mở ra giải pháp kỹ thuật khả thi, chi phí hợp lý cho công tác phục hồi rừng tại khu vực miền Trung Việt Nam.

---

**6. Mục tiêu:**
* Xây dựng cơ sở lý thuyết tính toán toàn diện cho hệ thống UAV bắn hạt giống trên địa hình đồi dốc ($\beta \in [0^\circ, 30^\circ]$) dựa trên tiêu chuẩn đất Feralit đỏ vàng (**TCVN 9362:2012**) và tiêu chuẩn hạt giống Keo lá tràm (**TCVN 14289:2024**).
* Thiết lập và thực hiện chuỗi 03 bài toán mô phỏng kiểm chứng:
  1. Mô phỏng khí động học CFD (ANSYS Fluent MRF + DPM) đánh giá ảnh hưởng của trường gió cánh quạt và gió ngang đến vận tốc chạm đất ($V_{\text{impact}} \approx 24,93\text{ m/s}$) và độ lệch quỹ đạo hạt ($\Delta x < 6\text{ cm}$).
  2. Mô phỏng va chạm đàn-dẻo Hạt – Đất (ANSYS Explicit Dynamics) trên 03 kịch bản độ ẩm đất rừng, chứng minh thuật toán bù góc ($\alpha = \beta$) giúp đạt độ sâu xuyên đất $D \ge 2,0\text{ cm}$ mà vỏ viên hạt không bị phá hủy ($\sigma_{\max} < 2,2\text{ MPa}$).
  3. Mô phỏng điều khiển hệ thống vòng kín SITL (Gazebo Sim + PX4 + ROS 2 + MATLAB) cho quy trình 2 giai đoạn, xuất bản đồ DEM 3D, tệp nhiệm vụ `Shooting_Mission.csv` và đồ thị đáp ứng bám độ cao $H(t)$, góc servo $\alpha(t)$, độ ổn định sau xung giật $\Delta\phi(t)$.
* Chế tạo, tích hợp và thử nghiệm nguyên mẫu khung bay thực tế (Pixhawk 4 Mini, 4× X3115 900KV, nguồn kép 6S/3S cách ly, Jetson Nano, ESP32) kết hợp thực nghiệm kiểm chứng cơ cấu bắn.

---

**7. Phương pháp nghiên cứu:**

**a. Phương pháp phân tích và tổng hợp lý thuyết:**
* Tổng hợp các nghiên cứu trong và ngoài nước về công nghệ UAV trồng rừng, cơ cấu phóng bánh đà, mô hình xuyên đất thực nghiệm của Young (1997) và tiêu chuẩn cơ học đất/lâm nghiệp Việt Nam (**TCVN 9362:2012**, **TCVN 14289:2024**, **ASABE EP542.1**).
* Áp dụng động lực học 6-DOF Newton–Euler, lý thuyết đĩa quay (Actuator Disk), tiếp xúc Hertz và bảo toàn xung lượng để tính chọn động cơ bay, ESC, pin nguồn kép, kích thước bánh đà và đánh giá lực giật bắn ($F_{\text{recoil}} \approx 152,8\text{ N}$).

**b. Phương pháp mô phỏng số và thực nghiệm:**
* **Mô phỏng CFD:** Sử dụng ANSYS Fluent với vùng quay MRF ($6150\text{ RPM}$), mô hình rối Realizable $k\text{-}\varepsilon$ và pha rời rạc DPM để theo vết quỹ đạo hạt giống.
* **Mô phỏng va chạm (FEM):** Sử dụng ANSYS Explicit Dynamics với mô hình vật liệu đất Mohr–Coulomb / Drucker–Prager để so sánh độ sâu cắm đất giữa trường hợp không bù góc ($\alpha = 0^\circ$) và có bù góc ($\alpha = \beta$).
* **Mô phỏng điều khiển SITL:** Sử dụng PX4 Autopilot, Ignition Gazebo, cầu nối ROS 2 (`MicroXRCEAgent`, `ros_gz_bridge`) và MATLAB để kiểm chứng quy trình 2 giai đoạn và bộ điều khiển góc Servo.
* **Thực nghiệm phần cứng:** Lắp ráp khung bay Quadrotor X-Frame, hiệu chuẩn trên QGroundControl (đo áp/dòng 264A qua Matek PDB-HEX, hiệu chuẩn ESC, Level Horizon, Radio Futaba T6K), tiến hành bay treo buộc dây (Tethered Hover Test) và thử nghiệm bắn viên hạt bọc vào khay đất rừng thực tế để đối chiếu kết quả mô phỏng.

---

**8. Nội dung nghiên cứu:**
* **Nội dung 1:** Tổng quan tình hình nghiên cứu, xác lập thông số đầu vào đất – hạt theo TCVN và cơ sở lý thuyết tính toán hệ thống UAV bắn hạt giống 2 giai đoạn.
* **Nội dung 2:** Thiết kế kết cấu cơ khí – điện tử và thực hiện mô phỏng khí động học CFD (ANSYS Fluent) kết hợp mô phỏng va chạm Hạt – Đất (ANSYS Explicit Dynamics) trên 03 kịch bản đất rừng.
* **Nội dung 3:** Xây dựng hệ thống mô phỏng điều khiển SITL (Gazebo – PX4 – ROS 2 – MATLAB) và tích hợp thuật toán phân loại bề mặt AI YOLOv8, bù góc nghiêng $\alpha_i = \beta_i$.
* **Nội dung 4:** Chế tạo nguyên mẫu UAV nguồn kép cách ly, thử nghiệm bay treo – kiểm chứng cơ cấu bắn thực tế, đánh giá sai số và hoàn thiện báo cáo tổng kết.

---

**9. Sản phẩm, thông số kỹ thuật và kết quả dự kiến:**
* **Sản phẩm:**
  * `+` 01 nguyên mẫu khung bay UAV Quadrotor X-Frame tích hợp cơ cấu bắn hạt 2 bánh đà có bù góc nghiêng ($\alpha \in [0^\circ, 30^\circ]$), nguồn kép 6S/3S độc lập.
  * `+` 01 bộ chương trình mô phỏng liên hoàn (file ANSYS Fluent CFD, ANSYS Explicit Dynamics, mô hình Gazebo SDF, kịch bản MATLAB ROS 2 xuất `Shooting_Mission.csv`).
  * `+` 01 báo cáo tổng kết đề tài SVNCKH kèm bộ đồ thị, bản vẽ thiết kế và video thực nghiệm.
  * `+` 01 bài báo khoa học dự kiến gửi đăng tạp chí khoa học chuyên ngành / kỷ yếu hội nghị khoa học uy tín (hoặc Tạp chí Khoa học và Công nghệ – Đại học Đà Nẵng / hội nghị quốc tế IEEE).
* **Thông số kỹ thuật dự kiến:**
  * Khối lượng cất cánh toàn tải: $M_0 \approx 5,25\text{ kg}$ (tỉ số lực đẩy/trọng lượng $\text{T/W} > 2,1$); thời gian bay: $15 - 19\text{ phút}$.
  * Độ cao làm việc: $H = 7,0\text{ m} \pm 0,2\text{ m}$; góc bù địa hình: $\alpha = \beta \in [0^\circ, 30^\circ]$.
  * Vận tốc phóng đầu nòng: $V_{\text{launch}} = 22,0\text{ m/s}$; độ lệch gió ngang: $\Delta x < 6\text{ cm}$; độ sâu xuyên đất: $D \ge 2,0\text{ cm}$ trên nền đất ẩm vừa.

---

**10. Thời gian nghiên cứu:** `10 tháng`, bắt đầu từ tháng `02/2026` đến tháng `12/2026` *(hoặc điều chỉnh theo đợt nộp của Khoa)*.

<br>

| **Giảng viên hướng dẫn**<br>*(Ký và ghi rõ họ tên)* | **Đà Nẵng, ngày ... tháng ... năm 2026**<br>**Sinh viên chịu trách nhiệm chính**<br>*(Ký và ghi rõ họ tên)* |
| :---: | :---: |
| <br><br><br>`[Họ và tên GVHD]` | <br><br><br>`[Họ và tên Chủ nhiệm đề tài]` |
