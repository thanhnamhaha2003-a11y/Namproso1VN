# Sổ Ghi Chép Thử Nghiệm & Tối Ưu Hóa Mô Phỏng (102 Hạt Trên Đồi Cong 3D)

**Mục tiêu:** Chạy đối chứng 5 kịch bản mô phỏng trên cùng địa hình đồi cong 3D (`5.8° → 26.3°`), cùng UAV `6.0 kg`, cùng cặp pin `2 × 5300 mAh = 10,600 mAh 6S 75C` (`I_hover ≈ 49.5 A`, giới hạn an toàn 80% = `10.28 phút`), sử dụng **viên nang hạt giống đầu nhọn Phương án A (`D = 10 mm × L = 24 mm`, `m = 3.0 g`, `V0 = 38.8 m/s`, độ xuyên Poncelet `~2.98 cm ≥ 2.0 cm`)** để chọn ra **1 cấu hình đầu ra tối ưu nhất (`KB5_pareto`)** triển khai thực tế.

---

## 1. Công thức bù tọa độ đón bắn pháp tuyến (cho KB3)
- **Khi KHÔNG xoay nòng (`α = 0°`, bắn thẳng đứng xuống — KB4):**
  `X_UAV = X_target`, `Z_UAV = Z_ground + 7.0 m` → **Không cần bù góc** ($\tan 0^\circ = 0$).
- **Khi CÓ xoay nòng (`α_i = β_i`, bắn vuông góc 90° vào sườn đồi — KB3):**
  Để hạt giống bắn nghiêng góc $\beta_i$ từ cự ly pháp tuyến $L = 7.0\text{ m}$ cắm **trúng tâm** $(X_t, Y_t, Z_t)$ mà không bị lệch lên đỉnh đồi:
  $$X_{\text{UAV}} = X_t - L\sin\beta_i, \qquad Y_{\text{UAV}} = Y_t, \qquad Z_{\text{UAV}} = Z_t + L\cos\beta_i$$

---

## 2. Danh sách 4 kịch bản mô phỏng & trạng thái dữ liệu

| Mã KB | Mô tả cấu hình | File Mission QGC | Lệnh chạy Tab 2 (Ubuntu) | File Log đã lưu | Trạng thái |
| :--- | :--- | :--- | :--- | :--- | :---: |
| **KB1** | Chậm kỹ (`3.5 m/s`, `hold 1.5s`), có xoay, chưa bù góc | `Mission_Hill_Stage2_100Seeds.plan` | *(Đã chạy xong)* | `log_KB1_slow.csv`, `shots_KB1_slow.csv` | ✅ Đã có (`13.97 ph` — thiếu pin!) |
| **KB2** | Nhanh (`4.5 m/s`, `hold 0.8s`), có xoay, chưa bù góc | `Mission_Hill_Stage2_KB2_Optimal.plan` | *(Đã chạy xong)* | `log_KB2_nocomp.csv`, `shots_KB2_nocomp.csv` | ✅ Đã có (`8.67 ph`, dư `32.5%` pin, hạt lệch lên dốc) |
| **KB3** | **TỐI ƯU CHỐT:** Nhanh (`4.5 m/s`, `hold 0.8s`), **Xoay 90° + Bù tọa độ pháp tuyến** | `Mission_Hill_Stage2_KB3_Optimal_Comp.plan` | `python3 -s Run_Hill_Stage2_100Seeds_6kg.py --case KB3_opt --compensate` | `log_KB3_opt.csv`, `shots_KB3_opt.csv` | ⏳ Chạy tiếp |
| **KB4** | **ĐỐI CHỨNG:** Nhanh (`4.5 m/s`, `hold 1.0s`, `15cm`), **Khóa nòng `α = 0°` (không xoay, không bù)** | `Mission_Hill_Stage2_KB4_NoServo.plan` | `python3 -s Run_Hill_Stage2_100Seeds_6kg.py --case KB4_noservo --no-servo` | `log_KB4_noservo.csv`, `shots_KB4_noservo.csv` | ✅ Đã có (`102/102` hạt, lệch `15.7 cm`, độ sâu `2.23 cm`, pin `4.9%`) |
| **KB5** | **CHỐT PARETO:** Nhanh (`4.5 m/s`, `hold 0.8s`, `NAV_ACC_RAD=0.30m`), **Xoay 90° + Bù tọa độ pháp tuyến** | `Mission_Hill_Stage2_KB5_Pareto.plan` | `python3 -s Run_Hill_Stage2_100Seeds_6kg.py --case KB5_pareto --compensate` | `log_KB5_pareto.csv`, `shots_KB5_pareto.csv` | ⏳ Chạy chốt (`102/102` hạt + Pin `> 25%`!) |

---

## 3. Tiêu chí chốt cấu hình tối ưu nhất (trên MATLAB)
Sau khi chạy xong **KB3** và **KB4**, mở file **`Compare_All_Scenarios_MATLAB.m`** trên MATLAB và bấm **Run** để xuất:
1. Bảng so sánh 4 kịch bản theo 4 tiêu chí: **Thời gian bay (phút)**, **Pin 6S còn lại (≥ 20%)**, **Sai số điểm rơi hạt (cm)**, **Độ ăn sâu đất (2.0–3.5 cm)**.
2. Biểu đồ đối chiếu trực tiếp **KB3 thực chạy (Xoay 90° + Bù góc)** vs **KB4 thực chạy (Khóa nòng 0°)** vs **Đường lý thuyết Poncelet**!
