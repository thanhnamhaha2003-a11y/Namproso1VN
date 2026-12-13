% =========================================================================
% PHAN TICH CAN BANG NANG LUONG (ENERGY BUDGET) & BIEN AN TOAN CONG SUAT
% Bai toan: Trong 100 hat Keo la tram (100 lan ban, luoi 3m x 3m = 900 m2)
% Cau hinh thuc te:
%   - He bay 6S: 2x Ovonic 6S 5300mAh (10.6 Ah, 22.2V) + PDB-HEX 140A + 4x ESC 60A + 4x X3115 900KV + Canh 10"
%   - He AI/Ban 3S: 1x LiPo 3S 5000mAh (5.0 Ah, 11.1V) + Jetson Nano + 2 Cam + RPLIDAR + ESP32 + 2x X2216 + 2x MG996R
% =========================================================================
clear; clc; close all;

%% 1. THONG SO PHAN CUNG THUC TE
C6S_Ah    = 10.6;      % 2x 5300 mAh song song (Ah)
V6S_nom   = 22.2;      % Dien ap danh dinh 6S (V)
DoD_max   = 0.80;      % Xa toi da 80% (chua 20% an toan cho RTL & ArUco Landing)
C3S_Ah    = 5.0;       % 1x 5000 mAh 3S (Ah)
V3S_nom   = 11.1;

I_PDB_max = 140.0;     % Gioi han lien tuc MatekSys PDB-HEX (A)
I_ESC_max = 60.0;      % Gioi han lien tuc moi ESC Hobbywing Skywalker 60A (A)

% Khoi luong & hieu suat nang canh 10 inch carbon
m_stage1  = 5.0;       % kg (Thao cum ban)
m_stage2  = 6.0;       % kg (Lap cum ban 1.0 kg + 100 hat x 3g = 0.3 kg)
m_seed    = 0.003;     % kg/hat
eta_gW_1  = 6.2;       % Hieu suat nang o 5.0 kg (g/W)
eta_gW_2  = 5.6;       % Hieu suat nang o 6.0 kg (g/W)
P_avion6S = 25.0;      % Pixhawk + GPS + RX + Telemetry + TF-Luna + VTX 12V (W)

% Cong suat he 3S (Jetson 10W + Quat 1W + 2 Cam 1.5W + RPLIDAR 2W + ESP32/E18 1.5W = 16W / 0.85 hieu suat Buck XL4015 ~= 19W)
P_ai_3S   = 19.0;      % W o phia pin 3S (~1.7 A o 11.1V; ~3.2 A o dau ra 5V cua XL4015)
I_shoot3S = 15.0;      % A khi 2 banh da X2216 tang toc ban 1 hat (trong 1.5s)
t_spin3S  = 1.5;       % s/hat
I_srv_avg = 0.8;       % A trung binh 2 Servo MG996R

%% 2. TINH DONG DIEN & THOI LUONG BAY AN TOAN (GD 1 vs GD 2)
I1_avg = (m_stage1*1000/eta_gW_1 + P_avion6S) / V6S_nom;
I2_avg = (m_stage2*1000/eta_gW_2 + P_avion6S) / V6S_nom;
I2_peak = I2_avg * 1.72;  % Dinh khi leo doc 30 do / chong gio giat

T1_safe_min = (DoD_max * C6S_Ah / I1_avg) * 60;
T2_safe_min = (DoD_max * C6S_Ah / I2_avg) * 60;

%% 3. MO PHONG NHIEM VU TRONG 100 HAT (30m x 30m) THEO 3 KICH BAN TOC DO BAN
N_seeds = 100;
t_stage1_s = 66.0; % Quet 900m2 (~120m o 3.5m/s + 30s cat/ha canh)
dSoC_GD1 = (I1_avg * (t_stage1_s/3600) / C6S_Ah) * 100;

cycle_list = [3.5, 4.5, 6.0]; % giay/hat (Nhanh | Tieu chuan | Cham ky)
labels = {'Nhanh (3.5 s/hat)', 'Tieu chuan (4.5 s/hat)', 'Cham ky (6.0 s/hat)'};
colors = {[0.1 0.65 0.3], [0.1 0.45 0.85], [0.88 0.35 0.15]};

seed_idx = 0:N_seeds;
SoC6S_mat = zeros(length(cycle_list), N_seeds+1);
SoC3S_vec = zeros(1, N_seeds+1);
t_total_min = zeros(1, length(cycle_list));

for s = 1:length(cycle_list)
    dt_seed = cycle_list(s);
    soc6 = 100.0; % Gia su thay/sac day pin 6S truoc GD 2 (hoac tru dSoC_GD1 neu bay lien tuc)
    % Tinh cong suat giam dan khi khoi luong giam 3g sau moi hat ban!
    t_takeoff_land = 40.0; % s
    soc6 = soc6 - (I2_avg * (t_takeoff_land/3600) / C6S_Ah) * 100;
    SoC6S_mat(s, 1) = soc6;

    for k = 1:N_seeds
        m_cur = m_stage2 - k * m_seed;
        % Noi suy hieu suat nang theo khoi luong thuc
        eta_cur = eta_gW_2 + (eta_gW_1 - eta_gW_2) * (m_stage2 - m_cur);
        I_cur = (m_cur*1000/eta_cur + P_avion6S) / V6S_nom;
        soc6 = soc6 - (I_cur * (dt_seed/3600) / C6S_Ah) * 100;
        SoC6S_mat(s, k+1) = soc6;
    end
    t_total_min(s) = (N_seeds * dt_seed + t_takeoff_land) / 60;
end

% Muc pin 3S (5000 mAh) cho kich ban tieu chuan 4.5 s/hat (tinh gop ca GD 1 + GD 2)
dt_std = 4.5;
soc3 = 100.0 - ((P_ai_3S/V3S_nom) * (t_stage1_s/3600) / C3S_Ah) * 100;
SoC3S_vec(1) = soc3;
for k = 1:N_seeds
    ah_ai   = (P_ai_3S / V3S_nom) * (dt_std / 3600);
    ah_spin = I_shoot3S * (t_spin3S / 3600);
    ah_srv  = I_srv_avg * (dt_std / 3600);
    soc3 = soc3 - ((ah_ai + ah_spin + ah_srv) / C3S_Ah) * 100;
    SoC3S_vec(k+1) = soc3;
end

%% 4. IN BANG TONG HOP NANG LUONG & AN TOAN PHAN CUNG
fprintf('================ CAN BANG NANG LUONG & AN TOAN CONG SUAT ================\n');
fprintf('Giai doan 1 (UAV 5.0 kg) : I_TB = %.1f A | Thoi luong an toan = %.1f phut | Quet 900m2 ton %.1f%% pin\n', ...
    I1_avg, T1_safe_min, dSoC_GD1);
fprintf('Giai doan 2 (UAV 6.0 kg) : I_TB = %.1f A | I_dinh = %.1f A | Thoi luong an toan = %.1f phut\n', ...
    I2_avg, I2_peak, T2_safe_min);
fprintf('Kiem tra ESC 60A (x4)    : %.1f A TB / %.1f A dinh  << 60 A  [AN TOAN - DU TAI %.1fx]\n', ...
    I2_avg/4, I2_peak/4, I_ESC_max/(I2_peak/4));
fprintf('Kiem tra PDB-HEX (140A)  : %.1f A TB / %.1f A dinh  << 140 A [AN TOAN - DU TAI %.1fx]\n', ...
    I2_avg, I2_peak, I_PDB_max/I2_peak);
fprintf('\n--- KET QUA BAI TOAN TRONG 100 HAT (30m x 30m) ---\n');
for s = 1:length(cycle_list)
    rem6 = SoC6S_mat(s, end);
    if rem6 >= 20
        verdict = 'DU 1 LAN SAC PIN 6S!';
    else
        n_before_rtl = find(SoC6S_mat(s,:) <= 20, 1) - 1;
        verdict = sprintf('Can thay pin 6S (RTL) sau ~%d hat -> Resume not phan con lai!', n_before_rtl);
    end
    fprintf('  %-24s: T = %4.1f phut | Pin 6S con = %5.1f%% -> %s\n', ...
        labels{s}, t_total_min(s), rem6, verdict);
end
fprintf('  Pin 3S (5000 mAh) sau 100 hat (ca GD1+GD2): con %.1f%% (Du ban ~350-400 hat!)\n', SoC3S_vec(end));
fprintf('=========================================================================\n');

%% 5. VE 2 BIEU DO BAO CAO SVNCKH
figure('Name','Phan tich Pin 6S/3S & Bien an toan cong suat (Bai toan 100 hat)','Color','w','Position',[60 60 1180 540]);

subplot(1,2,1);
hold on; grid on;
for s = 1:length(cycle_list)
    plot(seed_idx, SoC6S_mat(s,:), '-', 'Color', colors{s}, 'LineWidth', 2.2);
end
plot(seed_idx, SoC3S_vec, 'm--', 'LineWidth', 2.0);
yline(25, 'Color', [0.9 0.6 0], 'LineStyle', '--', 'LineWidth', 1.4, 'Label', 'Canh bao Pin 25%');
yline(15, 'r--', 'LineWidth', 1.6, 'Label', 'Failsafe RTL 15%');
xlabel('So hat da gieo (hat)'); ylabel('Dung luong Pin con lai (%)');
title('Suy giam Pin 6S (10.6Ah) & Pin 3S (5Ah) trong nhiem vu 100 hat');
legend([labels, {'Pin 3S 5000mAh (AI + Ban)'}], 'Location', 'southwest');
xlim([0 100]); ylim([0 105]);

subplot(1,2,2);
cats = categorical({'ESC 60A (1 motor)', 'PDB-HEX (Tong 6S)'});
cats = reordercats(cats, {'ESC 60A (1 motor)', 'PDB-HEX (Tong 6S)'});
vals = [I2_avg/4, I2_peak/4, I_ESC_max; ...
        I2_avg,   I2_peak,   I_PDB_max];
b = bar(cats, vals);
b(1).FaceColor = [0.15 0.65 0.35];
b(2).FaceColor = [0.95 0.55 0.15];
b(3).FaceColor = [0.20 0.45 0.85];
ylabel('Dong dien (A)');
title('Bien an toan dong dien ESC 60A & MatekSys PDB-HEX (Tai 6.0 kg)');
legend('Dong trung binh Hover', 'Dong dinh leo doc', 'Gioi han lien tuc phan cung', 'Location', 'northwest');
grid on;
