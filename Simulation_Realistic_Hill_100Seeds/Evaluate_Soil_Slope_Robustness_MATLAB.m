%% KIEM CHUNG DO BEN VUNG (ROBUSTNESS): DA LOAI DAT RUNG & SUON DOC TOI 35 DO
%  Du an: UAV tu hanh ban hat giong Keo la tram (SVNCKH 2025-2026 - DUT)
%  Muc tieu NCKH:
%    1. Danh gia do an sau Poncelet tren 3 loai dat rung Viet Nam (Toi xop, Am tieu chuan, Kho nen chat)
%    2. Xay dung ban do dieu khien toc do banh da thich nghi v0(Rs) giu do sau trong vung toi uu 2.0-3.5 cm
%    3. So sanh Co xoay nong (alpha_i = beta_i) vs Khong xoay nong tren dai doc 0 -> 35 deg (canh bao truot/nay hat!)
clear; clc; close all;

%% 1. THONG SO VIEN NANG 10 MM (PHUONG AN A) & 3 LOAI DAT RUNG THUC TE
g       = 9.81;
rho_air = 1.225;
m_seed  = 0.003;        % 3.0 g
D_seed  = 0.010;        % 10 mm
A_seed  = pi * (D_seed^2) / 4.0;
Cd_air  = 0.28;
H_shoot = 7.0;          % Do cao ban [m]
v0_nom  = 38.8;         % Van toc dau nong danh dinh [m/s]

% Tinh van toc cham dat V_impact tu v0 (co can khi dong + trong luc, H = 7.0 m)
k_drag = (rho_air * Cd_air * A_seed) / (2 * m_seed);
calc_vimp = @(v0) sqrt((g / k_drag) + (v0.^2 - g / k_drag) .* exp(-2 * k_drag * H_shoot));

% 3 loai dat rung trong pho bien (Dat toi xop sau mua | Dat doi rung am | Dat kho nen chat)
soils = struct( ...
    'name', {'Đất tơi xốp sau mưa (0.35 MPa)', 'Đất đồi rừng ẩm chuẩn (0.65 MPa)', 'Đất đồi khô nén chặt (1.10 MPa)'}, ...
    'Rs',   {350000, 650000, 1100000}, ...
    'rho',  {1350,   1550,   1750}, ...
    'Cs',   {0.55,   0.55,   0.55}, ...
    'col',  {[0.1 0.65 0.3], [0.1 0.4 0.85], [0.85 0.35 0.1]});

% Ham tinh do an sau Poncelet [cm]
poncelet_cm = @(vn, rho_s, Cs, Rs) (m_seed ./ (rho_s .* Cs .* A_seed)) .* ...
    log(1 + (rho_s .* Cs .* vn.^2) ./ (2 .* Rs)) * 100.0;

%% 2. KHAO SAT DAI DOC 0 -> 35 DEG & BAN DO VAN TOC THICH NGHI v0(Rs)
betas = 0:1:35;
v_imp_nom = calc_vimp(v0_nom);

% Ban do 2D: Rs (0.25 -> 1.30 MPa) vs v0 (22 -> 55 m/s) khi co xoay nong vuong goc (theta = 0)
Rs_grid_mpa = linspace(0.25, 1.30, 60);
v0_grid     = linspace(22.0, 55.0, 60);
[RS_M, V0_M] = meshgrid(Rs_grid_mpa, v0_grid);
RHO_M = 1300 + (RS_M - 0.25) / (1.30 - 0.25) * 500; % Mat do tang dan theo do cung dat
VIMP_M = calc_vimp(V0_M);
DPEN_M = poncelet_cm(VIMP_M, RHO_M, 0.55, RS_M * 1e6);

% Duong cong van toc toi uu v0_opt(Rs) de giu dung d_pen = 2.75 cm (tam vung 2.0-3.5 cm)
v0_opt = zeros(size(Rs_grid_mpa));
for j = 1:numel(Rs_grid_mpa)
    d_col = DPEN_M(:, j);
    v0_opt(j) = interp1(d_col, v0_grid, 2.75, 'linear', 'extrap');
end

fprintf('==========================================================================\n');
fprintf('  KIEM CHUNG DO BEN VUNG (ROBUSTNESS): 3 LOAI DAT RUNG & DOC 0 -> 35 DEG\n');
fprintf('==========================================================================\n');
for s = 1:3
    d_srv = poncelet_cm(v_imp_nom, soils(s).rho, soils(s).Cs, soils(s).Rs);
    d_no30 = poncelet_cm(v_imp_nom * cosd(30), soils(s).rho, soils(s).Cs, soils(s).Rs);
    v_rec = interp1(Rs_grid_mpa, v0_opt, soils(s).Rs / 1e6);
    fprintf('  %-34s | v0=38.8: Xoay=%.2fcm, KhongXoay@30°=%.2fcm | v0 de xuat=%.1f m/s\n', ...
        soils(s).name, d_srv, d_no30, v_rec);
end
fprintf('==========================================================================\n');

%% 3. VE 4 BIEU DO ROBUSTNESS CHUAN NCKH
fig = figure('Name', 'Kiem chung do ben vung: Da loai dat & Suon doc 0-35 deg', ...
             'Color', 'w', 'Position', [70, 60, 1440, 820]);

% --- 1. Do an sau theo do doc 0-35 deg tren 3 loai dat (Co xoay vs Khong xoay) ---
subplot(2, 2, 1);
fill([0 35 35 0], [2.0 2.0 3.5 3.5], [0.86 0.97 0.86], 'EdgeColor', 'none', ...
     'DisplayName', 'Vùng nảy mầm tối ưu (2.0 – 3.5 cm)'); hold on;
for s = 1:3
    d_srv  = poncelet_cm(v_imp_nom * ones(size(betas)), soils(s).rho, soils(s).Cs, soils(s).Rs);
    d_nosr = poncelet_cm(v_imp_nom * cosd(betas),       soils(s).rho, soils(s).Cs, soils(s).Rs);
    plot(betas, d_srv,  '-',  'Color', soils(s).col, 'LineWidth', 1.8, 'DisplayName', [soils(s).name ' (Có xoay)']);
    plot(betas, d_nosr, '--', 'Color', soils(s).col, 'LineWidth', 1.3, 'DisplayName', [soils(s).name ' (Không xoay)']);
end
xline(28, 'k:', 'Vùng nguy cơ nảy hạt (>28° nếu không xoay)', 'LineWidth', 1.2, 'HandleVisibility', 'off');
yline(2.0, 'g--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(3.5, 'g--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
grid on; ylim([1.0, 5.2]); xlim([0, 35]);
xlabel('Độ dốc sườn đồi \beta [°]'); ylabel('Độ ăn sâu vào đất d_{pen} [cm]');
title('1. Độ ăn sâu Poncelet trên 3 loại đất rừng (v_0 cố định = 38.8 m/s)', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 7.2);

% --- 2. Ban do nhiet d_pen(Rs, v0) & Duong dieu khien toc do banh da thich nghi ---
subplot(2, 2, 2);
contourf(RS_M, V0_M, DPEN_M, 20, 'LineColor', 'none', 'HandleVisibility', 'off'); hold on;
colormap(gca, turbo); cb = colorbar; cb.Label.String = 'Độ ăn sâu d_{pen} [cm]';
contour(RS_M, V0_M, DPEN_M, [2.0 3.5], 'w--', 'LineWidth', 1.8, 'HandleVisibility', 'off');
plot(Rs_grid_mpa, v0_opt, 'k-', 'LineWidth', 2.4, 'DisplayName', 'Tốc độ bánh đà thích nghi v_{0,opt}(R_s) → d=2.75cm');
yline(v0_nom, 'w:', 'v_0 danh định = 38.8 m/s', 'LineWidth', 1.4, 'HandleVisibility', 'off');
grid on;
xlabel('Sức kháng xuyên của đất R_s [MPa]'); ylabel('Vận tốc đầu nòng bánh đà v_0 [m/s]');
title('2. Bản đồ chọn tốc độ bánh đà thích nghi theo độ cứng đất', 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 8);

% --- 3. Do an sau sau khi ap dung dieu chinh toc do banh da thich nghi (ESC PWM) ---
subplot(2, 2, 3);
fill([0 35 35 0], [2.0 2.0 3.5 3.5], [0.86 0.97 0.86], 'EdgeColor', 'none', ...
     'DisplayName', 'Vùng nảy mầm tối ưu (2.0 – 3.5 cm)'); hold on;
for s = 1:3
    v_rec = interp1(Rs_grid_mpa, v0_opt, soils(s).Rs / 1e6);
    v_imp_rec = calc_vimp(v_rec);
    d_adapt = poncelet_cm(v_imp_rec * ones(size(betas)), soils(s).rho, soils(s).Cs, soils(s).Rs);
    plot(betas, d_adapt, '-', 'Color', soils(s).col, 'LineWidth', 2.0, ...
         'DisplayName', sprintf('%s (v_0=%.1f m/s)', soils(s).name, v_rec));
end
grid on; ylim([1.5, 4.0]); xlim([0, 35]);
xlabel('Độ dốc sườn đồi \beta [°]'); ylabel('Độ ăn sâu vào đất d_{pen} [cm]');
title('3. Kết quả khi kết hợp Xoay nòng 90° + Điều tốc bánh đà thích nghi', 'FontWeight', 'bold');
legend('Location', 'southwest', 'FontSize', 7.5);

% --- 4. Do ben vung truoc sai so uoc luong do doc RANSAC (MAE = 3.16 deg) ---
subplot(2, 2, 4);
err_beta = -10:0.5:10; % Sai so uoc luong do doc [deg]
for s = 1:3
    v_rec = interp1(Rs_grid_mpa, v0_opt, soils(s).Rs / 1e6);
    v_imp_rec = calc_vimp(v_rec);
    d_err = poncelet_cm(v_imp_rec * cosd(err_beta), soils(s).rho, soils(s).Cs, soils(s).Rs);
    plot(err_beta, d_err, '-', 'Color', soils(s).col, 'LineWidth', 1.8, 'DisplayName', soils(s).name); hold on;
end
xline(-3.16, 'k--', '-MAE (3.16°)', 'LineWidth', 1.2, 'HandleVisibility', 'off');
xline( 3.16, 'k--', '+MAE (3.16°)', 'LineWidth', 1.2, 'HandleVisibility', 'off');
yline(2.0, 'g--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
grid on; ylim([2.0, 3.2]); xlim([-10, 10]);
xlabel('Sai số ước lượng độ dốc Local RANSAC \Delta\beta [°]'); ylabel('Độ ăn sâu vào đất d_{pen} [cm]');
title('4. Độ nhạy độ sâu trước sai số góc RANSAC (±3.16° chỉ lệch < 0.01 cm!)', 'FontWeight', 'bold');
legend('Location', 'south', 'FontSize', 7.8);

sgtitle('KIỂM CHỨNG ĐỘ BỀN VỮNG (ROBUSTNESS): 3 LOẠI ĐẤT RỪNG & SƯỜN DỐC 0° → 35°', ...
    'FontSize', 13, 'FontWeight', 'bold');
