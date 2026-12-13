%% PHAN TICH KET QUA MO PHONG GIEO >= 100 HAT TREN DIA HINH DOI CONG TU NHIEN 3D
%  Du an: UAV tu hanh ban hat giong Keo la tram (SVNCKH 2025-2026 - DUT)
%  Du lieu dau vao:
%    - hill_100seeds_targets.csv     (Tu Giai doan 1 - Local RANSAC 5.0 kg)
%    - hill_stage2_100seeds_log.csv  (Tu Giai doan 2 - UAV 6.0 kg Gazebo + PX4)
clear; clc; close all;

baseDir = 'F:\Dự án Drone bắn hạt giống\Simulation_Realistic_Hill_100Seeds';
tgtFile = fullfile(baseDir, 'hill_100seeds_targets.csv');
logFile = fullfile(baseDir, 'hill_stage2_100seeds_log.csv');

if ~isfile(tgtFile)
    error('Chua co file %s! Hay chay Giai doan 1 (Run_Hill_Stage1_LocalRANSAC.py) truoc.', tgtFile);
end

T = readtable(tgtFile);
hasLog = isfile(logFile);
if hasLog
    L = readtable(logFile);
end

okIdx = (T.Allow_Shoot == 1);
ngIdx = (T.Allow_Shoot == 0);
nTotal = height(T);
nValid = sum(okIdx);
nBlock = sum(ngIdx);

fprintf('======================================================================\n');
fprintf('  BAO CAO TONG HOP GIEO HAT TREN DIA HINH DOI CONG TU NHIEN 3D\n');
fprintf('======================================================================\n');
fprintf('  Tong luoi khao sat (11x10, 3m x 3m) : %d diem\n', nTotal);
fprintf('  So hat hop le duoc phep ban         : %d hat (>= 100 hat)\n', nValid);
fprintf('  So diem bi khoa do vat can (5 cum)  : %d diem\n', nBlock);
fprintf('  Dai do doc cuc bo Local RANSAC      : %.1f deg -> %.1f deg\n', ...
    min(T.Beta_deg(okIdx)), max(T.Beta_deg(okIdx)));

% Tinh sai so bam quy dao XY neu da co log bay GD 2
meanErrXY = NaN;
if hasLog && height(L) > 10
    errs = zeros(nValid, 1);
    xv = T.X_m(okIdx); yv = T.Y_m(okIdx);
    for k = 1:nValid
        d = hypot(L.X_m - xv(k), L.Y_m - yv(k));
        errs(k) = min(d);
    end
    meanErrXY = mean(errs);
    airIdx = (L.Z_m > 0.5);
    tAirMin = (max(L.Time_s(airIdx)) - min(L.Time_s(airIdx))) / 60.0;
    ahUsed6S = (tAirMin / 60.0) * 49.5;
    remPct6S = (1.0 - ahUsed6S / 10.6) * 100.0;
    fprintf('  Thoi gian bay tren khong (Z>0.5m)   : %.2f phut (Tong log: %.2f phut)\n', tAirMin, max(L.Time_s)/60);
    if remPct6S >= 20
        batTag = 'DAT AN TOAN >= 20%';
    else
        batTag = 'VUOT NGUONG PIN!';
    end
    fprintf('  Pin 6S 10.6Ah (49.5A @ 6.0kg)       : Tieu thu %.2f Ah | Con lai %.1f%% (%s)\n', ...
        ahUsed6S, remPct6S, batTag);
    fprintf('  Tong so hat da ban thuc te          : %d / %d hat\n', max(L.Shot_Count), nValid);
    fprintf('  Sai so bam diem XY trung binh       : %.3f m\n', meanErrXY);
end
fprintf('======================================================================\n');

%% VE 4 BIEU DO BAO CAO SVNCKH
fig = figure('Name', 'Ket qua mo phong >100 hat tren doi cong 3D (Local RANSAC)', ...
             'Color', 'w', 'Position', [60, 60, 1420, 820]);

% --- 1. Dia hinh doi cong 3D + 110 diem Local RANSAC + Quy dao UAV 6.0 kg ---
subplot(2, 2, 1);
[Xg, Yg] = meshgrid(linspace(4, 44, 40), linspace(-1, 35, 36));
dx = max(0, Xg - 4.0);
blend = min(1.0, dx / 8.0);
Zg = max(0, 0.0052*(dx.^2) + 0.10*dx + 1.4*sin((Yg - 4.0)/7.0).*blend);
surf(Xg, Yg, Zg, 'EdgeColor', 'none', 'FaceAlpha', 0.65); hold on;
colormap(gca, parula);
scatter3(T.X_m(okIdx), T.Y_m(okIdx), T.Z_ground_m(okIdx) + 0.3, 18, 'g', 'filled', ...
    'MarkerEdgeColor', 'k', 'DisplayName', sprintf('Điểm hover UAV (%d điểm)', nValid));
shotFile0 = fullfile(baseDir, 'hill_stage2_shots_penetration.csv');
if isfile(shotFile0)
    S0 = readtable(shotFile0);
    scatter3(S0.X_impact_m, S0.Y_impact_m, S0.Z_impact_m + 0.35, 24, [0.95 0.55 0.05], 'filled', ...
        'MarkerEdgeColor', [0.45 0.2 0], 'DisplayName', sprintf('Điểm rơi thực hạt giống (%d hạt)', height(S0)));
end
if nBlock > 0
    scatter3(T.X_m(ngIdx), T.Y_m(ngIdx), T.Z_ground_m(ngIdx) + 0.5, 65, 'r', 'x', ...
        'LineWidth', 2.0, 'DisplayName', sprintf('Vật cản khóa bắn (%d)', nBlock));
end
if hasLog
    plot3(L.X_m, L.Y_m, L.Z_m, 'b-', 'LineWidth', 1.4, 'DisplayName', 'Quỹ đạo UAV 6.0 kg (PX4)');
end
grid on; view(-38, 28);
xlabel('Đông X [m]'); ylabel('Bắc Y [m]'); zlabel('Cao độ Z [m]');
title('1. Địa hình đồi cong 3D & Quỹ đạo gieo >100 hạt', 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 8);

% --- 2. Ban do nhiet do doc cuc bo beta_i(X, Y) tu Local RANSAC ---
subplot(2, 2, 2);
scatter(T.X_m(okIdx), T.Y_m(okIdx), 75, T.Beta_deg(okIdx), 'filled', 'MarkerEdgeColor', [0.2 0.2 0.2]); hold on;
if nBlock > 0
    scatter(T.X_m(ngIdx), T.Y_m(ngIdx), 95, 'r', 'x', 'LineWidth', 2.2);
end
cb = colorbar; cb.Label.String = 'Độ dốc cục bộ \beta_i [°]';
colormap(gca, turbo);
grid on; axis equal tight;
xlabel('Đông X [m]'); ylabel('Bắc Y [m]');
title('2. Bản đồ độ dốc cục bộ \beta_i (Local RANSAC)', 'FontWeight', 'bold');

% --- 3. Goc nghieng nong Servo thich nghi alpha_i = beta_i theo tung hat ---
subplot(2, 2, 3);
plot(T.ID(okIdx), T.Beta_deg(okIdx), 'b-o', 'MarkerSize', 3.5, 'LineWidth', 1.3, ...
    'DisplayName', 'Độ dốc cục bộ \beta_i (Local RANSAC)'); hold on;
plot(T.ID(okIdx), T.Alpha_Servo_deg(okIdx), 'r--', 'LineWidth', 1.5, ...
    'DisplayName', 'Góc nghiêng nòng Servo \alpha_i = \beta_i');
if nBlock > 0
    stem(T.ID(ngIdx), zeros(nBlock, 1) + 2, 'k^', 'filled', 'DisplayName', 'Vật cản (Khóa bắn, \alpha=0°)');
end
grid on; ylim([0, 32]); xlim([1, nTotal]);
xlabel('Chỉ số điểm gieo (ID = 1..110)'); ylabel('Góc [độ]');
title('3. Điều chỉnh góc nòng Servo thích nghi \alpha_i theo sườn đồi', 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 8);

% --- 4. Bam cao do bay Alt(Rel) vs AGL TF-Luna & Goc Servo ---
subplot(2, 2, 4);
if hasLog
    plot(L.Time_s, L.Z_m, 'b-', 'LineWidth', 1.4, 'DisplayName', 'Alt (Rel) so với chân đồi [m]'); hold on;
    if ismember('AGL_LiDAR_m', L.Properties.VariableNames)
        plot(L.Time_s, L.AGL_LiDAR_m, 'g-', 'LineWidth', 1.5, 'DisplayName', 'AGL TF-Luna cách mặt đồi [m]');
        yline(7.0, 'k:', 'LineWidth', 1.1, 'DisplayName', 'Mục tiêu bắn 7.0 m');
    end
    plot(L.Time_s, L.Servo_Alpha_deg, 'Color', [0.9 0.45 0.05], 'LineWidth', 1.3, ...
        'DisplayName', 'Góc Servo thực thi \alpha_i(t) [°]');
    xlabel('Thời gian bay [s]'); ylabel('Cao độ [m] / Góc Servo [°]');
    title(sprintf('4. Alt(Rel) vs AGL TF-Luna & Góc Servo (Err XY = %.2f m)', meanErrXY), 'FontWeight', 'bold');
else
    plot(T.ID, T.Z_ground_m, 'g-', 'LineWidth', 1.5, 'DisplayName', 'Cao độ mặt đồi Z_{ground} [m]'); hold on;
    plot(T.ID, T.Z_UAV_m, 'b--', 'LineWidth', 1.5, 'DisplayName', 'Cao độ bay mục tiêu Z_{UAV} = Z_{ground}+7m');
    xlabel('Chỉ số điểm gieo (ID = 1..110)'); ylabel('Cao độ [m]');
    title('4. Profin cao độ địa hình & Quỹ đạo bám địa hình (+7m)', 'FontWeight', 'bold');
end
grid on; legend('Location', 'northwest', 'FontSize', 8);

sgtitle(sprintf('MÔ PHỎNG GIEO %d HẠT TRÊN ĐỒI CONG 3D (%.1f° → %.1f°) | UAV 6.0 kg | LOCAL RANSAC', ...
    nValid, min(T.Beta_deg(okIdx)), max(T.Beta_deg(okIdx))), 'FontSize', 13, 'FontWeight', 'bold');

%% FIGURE 2: PHAN TICH DO AN SAU VAO DAT CUA 102 HAT GIONG (MO HINH PONCELET)
shotFile = fullfile(baseDir, 'hill_stage2_shots_penetration.csv');
if isfile(shotFile)
    S = readtable(shotFile);
    fig2 = figure('Name', 'Phan tich do an sau vao dat (Poncelet) - Co vs Khong xoay nong', ...
                  'Color', 'w', 'Position', [100, 100, 1280, 520]);

    subplot(1, 2, 1);
    fill([1, height(S), height(S), 1], [2.0, 2.0, 3.5, 3.5], [0.85 0.97 0.85], ...
         'EdgeColor', 'none', 'DisplayName', 'Vùng nảy mầm tối ưu (2.0 – 3.5 cm)'); hold on;
    plot(S.Shot_ID, S.Depth_WithServo_cm, 'b-o', 'MarkerSize', 3.5, 'LineWidth', 1.5, ...
         'DisplayName', sprintf('Có xoay nòng 90° (TB = %.2f cm)', mean(S.Depth_WithServo_cm)));
    plot(S.Shot_ID, S.Depth_NoServo_cm, 'r--s', 'MarkerSize', 3.0, 'LineWidth', 1.3, ...
         'DisplayName', sprintf('Không xoay nòng α=0° (TB = %.2f cm)', mean(S.Depth_NoServo_cm)));
    yline(2.0, 'g--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    yline(3.5, 'g--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    grid on; ylim([0, 4.2]); xlim([1, height(S)]);
    xlabel('Thứ tự hạt giống đã bắn'); ylabel('Độ ăn sâu vào đất d_{pen} [cm]');
    title('1. Độ ăn sâu vào đất của 102 hạt trên đồi cong 3D', 'FontWeight', 'bold');
    legend('Location', 'southwest', 'FontSize', 8.5);

    subplot(1, 2, 2);
    scatter(S.Beta_deg, S.Depth_WithServo_cm, 32, 'b', 'filled', 'DisplayName', 'Có xoay nòng α_i = β_i'); hold on;
    scatter(S.Beta_deg, S.Depth_NoServo_cm, 32, 'r', '^', 'filled', 'DisplayName', 'Không xoay nòng (α = 0°)');
    yline(2.0, 'g--', 'Ngưỡng tối thiểu 2.0 cm', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    grid on; ylim([0, 4.2]);
    xlabel('Độ dốc cục bộ sườn đồi \beta_i [°]'); ylabel('Độ ăn sâu vào đất [cm]');
    title('2. Ảnh hưởng của độ dốc sườn đồi đến độ cắm sâu của hạt', 'FontWeight', 'bold');
    legend('Location', 'southwest', 'FontSize', 8.5);

    fprintf('  [PONCELET] Do an sau TB (Co xoay nong)   : %.2f cm (Dat 2.0-3.5cm: %.1f%%)\n', ...
        mean(S.Depth_WithServo_cm), 100*mean(S.Optimal_2to35cm));
    fprintf('  [PONCELET] Do an sau TB (Khong xoay nong): %.2f cm\n', mean(S.Depth_NoServo_cm));
end
