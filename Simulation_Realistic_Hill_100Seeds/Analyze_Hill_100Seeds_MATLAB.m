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
surf(Xg, Yg, Zg, 'EdgeColor', 'none', 'FaceAlpha', 0.65, 'DisplayName', 'Địa hình đồi cong 3D'); hold on;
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
    title(sprintf('1. Độ ăn sâu vào đất của %d hạt trên đồi cong 3D', height(S)), 'FontWeight', 'bold');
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

%% FIGURE 3: DANH GIA BAM QUY DAO CHUAN BAI BAO (MELITA ET AL., DRONES 2020 - FIG. 19-29)
%  Gom: (1) 2D Reference vs Performed, (2) Altitude vs Time,
%       (3) Cross-track Error vs Time, (4) Histogram Cross-track Error
if hasLog && height(L) > 10
    % Quy dao tham chieu gom cac diem hop le (okIdx) theo dung thu tu zic-zac
    wpX = T.X_m(okIdx);
    wpY = T.Y_m(okIdx);
    wpZ = T.Z_UAV_m(okIdx);
    refX = [0; wpX; 0];
    refY = [0; wpY; 0];
    refZ = [wpZ(1); wpZ; wpZ(end)];

    % Loc giai doan dang bay tren khong (Z > 1.0 m)
    flMask = (L.Z_m > 1.0);
    tFl = L.Time_s(flMask);
    xFl = L.X_m(flMask);
    yFl = L.Y_m(flMask);
    zFl = L.Z_m(flMask);

    % Tinh Cross-track Error 2D chuan theo cua so doan tien dan (tranh nhay nham hang zic-zac ke ben)
    nPts = numel(xFl);
    nSeg = numel(refX) - 1;
    cte = zeros(nPts, 1);
    zRefTrack = nan(nPts, 1);
    curSeg = 1;

    for k = 1:nPts
        sMin = max(1, curSeg - 1);
        sMax = min(nSeg, curSeg + 4);
        bestD = inf;
        bestZ = NaN;
        bestS = curSeg;
        xk = xFl(k); yk = yFl(k);
        for s = sMin:sMax
            ax = refX(s);   ay = refY(s);   az = refZ(s);
            bx = refX(s+1); by = refY(s+1); bz = refZ(s+1);
            vx = bx - ax;   vy = by - ay;
            segLen2 = vx*vx + vy*vy;
            if segLen2 < 1e-9
                tProj = 0.0;
            else
                tProj = max(0.0, min(1.0, ((xk - ax)*vx + (yk - ay)*vy) / segLen2));
            end
            d2 = hypot(xk - (ax + tProj*vx), yk - (ay + tProj*vy));
            if d2 < bestD
                bestD = d2;
                bestZ = az + tProj * (bz - az);
                bestS = s;
            end
        end
        cte(k) = bestD;
        zRefTrack(k) = bestZ;
        curSeg = bestS;
    end

    cteMean = mean(cte);
    cteRmse = sqrt(mean(cte.^2));
    cteMax  = max(cte);
    pct20   = 100.0 * mean(cte <= 0.20);
    pct30   = 100.0 * mean(cte <= 0.30);
    altRmse = sqrt(mean((zFl - zRefTrack).^2));

    fprintf('----------------------------------------------------------------------\n');
    fprintf('  [DRONES 2020 METRICS - GIAI DOAN 2]\n');
    fprintf('  Cross-track Error (2D) : Mean = %.3f m | RMSE = %.3f m | Max = %.3f m\n', ...
        cteMean, cteRmse, cteMax);
    fprintf('  Ti le bam quy dao      : <= 0.20 m: %.1f%% | <= 0.30 m: %.1f%%\n', pct20, pct30);
    fprintf('  Sai so cao do (Z vs Ref): RMSE = %.3f m\n', altRmse);
    fprintf('----------------------------------------------------------------------\n');

    fig3 = figure('Name', 'Danh gia bam quy dao GD 2 (Chuan Drones 2020 - Melita et al.)', ...
                  'Color', 'w', 'Position', [90, 60, 1420, 820]);

    % --- 1. Quy dao 2D mat bang X-Y (Fig. 19 / Fig. 24) ---
    subplot(2, 2, 1);
    plot(refX, refY, 'b-', 'LineWidth', 1.6, 'DisplayName', 'Reference trajectory'); hold on;
    scatter(wpX, wpY, 18, [0.1 0.7 0.2], 'filled', 'DisplayName', sprintf('WPs (%d điểm gieo)', numel(wpX)));
    plot(xFl, yFl, 'r-', 'LineWidth', 1.1, 'DisplayName', 'Performed trajectory (PX4/Gazebo)');
    grid on; axis equal tight;
    xlabel('Đông X [m]'); ylabel('Bắc Y [m]');
    title('1. Quỹ đạo 2D mặt bằng X–Y (Reference vs. Performed)', 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 8);

    % --- 2. Do cao tuong doi theo thoi gian (Fig. 21 / Fig. 27) ---
    subplot(2, 2, 2);
    plot(tFl, zRefTrack, 'r--', 'LineWidth', 1.4, 'DisplayName', 'Reference altitude [m]'); hold on;
    plot(tFl, zFl, 'b-', 'LineWidth', 1.2, 'DisplayName', 'Executed altitude [m]');
    grid on;
    xlabel('Thời gian bay [s]'); ylabel('Độ cao tương đối Z [m]');
    title(sprintf('2. Đối chiếu cao độ theo thời gian (RMSE = %.2f m)', altRmse), 'FontWeight', 'bold');
    legend('Location', 'northwest', 'FontSize', 8);

    % --- 3. Cross-track Error theo thoi gian (Fig. 22 / Fig. 28) ---
    subplot(2, 2, 3);
    plot(tFl, cte, 'b-', 'LineWidth', 1.1, 'DisplayName', 'Cross-track error e_{CT}(t)'); hold on;
    yline(0.20, 'g--', 'Ngưỡng mục tiêu 0.20 m', 'LineWidth', 1.2, 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    yline(cteMean, 'r:', sprintf('Mean = %.2f m', cteMean), 'LineWidth', 1.2, 'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
    grid on;
    xlabel('Thời gian bay [s]'); ylabel('Cross-track error [m]');
    title(sprintf('3. Sai số bám ngang theo thời gian (Max = %.2f m, RMSE = %.2f m)', cteMax, cteRmse), 'FontWeight', 'bold');
    legend('Location', 'northeast', 'FontSize', 8);

    % --- 4. Histogram phan bo Cross-track Error (Fig. 23 / Fig. 29) ---
    subplot(2, 2, 4);
    histogram(cte, 25, 'FaceColor', [0.2 0.5 0.85], 'EdgeColor', 'w', 'Normalization', 'probability'); hold on;
    xline(0.20, 'g--', '0.20 m', 'LineWidth', 1.5);
    xline(cteMean, 'r-', sprintf('Mean = %.2f m', cteMean), 'LineWidth', 1.5);
    grid on;
    xlabel('Cross-track error [m]'); ylabel('Tần suất tương đối');
    title(sprintf('4. Phân bố Cross-track Error (≤0.20m: %.1f%% | ≤0.30m: %.1f%%)', pct20, pct30), 'FontWeight', 'bold');

    sgtitle('ĐÁNH GIÁ BÁM QUỸ ĐẠO GIAI ĐOẠN 2 (CHUẨN BÀI BÁO MELITA ET AL., DRONES 2020)', ...
        'FontSize', 13, 'FontWeight', 'bold');
end
