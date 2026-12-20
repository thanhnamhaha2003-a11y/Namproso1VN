%% PHAN TICH KET QUA GIAI DOAN 1: BAY KHAO SAT UAV 5.0 KG + DUNG DIA HINH LOCAL RANSAC DEM
%  Du an: UAV tu hanh ban hat giong Keo la tram (SVNCKH 2025-2026 - DUT)
%  Du lieu dau vao (tu dong xuat ra sau khi dong cua so Live 3D GD 1):
%    - hill_stage1_5kg_log.csv     (Quy dao UAV 5.0 kg + du lieu quet TF-Luna LiDAR)
%    - hill_100seeds_targets.csv   (110 diem luoi 3x3m + do doc cuc bo beta_i + vung cam vat can)
clear; clc; close all;

baseDir = 'F:\Dự án Drone bắn hạt giống\Simulation_Realistic_Hill_100Seeds';
log1File = fullfile(baseDir, 'hill_stage1_5kg_log.csv');
tgtFile  = fullfile(baseDir, 'hill_100seeds_targets.csv');

if ~isfile(log1File) || ~isfile(tgtFile)
    error('Chua co file log GD 1! Hay dong cua so Live 3D GD 1 (bam dau X) de luu CSV truoc.');
end

L = readtable(log1File);
T = readtable(tgtFile);

% Ham mat doi chuan (Ground Truth) de danh gia sai so Local RANSAC
hill_z = @(x, y) max(0, (x > 4.0) .* (0.0052.*max(0, x-4.0).^2 + 0.10.*max(0, x-4.0) + ...
         1.4.*sin((y - 4.0)/7.0).*min(1.0, max(0, x-4.0)/8.0)));
hill_slope = @(x, y) atand(hypot((hill_z(x+0.1, y) - hill_z(x-0.1, y))/0.2, ...
                                 (hill_z(x, y+0.1) - hill_z(x, y-0.1))/0.2));

% Loc diem quet LiDAR hop le tren vung doi
validLid = ~isnan(L.Z_ground_m) & (L.Z_m > 5.0) & (L.X_m >= 4.5) & (L.X_m <= 43.0) & (L.Y_m >= -1.0) & (L.Y_m <= 35.0);
px = L.X_m(validLid); py = L.Y_m(validLid); pz_m = L.Z_ground_m(validLid); pt = L.Time_s(validLid);
pz_true = hill_z(px, py);

inMask  = abs(pz_m - pz_true) <= 0.65;
outMask = (pz_m - pz_true) > 0.65;

% Tinh chi so danh gia GD 1
airIdx = (L.Z_m > 0.5);
tAirMin = (max(L.Time_s(airIdx)) - min(L.Time_s(airIdx))) / 60.0;
ahUsed6S = (tAirMin / 60.0) * 39.0;  % Dong hover 5.0 kg ~ 39 A
remPct6S = (1.0 - ahUsed6S / 10.6) * 100.0;

zRmseCm = sqrt(mean((pz_m(inMask) - pz_true(inMask)).^2)) * 100.0;
zMaeCm  = mean(abs(pz_m(inMask) - pz_true(inMask))) * 100.0;

okIdx = (T.Allow_Shoot == 1);
ngIdx = (T.Allow_Shoot == 0);
beta_true_ok = hill_slope(T.X_m(okIdx), T.Y_m(okIdx));
betaMae = mean(abs(T.Beta_deg(okIdx) - beta_true_ok));
zTgtMaeCm = mean(abs(T.Z_ground_m(okIdx) - hill_z(T.X_m(okIdx), T.Y_m(okIdx)))) * 100.0;

% Sai so ha canh ArUco cuoi chuyen bay GD 1 (so voi tam tham 0, 0)
landErrCm = hypot(L.X_m(end), L.Y_m(end)) * 100.0;

fprintf('=========================================================================\n');
fprintf('  BAO CAO KET QUA GIAI DOAN 1 (UAV 5.0 KG - KHAO SAT & LOCAL RANSAC DEM)\n');
fprintf('=========================================================================\n');
fprintf('  Thoi gian bay tren khong (Z>0.5m)   : %.2f phut | Pin 6S con: %.1f%%\n', tAirMin, remPct6S);
fprintf('  Tong diem quet LiDAR tren doi       : %d diem (Inliers: %d | Vat can: %d)\n', ...
    sum(validLid), sum(inMask), sum(outMask));
fprintf('  Sai so cao do DEM (Inliers)         : MAE = %.1f cm | RMSE = %.1f cm\n', zMaeCm, zRmseCm);
fprintf('  Lưới gieo xuat cho GD 2 (11x10)     : %d hat hop le | %d diem khoa vat can\n', sum(okIdx), sum(ngIdx));
fprintf('  Sai so uoc luong Local RANSAC       : Do doc MAE = %.2f deg | Cao do Z MAE = %.1f cm\n', betaMae, zTgtMaeCm);
fprintf('  Sai so ha canh ArUco cuoi GD 1      : %.1f cm (so voi tam tham 0,0)\n', landErrCm);
fprintf('=========================================================================\n');

%% VE 4 BIEU DO BAO CAO GIAI DOAN 1
fig = figure('Name', 'Ket qua Giai doan 1: UAV 5.0 kg Khao sat & Dung dia hinh Local RANSAC', ...
             'Color', 'w', 'Position', [60, 55, 1420, 820]);

% --- 1. Dung lai mat dia hinh 3D DEM tu dam may diem Inliers + Quy dao UAV 5.0 kg ---
subplot(2, 2, 1);
F_dem = scatteredInterpolant(px(inMask), py(inMask), pz_m(inMask), 'linear', 'none');
[Xg, Yg] = meshgrid(linspace(6, 40, 35), linspace(3, 33, 30));
Zg_dem = F_dem(Xg, Yg);
surf(Xg, Yg, Zg_dem, 'EdgeColor', 'none', 'FaceAlpha', 0.72, 'DisplayName', 'Mặt địa hình RANSAC DEM'); hold on;
colormap(gca, parula);
plot3(L.X_m, L.Y_m, L.Z_m, 'b-', 'LineWidth', 1.4, 'DisplayName', 'Quỹ đạo khảo sát UAV 5.0 kg');
scatter3(px(inMask), py(inMask), pz_m(inMask), 10, 'g', 'filled', 'DisplayName', sprintf('LiDAR mặt đất (%d Inliers)', sum(inMask)));
scatter3(px(outMask), py(outMask), pz_m(outMask), 34, 'r', '^', 'filled', 'DisplayName', sprintf('Vật cản lọc bỏ (%d Outliers)', sum(outMask)));
grid on; view(-38, 28);
xlabel('Đông X [m]'); ylabel('Bắc Y [m]'); zlabel('Cao độ Z [m]');
title('1. Dựng lại địa hình 3D (RANSAC DEM) từ đám mây điểm LiDAR', 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 7.5);

% --- 2. Ban do nhiet do doc cuc bo beta_i & 5 cum vat can khoa ban ---
subplot(2, 2, 2);
scatter(T.X_m(okIdx), T.Y_m(okIdx), 75, T.Beta_deg(okIdx), 'filled', 'MarkerEdgeColor', [0.2 0.2 0.2]); hold on;
if sum(ngIdx) > 0
    scatter(T.X_m(ngIdx), T.Y_m(ngIdx), 95, 'r', 'x', 'LineWidth', 2.2);
end
cb = colorbar; cb.Label.String = 'Độ dốc cục bộ \beta_i [°]';
colormap(gca, turbo);
grid on; axis equal tight;
xlabel('Đông X [m]'); ylabel('Bắc Y [m]');
title(sprintf('2. Bản đồ độ dốc Local RANSAC (%d hạt hợp lệ / %d khóa bắn)', sum(okIdx), sum(ngIdx)), 'FontWeight', 'bold');

% --- 3. Doi chieu cao do Z_ground (LiDAR thuc do vs Mat doi chuan) ---
subplot(2, 2, 3);
plot(pt(inMask), pz_m(inMask), 'g.', 'MarkerSize', 7, 'DisplayName', 'Z_{LiDAR} mặt đất (Inliers)'); hold on;
plot(pt(outMask), pz_m(outMask), 'r^', 'MarkerSize', 5, 'MarkerFaceColor', 'r', 'DisplayName', 'Điểm vật cản bị RANSAC loại bỏ');
plot(pt, pz_true, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Cao độ mặt đồi chuẩn');
grid on; xlabel('Thời gian khảo sát [s]'); ylabel('Cao độ mặt đất Z [m]');
title(sprintf('3. Đối chiếu cao độ LiDAR vs Đồi chuẩn (MAE=%.1f cm, RMSE=%.1f cm)', zMaeCm, zRmseCm), 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 7.5);

% --- 4. Doi chieu do doc uoc luong Local RANSAC vs Do doc chuan ---
subplot(2, 2, 4);
plot(T.ID(okIdx), beta_true_ok, 'k--', 'LineWidth', 1.4, 'DisplayName', 'Độ dốc chuẩn mặt đồi \beta_{true}'); hold on;
plot(T.ID(okIdx), T.Beta_deg(okIdx), 'b-o', 'MarkerSize', 3.5, 'LineWidth', 1.3, ...
     'DisplayName', sprintf('Local RANSAC ước lượng (MAE = %.2f°)', betaMae));
if sum(ngIdx) > 0
    stem(T.ID(ngIdx), zeros(sum(ngIdx), 1) + 2.5, 'r^', 'filled', 'DisplayName', 'Vật cản khóa bắn');
end
grid on; ylim([0, 32]); xlim([1, height(T)]);
xlabel('Chỉ số điểm trên lưới gieo (ID = 1..110)'); ylabel('Độ dốc cục bộ \beta_i [°]');
title(sprintf('4. Đánh giá sai số độ dốc Local RANSAC (ArUco Land = %.1f cm)', landErrCm), 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 7.5);

sgtitle(sprintf('KẾT QUẢ GIAI ĐOẠN 1: KHẢO SÁT ĐỒI CONG 3D (%.2f ph | Pin 6S còn %.1f%% | %d hạt hợp lệ)', ...
    tAirMin, remPct6S, sum(okIdx)), 'FontSize', 13, 'FontWeight', 'bold');

%% FIGURE 2: DANH GIA BAM QUY DAO GD 1 CHUAN BAI BAO (MELITA ET AL., DRONES 2020)
plan1File = fullfile(baseDir, 'Mission_Hill_Stage1_Survey.plan');
if isfile(plan1File)
    P1 = jsondecode(fileread(plan1File));
    homeLat = P1.mission.plannedHomePosition(1);
    homeLon = P1.mission.plannedHomePosition(2);
    items = P1.mission.items;
    wpX1 = []; wpY1 = []; wpZ1 = [];
    for k = 1:numel(items)
        if iscell(items), it = items{k}; else, it = items(k); end
        if isfield(it, 'command') && (it.command == 16 || it.command == 22)
            pr = it.params;
            if iscell(pr)
                lat = pr{5}; lon = pr{6}; alt = pr{7};
            else
                lat = pr(5); lon = pr(6); alt = pr(7);
            end
            if ~isempty(lat) && ~isempty(lon) && ~isempty(alt) && ~isnan(lat) && ~isnan(lon)
                wpX1(end+1, 1) = (lon - homeLon) * cosd(homeLat) * 111320.0; %#ok<SAGROW>
                wpY1(end+1, 1) = (lat - homeLat) * 111320.0; %#ok<SAGROW>
                wpZ1(end+1, 1) = alt; %#ok<SAGROW>
            end
        end
    end

    if numel(wpX1) >= 2
        refX1 = [0; wpX1; 0];
        refY1 = [0; wpY1; 0];
        refZ1 = [wpZ1(1); wpZ1; wpZ1(end)];

        fl1 = (L.Z_m > 1.0);
        t1 = L.Time_s(fl1); x1 = L.X_m(fl1); y1 = L.Y_m(fl1); z1 = L.Z_m(fl1);
        nPts1 = numel(x1);
        cte1 = inf(nPts1, 1);
        zRef1 = nan(nPts1, 1);

        for s = 1:(numel(refX1) - 1)
            ax = refX1(s);   ay = refY1(s);   az = refZ1(s);
            bx = refX1(s+1); by = refY1(s+1); bz = refZ1(s+1);
            vx = bx - ax;    vy = by - ay;
            segLen2 = vx*vx + vy*vy;
            if segLen2 < 1e-9
                tProj = zeros(nPts1, 1);
            else
                tProj = max(0.0, min(1.0, ((x1 - ax)*vx + (y1 - ay)*vy) / segLen2));
            end
            dSeg2D = hypot(x1 - (ax + tProj*vx), y1 - (ay + tProj*vy));
            zCand  = az + tProj*(bz - az);
            % Dung khoang cach 3D de tranh nham doan RTL cat ngang cac dai quet 2D
            dSeg3D = hypot(dSeg2D, z1 - zCand);
            if s == 1
                best3D = dSeg3D;
                cte1 = dSeg2D;
                zRef1 = zCand;
            else
                better = dSeg3D < best3D;
                best3D(better) = dSeg3D(better);
                cte1(better) = dSeg2D(better);
                zRef1(better) = zCand(better);
            end
        end

        cte1Mean = mean(cte1);
        cte1Rmse = sqrt(mean(cte1.^2));
        cte1Max  = max(cte1);
        alt1Rmse = sqrt(mean((z1 - zRef1).^2));
        pct1_30  = 100.0 * mean(cte1 <= 0.30);

        fprintf('  [DRONES 2020 METRICS - GD 1] CTE Mean=%.3fm | RMSE=%.3fm | Max=%.3fm | <=0.3m: %.1f%% | Alt RMSE=%.3fm\n', ...
            cte1Mean, cte1Rmse, cte1Max, pct1_30, alt1Rmse);

        fig2 = figure('Name', 'Danh gia bam quy dao GD 1 (Chuan Drones 2020 - Melita et al.)', ...
                      'Color', 'w', 'Position', [90, 60, 1420, 820]);

        subplot(2, 2, 1);
        plot(refX1, refY1, 'b-', 'LineWidth', 1.6, 'DisplayName', 'Reference trajectory'); hold on;
        scatter(wpX1, wpY1, 28, [0.1 0.7 0.2], 'filled', 'DisplayName', 'Survey WPs');
        plot(x1, y1, 'r-', 'LineWidth', 1.2, 'DisplayName', 'Performed trajectory (UAV 5.0 kg)');
        grid on; axis equal tight;
        xlabel('Đông X [m]'); ylabel('Bắc Y [m]');
        title('1. Quỹ đạo khảo sát 2D (Reference vs. Performed)', 'FontWeight', 'bold');
        legend('Location', 'best', 'FontSize', 8);

        subplot(2, 2, 2);
        plot(t1, zRef1, 'r--', 'LineWidth', 1.4, 'DisplayName', 'Reference altitude [m]'); hold on;
        plot(t1, z1, 'b-', 'LineWidth', 1.2, 'DisplayName', 'Executed altitude [m]');
        grid on;
        xlabel('Thời gian bay [s]'); ylabel('Độ cao tương đối Z [m]');
        title(sprintf('2. Đối chiếu cao độ theo thời gian (RMSE = %.2f m)', alt1Rmse), 'FontWeight', 'bold');
        legend('Location', 'southeast', 'FontSize', 8);

        subplot(2, 2, 3);
        plot(t1, cte1, 'b-', 'LineWidth', 1.1, 'DisplayName', 'Cross-track error e_{CT}(t)'); hold on;
        yline(0.30, 'g--', '0.30 m', 'LineWidth', 1.2, 'HandleVisibility', 'off');
        yline(cte1Mean, 'r:', sprintf('Mean = %.2f m', cte1Mean), 'LineWidth', 1.2, 'HandleVisibility', 'off');
        grid on;
        xlabel('Thời gian bay [s]'); ylabel('Cross-track error [m]');
        title(sprintf('3. Sai số bám ngang GĐ 1 (Max = %.2f m, RMSE = %.2f m)', cte1Max, cte1Rmse), 'FontWeight', 'bold');
        legend('Location', 'northeast', 'FontSize', 8);

        subplot(2, 2, 4);
        histogram(cte1, 25, 'FaceColor', [0.2 0.5 0.85], 'EdgeColor', 'w', 'Normalization', 'probability'); hold on;
        xline(0.30, 'g--', '0.30 m', 'LineWidth', 1.5);
        xline(cte1Mean, 'r-', sprintf('Mean = %.2f m', cte1Mean), 'LineWidth', 1.5);
        grid on;
        xlabel('Cross-track error [m]'); ylabel('Tần suất tương đối');
        title(sprintf('4. Phân bố Cross-track Error GĐ 1 (≤0.30m: %.1f%%)', pct1_30), 'FontWeight', 'bold');

        sgtitle('ĐÁNH GIÁ BÁM QUỸ ĐẠO GIAI ĐOẠN 1 (CHUẨN BÀI BÁO MELITA ET AL., DRONES 2020)', ...
            'FontSize', 13, 'FontWeight', 'bold');
    end
end
