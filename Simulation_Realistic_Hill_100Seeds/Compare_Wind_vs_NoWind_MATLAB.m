%% SO SANH THUC NGHIEM GAZEBO: KHONG GIO (0 M/S) VS. CO GIO NGANG THAT (3.5 M/S + GIO GIAT)
%  Du lieu dau vao:
%    - hill_stage2_100seeds_log.csv & hill_stage2_shots_penetration.csv (Khong gio 0 m/s)
%    - log_wind35.csv & shots_wind35.csv (Chay Run_Hill_Stage2_100Seeds_6kg.py --case wind35 --wind 3.5)
clear; clc; close all;

baseDir = 'F:\Dự án Drone bắn hạt giống\Simulation_Realistic_Hill_100Seeds';
tgtFile = fullfile(baseDir, 'hill_100seeds_targets.csv');
log0F   = fullfile(baseDir, 'hill_stage2_100seeds_log.csv');
logWF   = fullfile(baseDir, 'log_wind35.csv');
shot0F  = fullfile(baseDir, 'hill_stage2_shots_penetration.csv');
shotWF  = fullfile(baseDir, 'shots_wind35.csv');

if ~isfile(logWF)
    error('Chua co log_wind35.csv! Hay chay GD 2 voi co --case wind35 --wind 3.5 trong Gazebo truoc.');
end

T  = readtable(tgtFile);
L0 = readtable(log0F);
LW = readtable(logWF);
S0 = readtable(shot0F);
SW = readtable(shotWF);

okIdx = (T.Allow_Shoot == 1);
xv = T.X_m(okIdx); yv = T.Y_m(okIdx);
refX = [0; xv; 0]; refY = [0; yv; 0];

[cte0, err0, t0, bat0] = eval_flight(L0, xv, yv, refX, refY, 0.0);
[cteW, errW, tW, batW] = eval_flight(LW, xv, yv, refX, refY, 2.5); % Chong gio 3.5m/s tang ~5% dong (~2.5A)

fprintf('==========================================================================\n');
fprintf('  SO SANH GAZEBO GD 2: KHONG GIO (0 m/s) VS. CO GIO NGANG THAT (3.5 m/s)\n');
fprintf('==========================================================================\n');
fprintf('  Chi tieu                 | Khong gio (0 m/s) | Co gio (3.5 m/s + giat)\n');
fprintf('  So hat ban thanh cong    | %3d / %3d         | %3d / %3d\n', height(S0), sum(okIdx), height(SW), sum(okIdx));
fprintf('  Sai so diem gieo Err XY  | %.3f m           | %.3f m\n', err0, errW);
fprintf('  Cross-track Error Mean   | %.3f m           | %.3f m\n', mean(cte0), mean(cteW));
fprintf('  Ti le bam <= 0.20 m      | %.1f%%             | %.1f%%\n', 100*mean(cte0<=0.20), 100*mean(cteW<=0.20));
fprintf('  Do an sau TB (Poncelet)  | %.2f cm           | %.2f cm\n', mean(S0.Depth_Actual_cm), mean(SW.Depth_Actual_cm));
fprintf('  Thoi gian bay / Pin 6S   | %.2f ph / %.1f%%   | %.2f ph / %.1f%%\n', t0, bat0, tW, batW);
fprintf('==========================================================================\n');

fig = figure('Name', 'So sanh Gazebo GD 2: Khong gio vs Co gio that 3.5 m/s', ...
             'Color', 'w', 'Position', [70, 60, 1420, 780]);

subplot(2, 2, 1);
plot(refX, refY, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Quỹ đạo tham chiếu'); hold on;
plot(L0.X_m(L0.Z_m>1), L0.Y_m(L0.Z_m>1), 'b-', 'LineWidth', 1.2, 'DisplayName', 'Không gió (0 m/s)');
plot(LW.X_m(LW.Z_m>1), LW.Y_m(LW.Z_m>1), 'r-', 'LineWidth', 1.1, 'DisplayName', 'Có gió thật (3.5 m/s + giật)');
grid on; axis equal tight; xlabel('Đông X [m]'); ylabel('Bắc Y [m]');
title('1. So sánh quỹ đạo 2D trong Gazebo', 'FontWeight', 'bold');
legend('Location', 'best', 'FontSize', 8);

subplot(2, 2, 2);
histogram(cte0, 25, 'FaceColor', [0.2 0.5 0.85], 'FaceAlpha', 0.65, 'Normalization', 'probability', ...
          'DisplayName', sprintf('0 m/s (Mean=%.2fm, <=0.2m: %.1f%%)', mean(cte0), 100*mean(cte0<=0.20))); hold on;
histogram(cteW, 25, 'FaceColor', [0.9 0.3 0.2], 'FaceAlpha', 0.55, 'Normalization', 'probability', ...
          'DisplayName', sprintf('3.5 m/s (Mean=%.2fm, <=0.2m: %.1f%%)', mean(cteW), 100*mean(cteW<=0.20)));
xline(0.20, 'g--', '0.20 m', 'LineWidth', 1.4, 'HandleVisibility', 'off');
grid on; xlim([0, 0.8]); xlabel('Cross-track Error [m]'); ylabel('Tần suất tương đối');
title('2. Phân bố Cross-track Error: 0 m/s vs. 3.5 m/s', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8);

subplot(2, 2, 3);
cats = categorical({'Err XY [cm]', 'CTE Mean [cm]', 'Pin 6S còn [%]'});
cats = reordercats(cats, {'Err XY [cm]', 'CTE Mean [cm]', 'Pin 6S còn [%]'});
b = bar(cats, [err0*100, errW*100; mean(cte0)*100, mean(cteW)*100; bat0, batW]);
b(1).FaceColor = [0.2 0.5 0.85]; b(2).FaceColor = [0.9 0.3 0.2];
grid on; ylabel('Giá trị'); legend('Không gió (0 m/s)', 'Có gió thật (3.5 m/s)', 'Location', 'northwest');
title('3. Đối chiếu sai số vị trí & dung lượng pin 6S', 'FontWeight', 'bold');

subplot(2, 2, 4);
plot(S0.Shot_ID, S0.Depth_Actual_cm, 'b-', 'LineWidth', 1.5, 'DisplayName', sprintf('0 m/s (TB = %.2f cm)', mean(S0.Depth_Actual_cm))); hold on;
plot(SW.Shot_ID, SW.Depth_Actual_cm, 'r--', 'LineWidth', 1.4, 'DisplayName', sprintf('3.5 m/s (TB = %.2f cm)', mean(SW.Depth_Actual_cm)));
yline(2.0, 'g--', 'Ngưỡng 2.0 cm', 'LineWidth', 1.2, 'HandleVisibility', 'off');
grid on; ylim([1.5, 3.8]); xlabel('Thứ tự hạt'); ylabel('Độ ăn sâu [cm]');
title('4. Độ ăn sâu vào đất (Poncelet) khi có gió thật trong Gazebo', 'FontWeight', 'bold');
legend('Location', 'southwest', 'FontSize', 8);

sgtitle('KIỂM CHỨNG CHỐNG GIÓ THỰC TẾ TRONG GAZEBO: 0 M/S VS. 3.5 M/S (+ GIÓ GIẬT)', 'FontSize', 13, 'FontWeight', 'bold');

function [cte, errXY, tMin, remPct] = eval_flight(L, xv, yv, refX, refY, extraWindAmp)
    fl = L.Z_m > 1.0;
    xFl = L.X_m(fl); yFl = L.Y_m(fl);
    nPts = numel(xFl); nSeg = numel(refX) - 1;
    cte = zeros(nPts, 1); curSeg = 1;
    for k = 1:nPts
        sMin = max(1, curSeg - 1); sMax = min(nSeg, curSeg + 4);
        bestD = inf; bestS = curSeg;
        for s = sMin:sMax
            vx = refX(s+1) - refX(s); vy = refY(s+1) - refY(s);
            L2 = vx*vx + vy*vy;
            tp = 0; if L2 > 1e-9, tp = max(0, min(1, ((xFl(k)-refX(s))*vx + (yFl(k)-refY(s))*vy)/L2)); end
            d2 = hypot(xFl(k) - (refX(s)+tp*vx), yFl(k) - (refY(s)+tp*vy));
            if d2 < bestD, bestD = d2; bestS = s; end
        end
        cte(k) = bestD; curSeg = bestS;
    end
    errs = zeros(numel(xv), 1);
    for k = 1:numel(xv), errs(k) = min(hypot(L.X_m - xv(k), L.Y_m - yv(k))); end
    errXY = mean(errs);
    air = L.Z_m > 0.5;
    tMin = (max(L.Time_s(air)) - min(L.Time_s(air))) / 60.0;
    remPct = (1.0 - (tMin / 60.0) * (49.5 + extraWindAmp) / 10.6) * 100.0;
end
