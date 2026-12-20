%% PHAN TICH KET QUA TRANH VAT CAN CHU DONG REAL-TIME TREN GAZEBO (RPLiDAR A1M8 + CAMERA 45 DEG)
%  Du lieu dau vao: avoidance_a1m8_cam45_log.csv (tu Run_Obstacle_Avoidance_A1M8_Cam45.py)
clear; clc; close all;

baseDir = 'F:\Dự án Drone bắn hạt giống\Simulation_Realistic_Hill_100Seeds';
logFile = fullfile(baseDir, 'avoidance_a1m8_cam45_log.csv');

if ~isfile(logFile)
    error('Chua co avoidance_a1m8_cam45_log.csv! Hay chay Run_Obstacle_Avoidance_A1M8_Cam45.py tren world realistic_hill_avoidance truoc.');
end

L = readtable(logFile);
trees = [12.0, 0.0; 22.0, 0.6; 30.0, -0.6]; % Toa do 3 cay cao 16m trong Gazebo
r_trunk = 0.70;
r_safe  = 2.00;

% Tinh khoang cach nho nhat thuc te toi tam va be mat 3 than cay
min_clear = inf(height(L), 1);
for i = 1:size(trees, 1)
    d = hypot(L.X_m - trees(i,1), L.Y_m - trees(i,2)) - r_trunk;
    min_clear = min(min_clear, d);
end
dMinOverall = min(min_clear);
pctAvoid    = 100.0 * mean(L.Avoid_Active == 1);

fprintf('==========================================================================\n');
fprintf('  BAO CAO TRANH VAT CAN CHU DONG GAZEBO (RPLiDAR A1M8 + CAMERA 45 DEG)\n');
fprintf('==========================================================================\n');
fprintf('  Tong thoi gian bay vuot 3 cay cao   : %.1f s\n', max(L.Time_s) - min(L.Time_s));
fprintf('  Khoang cach an toan nho nhat (d_min): %.2f m (Nguong va cham = 0.0 m -> %s)\n', ...
    dMinOverall, string(ternary(dMinOverall > 0.5, 'AN TOAN TUYET DOI', 'CANH BAO')));
fprintf('  Ty le thoi gian kich hoat ne tranh  : %.1f%%\n', pctAvoid);
fprintf('==========================================================================\n');

fig = figure('Name', 'Ket qua tranh vat can chu dong Gazebo (A1M8 + Camera 45 deg)', ...
             'Color', 'w', 'Position', [70, 60, 1420, 800]);

% --- 1. Quy dao 2D ne tranh 3 than cay cao ---
subplot(2, 2, 1);
plot([0 38], [0 0], 'k--', 'LineWidth', 1.3, 'DisplayName', 'Đường bay thẳng ban đầu (Va chạm)'); hold on;
plot(L.X_m, L.Y_m, 'b-', 'LineWidth', 2.0, 'DisplayName', 'Quỹ đạo né tránh thực tế (PX4 + A1M8/Cam45)');
avIdx = (L.Avoid_Active == 1);
scatter(L.X_m(avIdx), L.Y_m(avIdx), 20, 'r', 'filled', 'DisplayName', 'Đoạn kích hoạt lực đẩy APF/VFH');
th = linspace(0, 2*pi, 60);
for i = 1:size(trees, 1)
    fill(trees(i,1) + r_trunk*cos(th), trees(i,2) + r_trunk*sin(th), [0.45 0.25 0.1], ...
         'EdgeColor', 'k', 'DisplayName', sprintf('Thân cây #%d (r=0.7m)', i));
    plot(trees(i,1) + r_safe*cos(th), trees(i,2) + r_safe*sin(th), 'g:', 'LineWidth', 1.2, 'HandleVisibility', 'off');
end
grid on; axis equal; xlim([-1 40]); ylim([-3.5 10.5]);
xlabel('Đông X [m]'); ylabel('Bắc Y [m]');
title(sprintf('1. Quỹ đạo né tránh 2D qua 3 thân cây cao (d_{min} = %.2f m)', dMinOverall), 'FontWeight', 'bold');
legend('Location', 'southoutside', 'NumColumns', 3, 'FontSize', 7.2);

% --- 2. Quy dao 3D tren nen doi + 3 than cay cao 16m ---
subplot(2, 2, 2);
[Xg, Yg] = meshgrid(linspace(0, 40, 35), linspace(-6, 6, 15));
dx = max(0, Xg - 4.0);
Zg = max(0, 0.0052*(dx.^2) + 0.10*dx + 1.4*sin((Yg - 4.0)/7.0).*min(1.0, dx/8.0));
surf(Xg, Yg, Zg, 'EdgeColor', 'none', 'FaceAlpha', 0.55); hold on; colormap(gca, parula);
plot3(L.X_m, L.Y_m, L.Z_m, 'b-', 'LineWidth', 2.0, 'DisplayName', 'Quỹ đạo UAV 6.0 kg');
[cx, cy, cz] = cylinder(r_trunk, 20);
for i = 1:size(trees, 1)
    zg_t = max(0, 0.0052*max(0,trees(i,1)-4)^2 + 0.10*max(0,trees(i,1)-4));
    surf(cx + trees(i,1), cy + trees(i,2), cz*16 + zg_t, 'FaceColor', [0.45 0.25 0.1], 'EdgeColor', 'none');
end
grid on; view(-35, 25); xlabel('Đông X [m]'); ylabel('Bắc Y [m]'); zlabel('Cao độ Z [m]');
title('2. Mô phỏng 3D né tránh 3 thân cây cao 16 m trên sườn đồi', 'FontWeight', 'bold');

% --- 3. Khoang cach vat can (Raw A1M8 vs Fused A1M8+Cam45) theo thoi gian ---
subplot(2, 2, 3);
plot(L.Time_s, L.Min_LiDAR_m, 'c-', 'LineWidth', 1.1, 'DisplayName', 'RPLiDAR A1M8 (Thô)'); hold on;
plot(L.Time_s, L.Fused_Dist_m, 'b-', 'LineWidth', 1.6, 'DisplayName', 'Hợp nhất A1M8 + Camera 45°');
plot(L.Time_s, min_clear, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Khoảng cách thực tới bề mặt cây');
yline(4.6, 'r--', 'Ngưỡng kích hoạt né (4.6 m)', 'LineWidth', 1.2, 'HandleVisibility', 'off');
yline(1.0, 'm:', 'Ngưỡng nguy hiểm (1.0 m)', 'LineWidth', 1.2, 'HandleVisibility', 'off');
grid on; ylim([0, 12.5]); xlabel('Thời gian [s]'); ylabel('Khoảng cách [m]');
title('3. Khoảng cách đo cảm biến hợp nhất & Khoảng cách thực tới thân cây', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8);

% --- 4. Tin hieu dieu khien ne ngang Vy(t) ---
subplot(2, 2, 4);
plot(L.Time_s, L.Vy_Cmd_ms, 'r-', 'LineWidth', 1.6, 'DisplayName', 'Lệnh vận tốc né ngang V_y(t) [m/s]'); hold on;
area(L.Time_s, L.Avoid_Active * 2.5, 'FaceColor', [1 0.85 0.85], 'EdgeColor', 'none', 'FaceAlpha', 0.5, ...
     'DisplayName', 'Vùng kích hoạt né tránh (APF/VFH)');
grid on; xlabel('Thời gian [s]'); ylabel('Vận tốc điều khiển V_y [m/s]');
title('4. Đáp ứng lệnh điều khiển né ngang thời gian thực (10 Hz)', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8);

sgtitle('KIỂM CHỨNG TRÁNH VẬT CẢN CHỦ ĐỘNG REAL-TIME TRÊN GAZEBO (RPLiDAR A1M8 + CAMERA 45°)', ...
    'FontSize', 13, 'FontWeight', 'bold');

function out = ternary(cond, a, b)
    if cond, out = a; else, out = b; end
end
