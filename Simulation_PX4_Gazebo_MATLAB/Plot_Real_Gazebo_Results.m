% =========================================================================
% VE DO THI SO SANH QUY DAO BAY THUC TE TU PX4 SITL GAZEBO VS THAM CHIEU
% Chay tren MATLAB sau khi ubuntu_live_tracker.py da luu gazebo_real_flight_log.csv
% =========================================================================
clear; clc; close all;

if ~isfile('gazebo_real_flight_log.csv') || ~isfile('mission_waypoints.csv')
    error('Chua co gazebo_real_flight_log.csv! Hay chay ubuntu_live_tracker.py ben Ubuntu trong luc bay QGC truoc.');
end

T_wp  = readtable('mission_waypoints.csv');
T_log = readtable('gazebo_real_flight_log.csv');

% Ve lai mat dia hinh 3D tu Stage1
[X, Y] = meshgrid(0:1:40, 0:1:30);
Z = 0.25*X + 0.004*(X.^2) + 1.8*sin(Y/8);
[dzdx, dzdy] = gradient(Z, 1, 1);
Slope_deg = atand(hypot(dzdx, dzdy));

%% HINH 1: SO SANH 3D QUY DAO BAY THAT PX4 SITL (DO) VS THAM CHIEU (XANH)
figure('Name','So sanh 3D: Quy dao bay thuc te PX4 SITL Gazebo vs Tham chieu','Color','w','Position',[60 60 1050 620]);
surf(X, Y, Z, Slope_deg, 'EdgeAlpha', 0.2, 'FaceAlpha', 0.75); hold on;
colormap(turbo); cb = colorbar; cb.Label.String = 'Do doc dia hinh \beta (do)';

plot3(T_wp.X_m, T_wp.Y_m, T_wp.Z_UAV_m, 'b--o', 'LineWidth', 2.0, 'MarkerFaceColor', 'b');
plot3(T_log.X_m, T_log.Y_m, T_log.Z_m, 'r-', 'LineWidth', 2.6);

xlabel('Dong X (m)'); ylabel('Bac Y (m)'); zlabel('Cao do Z (m)');
title('So sanh 3D: Quy dao bay thuc te PX4 SITL Gazebo (Do) vs Tham chieu (Xanh)');
legend('Dia hinh doc \beta','Quy dao tham chieu (MATLAB)','Quy dao bay thuc te (PX4 SITL Gazebo)','Location','best');
grid on; axis tight; view(-35, 28);

%% HINH 2: MAT BANG XY & CAO DO Z THEO THOI GIAN
figure('Name','So sanh 2D XY & Cao do bay thuc te PX4 SITL','Color','w','Position',[100 100 1120 460]);
subplot(1,2,1);
plot(T_wp.X_m, T_wp.Y_m, 'b--o', 'LineWidth', 1.8, 'MarkerFaceColor', 'b'); hold on;
plot(T_log.X_m, T_log.Y_m, 'r-', 'LineWidth', 2.3);
grid on; axis equal;
xlabel('Dong X (m)'); ylabel('Bac Y (m)');
title('Mat bang XY: Bay thuc te PX4 SITL vs Tham chieu');
legend('Tham chieu (MATLAB)','Bay thuc te (PX4 SITL)','Location','best');

subplot(1,2,2);
plot(T_log.Time_s, T_log.Z_m, 'r-', 'LineWidth', 2.2); hold on;
yline(7.0, 'b--', 'LineWidth', 1.5, 'Label', 'Muc cao ban 7.0 m');
grid on;
xlabel('Thoi gian bay (s)'); ylabel('Cao do Z (m)');
title('Bien thien cao do bay thuc te trong Gazebo');

if isfile('gazebo_wp_results.csv')
    T_res = readtable('gazebo_wp_results.csv');
    valid_err = T_res.Real_Err_m(~isnan(T_res.Real_Err_m));
    fprintf('\n=== THONG KE BAY THUC TE TRONG GAZEBO ===\n');
    fprintf('Tong thoi gian bay       : %.1f giay (%d mau quy dao)\n', T_log.Time_s(end), height(T_log));
    fprintf('So diem gieo da di qua   : %d / %d\n', sum(T_res.Visited), height(T_res));
    if ~isempty(valid_err)
        fprintf('Sai so vi tri ngang TB   : %.2f m (Max: %.2f m)\n', mean(valid_err), max(valid_err));
    end
end
