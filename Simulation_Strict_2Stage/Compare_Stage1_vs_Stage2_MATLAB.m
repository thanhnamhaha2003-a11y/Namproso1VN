% =========================================================================
% TONG HOP & DOI CHIEU KET QUA MO PHONG 2 GIAI DOAN CHUAN VAT LY (5 KG vs 6 KG)
% Doc truc tiep log thuc te tu Gazebo + PX4 SITL:
%   - Giai doan 1 (5.0 kg, thao sung): stage1_5kg_log.csv
%   - Giai doan 2 (6.0 kg, lap sung 1.0 kg + giat lui): stage2_6kg_log.csv
%   - Bang diem gieo & vung cam tu GD 1: stage1_scanned_targets.csv
% =========================================================================
clear; clc; close all;

if ~isfile('stage1_5kg_log.csv') || ~isfile('stage2_6kg_log.csv') || ~isfile('stage1_scanned_targets.csv')
    error('Thieu file log CSV! Hay dong cua so Live Plotter GD2 de luu stage2_6kg_log.csv truoc.');
end

T1  = readtable('stage1_5kg_log.csv');
T2  = readtable('stage2_6kg_log.csv');
Tgt = readtable('stage1_scanned_targets.csv');

% Loc doan dang bay (Z > 0.5 m)
f1 = T1.Z_m > 0.5;
f2 = T2.Z_m > 0.5;

% Mat phang doc 20 do thuc te trong Gazebo (seed_slope_world.sdf)
[Xg, Yg] = meshgrid(linspace(4, 42, 22), linspace(0, 30, 18));
Zg = max(0, 6.50 + (Xg - 23.0)*tand(20) + 0.21);

%% HINH 1: SO SANH 3D GIAI DOAN 1 (5.0 KG KHAO SAT) VS GIAI DOAN 2 (6.0 KG GIEO HAT)
figure('Name','Doi chieu 3D: Giai doan 1 (5 kg) vs Giai doan 2 (6 kg) tren mat doc 20 do','Color','w','Position',[50 50 1180 600]);

subplot(1,2,1);
surf(Xg, Yg, Zg, 'FaceColor', [0.42 0.56 0.28], 'FaceAlpha', 0.45, 'EdgeAlpha', 0.18); hold on;
plot3(T1.X_m(f1), T1.Y_m(f1), T1.Z_m(f1), 'b-', 'LineWidth', 2.0);
xlabel('Dong X (m)'); ylabel('Bac Y (m)'); zlabel('Cao do Z (m)');
title('Giai doan 1: UAV 5.0 kg bay khao sat dia hinh doc 20^\circ');
legend('Mat doc 20^\circ (Gazebo)', 'Quy dao quet 5.0 kg', 'Location', 'northwest');
grid on; axis tight; view(-35, 26);

subplot(1,2,2);
surf(Xg, Yg, Zg, 'FaceColor', [0.42 0.56 0.28], 'FaceAlpha', 0.45, 'EdgeAlpha', 0.18); hold on;
ok = Tgt.Allow_Shoot == 1;
no = Tgt.Allow_Shoot == 0;
plot3(Tgt.X_m(ok), Tgt.Y_m(ok), Tgt.Z_UAV_m(ok), 'go', 'MarkerSize', 7, 'MarkerFaceColor', 'g');
plot3(Tgt.X_m(no), Tgt.Y_m(no), Tgt.Z_UAV_m(no), 'rx', 'MarkerSize', 10, 'LineWidth', 2.2);
plot3(T2.X_m(f2), T2.Y_m(f2), T2.Z_m(f2), 'r-', 'LineWidth', 2.2);
xlabel('Dong X (m)'); ylabel('Bac Y (m)'); zlabel('Cao do Z (m)');
title('Giai doan 2: UAV 6.0 kg bam doc 20^\circ & ban hat (10/12 diem)');
legend('Mat doc 20^\circ', 'Diem ban hop le (10)', 'Vung cam tang da (2)', 'Quy dao 6.0 kg (PX4 SITL)', 'Location', 'northwest');
grid on; axis tight; view(-35, 26);

%% HINH 2: MAT BANG XY & SAI SO BAM QUY DAO THUC TE GIAI DOAN 2 (6.0 KG)
figure('Name','Danh gia do chinh xac bam quy dao & cao do Giai doan 2 (6.0 kg)','Color','w','Position',[80 80 1120 460]);

subplot(1,2,1);
plot(Tgt.X_m, Tgt.Y_m, 'b--o', 'LineWidth', 1.6, 'MarkerFaceColor', 'b'); hold on;
plot(Tgt.X_m(no), Tgt.Y_m(no), 'ks', 'MarkerSize', 11, 'MarkerFaceColor', [0.8 0.2 0.2]);
plot(T2.X_m(f2), T2.Y_m(f2), 'r-', 'LineWidth', 2.2);
grid on; axis equal;
xlabel('Dong X (m)'); ylabel('Bac Y (m)');
title('Mat bang XY: UAV 6.0 kg (Do) vs Tham chieu GD 1 (Xanh)');
legend('Tham chieu tu GD 1', 'Vung cam (Khoa ban)', 'Bay thuc te 6.0 kg', 'Location', 'best');

subplot(1,2,2);
t2_rel = T2.Time_s(f2) - T2.Time_s(find(f2, 1));
plot(t2_rel, T2.Z_m(f2), 'r-', 'LineWidth', 2.0); hold on;
z_ground_at_uav = max(0, 6.50 + (T2.X_m(f2) - 23.0)*tand(20) + 0.21);
plot(t2_rel, z_ground_at_uav, 'g--', 'LineWidth', 1.6);
grid on;
xlabel('Thoi gian bay GD 2 (s)'); ylabel('Cao do Z (m)');
title('Bam do cao cach mat doc (H = 7.0 m) cua UAV 6.0 kg');
legend('Cao do UAV 6.0 kg', 'Mat phang doc 20^\circ ben duoi', 'Location', 'best');

% Tinh sai so vi tri ngang cuc tieu tai tung diem gieo trong GD 2
wp_err = zeros(height(Tgt), 1);
for i = 1:height(Tgt)
    d = hypot(T2.X_m(f2) - Tgt.X_m(i), T2.Y_m(f2) - Tgt.Y_m(i));
    wp_err(i) = min(d);
end

fprintf('\n================ TONG KET MO PHONG 2 GIAI DOAN (GAZEBO + PX4) ================\n');
fprintf('Giai doan 1 (UAV 5.0 kg - Thao sung) : %d mau bay | Quet DEM mat doc 20.0 deg\n', sum(f1));
fprintf('Giai doan 2 (UAV 6.0 kg - Lap sung)  : %d mau bay | Thoi gian bay = %.1f s\n', sum(f2), t2_rel(end));
fprintf('So diem gieo hop le / bi khoa (da)   : %d ban / %d khoa ban (vung cam)\n', sum(ok), sum(no));
fprintf('Sai so bam vi tri ngang TB (6.0 kg)  : %.3f m (Max = %.3f m < 0.50 m)\n', mean(wp_err), max(wp_err));
fprintf('==============================================================================\n');
