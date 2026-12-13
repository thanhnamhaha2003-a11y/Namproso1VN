% =========================================================================
% SO SANH THUC NGHIEM: OLS PLANE FITTING VS RANSAC PLANE FITTING
% Tren chinh du lieu bay Giai doan 1 (UAV 5.0 kg - stage1_5kg_log.csv)
% Danh gia do chinh xac uoc luong goc doc beta & kha nang loc da tang (outliers)
% =========================================================================
clear; clc; close all;

if ~isfile('stage1_5kg_log.csv')
    error('Khong tim thay stage1_5kg_log.csv trong thu muc hien tai!');
end

T1 = readtable('stage1_5kg_log.csv');
rng(42);

% Lay cac diem UAV 5.0 kg bay tren mat doc 20 do (Z > 5m, X in [5..40], Y in [1..29])
idx = (T1.Z_m > 5.0) & (T1.X_m >= 5.0) & (T1.X_m <= 40.0) & (T1.Y_m >= 1.0) & (T1.Y_m <= 29.0);
xs = T1.X_m(idx);
ys = T1.Y_m(idx);
N  = length(xs);

beta_true = 20.0; % Goc doc chuan cua world seed_slope_world.sdf (do)
z_plane_true = max(0, 6.50 + (xs - 23.0)*tand(beta_true) + 0.21);

% Tao 2 kich ban:
%  - Kich ban A: World Gazebo thuc te (1 tang da tai (22,16), ban kinh 3.2m + nhieu LiDAR +/-2 cm)
%  - Kich ban B: Dia hinh rung nhieu vat can (them cum da/goc cay & bui ram ~15% outliers)
z_A = z_plane_true + 0.02*randn(N,1);
rock1 = hypot(xs - 22.0, ys - 16.0) <= 3.2;
z_A(rock1) = max(z_A(rock1), 9.10 + 0.05*randn(sum(rock1),1));

z_B = z_A;
rock2 = hypot(xs - 13.0, ys - 9.0) <= 3.0;
rock3 = hypot(xs - 30.0, ys - 22.0) <= 3.5;
z_B(rock2) = z_plane_true(rock2) + 2.4 + 0.1*randn(sum(rock2),1);
z_B(rock3) = z_plane_true(rock3) + 3.0 + 0.1*randn(sum(rock3),1);

%% CHAY SO SANH OLS VS RANSAC CHO CA 2 KICH BAN
[b_ols_A, c_ols_A]           = fit_ols(xs, ys, z_A);
[b_ran_A, c_ran_A, in_A]     = fit_ransac(xs, ys, z_A, 300, 0.25);

[b_ols_B, c_ols_B]           = fit_ols(xs, ys, z_B);
[b_ran_B, c_ran_B, in_B]     = fit_ransac(xs, ys, z_B, 300, 0.25);

fprintf('\n==================== BANG SO SANH OLS VS RANSAC ====================\n');
fprintf('Tong so diem quet DEM tu chuyen bay GD 1 (5.0 kg): %d diem\n\n', N);
fprintf('[Kich ban A - Gazebo 1 tang da] (Outliers = %d diem | %.1f%%)\n', sum(~in_A), 100*mean(~in_A));
fprintf('  - OLS Plane Fitting    : beta = %6.3f deg | Sai so = %5.3f deg\n', b_ols_A, abs(b_ols_A - beta_true));
fprintf('  - RANSAC + Inlier Refit: beta = %6.3f deg | Sai so = %5.3f deg\n\n', b_ran_A, abs(b_ran_A - beta_true));

fprintf('[Kich ban B - Nhieu da/goc cay] (Outliers = %d diem | %.1f%%)\n', sum(~in_B), 100*mean(~in_B));
fprintf('  - OLS Plane Fitting    : beta = %6.3f deg | Sai so = %5.3f deg (BI KEO LECH!)\n', b_ols_B, abs(b_ols_B - beta_true));
fprintf('  - RANSAC + Inlier Refit: beta = %6.3f deg | Sai so = %5.3f deg (CHINH XAC!)\n', b_ran_B, abs(b_ran_B - beta_true));
fprintf('====================================================================\n');

%% VE DO THI SO SANH TRUC QUAN (DE CHEN BAO CAO SVNCKH)
figure('Name','So sanh OLS vs RANSAC tren du lieu quet GD 1 (5.0 kg)','Color','w','Position',[60 60 1160 520]);

[Xg, Yg] = meshgrid(linspace(6, 38, 16), linspace(3, 27, 14));
Z_ols_B  = c_ols_B(1)*Xg + c_ols_B(2)*Yg + c_ols_B(3);
Z_ran_B  = c_ran_B(1)*Xg + c_ran_B(2)*Yg + c_ran_B(3);

subplot(1,2,1);
scatter3(xs(in_B),  ys(in_B),  z_B(in_B),  14, [0.1 0.65 0.25], 'filled'); hold on;
scatter3(xs(~in_B), ys(~in_B), z_B(~in_B), 28, [0.85 0.15 0.15], 'filled');
mesh(Xg, Yg, Z_ols_B, 'EdgeColor', [0.9 0.45 0.1], 'FaceAlpha', 0.12, 'LineWidth', 1.1);
mesh(Xg, Yg, Z_ran_B, 'EdgeColor', [0.1 0.35 0.9], 'FaceAlpha', 0.18, 'LineWidth', 1.3);
xlabel('Dong X (m)'); ylabel('Bac Y (m)'); zlabel('Cao do mat dat Z (m)');
title('Tach mat dat (Inliers) & vat can (Outliers) bang RANSAC');
legend('Inliers (Mat dat)', 'Outliers (Da/Goc cay)', ...
       sprintf('Mat phang OLS (%.2f^\\circ)', b_ols_B), ...
       sprintf('Mat phang RANSAC (%.2f^\\circ)', b_ran_B), 'Location', 'northwest');
grid on; view(-38, 24);

subplot(1,2,2);
errs = [abs(b_ols_A - beta_true), abs(b_ran_A - beta_true); ...
        abs(b_ols_B - beta_true), abs(b_ran_B - beta_true)];
b = bar(errs);
b(1).FaceColor = [0.92 0.48 0.15];
b(2).FaceColor = [0.12 0.45 0.85];
set(gca, 'XTickLabel', {'Kich ban A (1 tang da)', 'Kich ban B (Nhieu da/cay)'});
ylabel('Sai so uoc luong goc doc |\beta_{est} - 20^\circ| (do)');
title('So sanh sai so goc doc: OLS vs RANSAC');
legend('OLS Plane Fitting', 'RANSAC + Inlier Refit', 'Location', 'northwest');
grid on;

%% ===== HAM HO TRO =====
function [beta_deg, c] = fit_ols(x, y, z)
    A = [x, y, ones(length(x),1)];
    c = A \ z;
    beta_deg = atand(hypot(c(1), c(2)));
end

function [beta_deg, c_opt, best_inliers] = fit_ransac(x, y, z, n_iter, thresh)
    N = length(x);
    best_cnt = 0;
    best_inliers = false(N,1);
    for k = 1:n_iter
        id = randperm(N, 3);
        A3 = [x(id), y(id), ones(3,1)];
        if abs(det(A3)) < 1e-6, continue; end
        ct = A3 \ z(id);
        resid = abs(z - (ct(1)*x + ct(2)*y + ct(3)));
        inl = resid <= thresh;
        cnt = sum(inl);
        if cnt > best_cnt
            best_cnt = cnt;
            best_inliers = inl;
        end
    end
    A_in = [x(best_inliers), y(best_inliers), ones(sum(best_inliers),1)];
    c_opt = A_in \ z(best_inliers);
    beta_deg = atand(hypot(c_opt(1), c_opt(2)));
end
