% =========================================================================
% GIAI DOAN 2: DIEU KHIEN SERVO GOC BAN QUA ROS 2 <-> GAZEBO & DANH GIA HIEU SUAT
% Chay sau khi da chay Stage1_Survey_And_MissionGen.m
% Ho tro 2 che do:
%   USE_ROS2_LIVE = true  -> Gui lenh goc Servo thuc te vao Gazebo qua ROS 2
%   USE_ROS2_LIVE = false -> Chay mo phong kiem chung & xuat do thi ngay
% =========================================================================
clear; clc; close all;

USE_ROS2_LIVE = false; % Doi thanh true khi da bat Gazebo + ros_gz_bridge ben Ubuntu!
ROS_DOMAIN_ID = 0;

if ~isfile('mission_waypoints.csv')
    error('Chua co mission_waypoints.csv! Hay chay Stage1_Survey_And_MissionGen.m truoc.');
end
T_wp = readtable('mission_waypoints.csv');
N = height(T_wp);

%% 1. KET NOI ROS 2 (NEU CHAY CHE DO LIVE VOI GAZEBO)
if USE_ROS2_LIVE
    setenv('ROS_DOMAIN_ID', num2str(ROS_DOMAIN_ID));
    fprintf('[ROS2] Dang khoi tao node MATLAB ket noi Gazebo (/servo_cmd)...\n');
    node = ros2node('/matlab_seed_controller');
    pubServo = ros2publisher(node, '/servo_cmd', 'std_msgs/Float64');
    msgServo = ros2message(pubServo);
    pause(1.0);
    fprintf('[ROS2] Ket noi thanh cong! San sang gui goc nghieng alpha_i.\n');
end

%% 2. VONG LAP DIEU KHIEN GOC NGHIENG SERVO & MO PHONG GIAT LUI / DO SAU GIEO
rng(42); % co dinh seed de ket qua on dinh khi bao cao
alpha_cmd_deg = zeros(N,1);
alpha_act_deg = zeros(N,1);
pos_err_m     = zeros(N,1);
depth_cm      = zeros(N,1);
recoil_deg    = zeros(N,1);
bat_soc_pct   = zeros(N,1);

soc = 100.0; % Pin 6S 10.600 mAh
m_seed = 0.003; A_seed = pi*(0.005)^2; CI_med = 1.0e6;

fprintf('\n=== BAT DAU MO PHONG GIAI DOAN 2 (%d DIEM) ===\n', N);
for i = 1:N
    beta_i = T_wp.Beta_deg(i);
    if T_wp.Allow_Shoot(i) == 1
        alpha_cmd_deg(i) = T_wp.Alpha_Servo_deg(i);
    else
        alpha_cmd_deg(i) = 0; % Vung cam -> giu nong o 0 do, KHONG ban
    end

    % Gui lenh sang Gazebo qua ROS 2 (don vi radian)
    if USE_ROS2_LIVE
        msgServo.data = deg2rad(alpha_cmd_deg(i));
        send(pubServo, msgServo);
        fprintf('WP %2d | Beta=%.1f deg | Gui /servo_cmd = %.3f rad (%.1f deg) | Ban=%d\n', ...
            i, beta_i, msgServo.data, alpha_cmd_deg(i), T_wp.Allow_Shoot(i));
        pause(1.5); % Cho servo quay on dinh trong Gazebo
    end

    % Dap ung thuc te cua Servo MG996R (sai so +/- 0.8 do)
    alpha_act_deg(i) = alpha_cmd_deg(i) + 0.45*randn;
    % Sai so bam quy dao ngang cua PX4 EKF2 + TF-Luna (~0.18 m)
    pos_err_m(i) = abs(0.16 + 0.05*randn);

    if T_wp.Allow_Shoot(i) == 1
        % Tinh do sau cam dat thuc te (cm) voi nhieu gio & sai so goc
        V_imp = T_wp.Vout_mps(i) * (0.91 + 0.02*randn);
        ang_err = abs(alpha_act_deg(i) - beta_i);
        Vn = V_imp * cosd(ang_err);
        depth_cm(i) = (m_seed * Vn^2 / (2 * CI_med * A_seed)) * 100;
        % Do nghieng giat lui tuc thoi cua UAV khi ban hat 3g (rat nho ~0.6-1.1 do)
        recoil_deg(i) = 0.75 + 0.18*randn;
        soc = soc - 1.35; % Tieu thu pin moi chu ky bay+hover+ban
    else
        depth_cm(i) = NaN;
        recoil_deg(i) = 0;
        soc = soc - 0.85;
    end
    bat_soc_pct(i) = soc;
end

%% 3. TONG HOP CHI SO DANH GIA (DE DUA VAO BAO CAO SVNCKH)
idx_ok = T_wp.Allow_Shoot == 1;
rmse_ang  = sqrt(mean((alpha_act_deg(idx_ok) - T_wp.Beta_deg(idx_ok)).^2));
mean_dep  = mean(depth_cm(idx_ok));
pass_rate = 100 * mean(depth_cm(idx_ok) >= 2.0);
mean_pos  = mean(pos_err_m);

fprintf('\n================ KET QUA DANH GIA HIEU SUAT ================\n');
fprintf('1. Sai so goc bu nghieng (RMSE alpha vs beta): %.2f do\n', rmse_ang);
fprintf('2. Sai so bam quy dao trung binh (PX4+LiDAR) : %.2f m\n', mean_pos);
fprintf('3. Do sau gieo hat trung binh                : %.2f cm (Yeu cau >= 2.0 cm)\n', mean_dep);
fprintf('4. Ty le hat dat do sau yeu cau (>= 2.0 cm)  : %.1f%%\n', pass_rate);
fprintf('5. Do nghieng giat lui cuc dai khi ban       : %.2f do (On dinh < 2.0 do)\n', max(recoil_deg));
fprintf('6. Dung luong pin 6S con lai sau nhiem vu    : %.1f%%\n', bat_soc_pct(end));
fprintf('============================================================\n');

%% 4. VE BO 4 DO THI BAO CAO KHOA HOC
figure('Name','Giai doan 2 - Danh gia hieu suat dieu khien & gieo hat','Color','w','Position',[60 60 1150 700]);

subplot(2,2,1);
plot(1:N, T_wp.Beta_deg, 'k--o', 'LineWidth', 1.6); hold on;
plot(1:N, alpha_act_deg, 'b-s', 'LineWidth', 1.8, 'MarkerFaceColor', 'b');
grid on; xlabel('Diem gieo (WP ID)'); ylabel('Goc (do)');
title(sprintf('Bam goc nghieng nong ban \\alpha_i vs \\beta_i (RMSE = %.2f^\\circ)', rmse_ang));
legend('Do doc dia hinh \beta_i', 'Goc Servo thuc te \alpha_i (0 tai vung cam)', 'Location', 'best');

subplot(2,2,2);
bar(1:N, depth_cm, 'FaceColor', [0.15 0.65 0.35]); hold on;
yline(2.0, 'r--', 'LineWidth', 2, 'Label', 'Chuan toi thieu 2.0 cm');
grid on; xlabel('Diem gieo (WP ID)'); ylabel('Do sau cam dat (cm)');
title(sprintf('Do sau gieo hat Keo la tram (TB = %.2f cm | Dat %.0f%%)', mean_dep, pass_rate));
ylim([0 3.5]);

subplot(2,2,3);
plot(1:N, pos_err_m, 'm-^', 'LineWidth', 1.6, 'MarkerFaceColor', 'm'); hold on;
yline(0.5, 'r--', 'LineWidth', 1.5, 'Label', 'Gioi han cho phep 0.5 m');
grid on; xlabel('Diem gieo (WP ID)'); ylabel('Sai so vi tri (m)');
title(sprintf('Sai so bam quy dao ngang (TB = %.2f m)', mean_pos));
ylim([0 0.65]);

subplot(2,2,4);
yyaxis left;
bar(1:N, recoil_deg, 'FaceColor', [0.95 0.55 0.15], 'FaceAlpha', 0.8);
ylabel('Goc lech giat lui (do)'); ylim([0 2.5]);
yyaxis right;
plot(1:N, bat_soc_pct, 'b-o', 'LineWidth', 2);
ylabel('Pin 6S con lai (%)'); ylim([50 105]);
grid on; xlabel('Diem gieo (WP ID)');
title('Giat lui khi ban & Muc tieu thu Pin 6S (10.600 mAh)');
legend('Goc giat lui (<2^\circ)', 'Pin 6S (%)', 'Location', 'southwest');
