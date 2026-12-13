% =========================================================================
% GIAI DOAN 2 (NANG CAO): GHI QUY DAO BAY THUC TE TU PX4 SITL + GAZEBO
% QUA ROS 2 (/uav_pose) & DIEU KHIEN SERVO TU DONG (/servo_cmd)
%
% Cach dung:
%   1. Bat 3 Terminal ben Ubuntu (PX4 SITL gz_x500 + MicroXRCEAgent + ros_gz_bridge voi servo_bridge.yaml moi)
%   2. Chay script nay TREN MATLAB TRUOC khi bam Start Mission trong QGC
%   3. Bam Start Mission trong QGC -> MATLAB tu dong ve quy dao bay that 3D
%      chong len quy dao tham chieu & tu dong gui goc Servo alpha_i tai moi diem!
%   4. Bam Ctrl+C (hoac cho het MAX_RECORD_SEC) -> tu dong xuat do thi so sanh!
% =========================================================================
clear; clc; close all;

ROS_DOMAIN_ID  = 0;
MAX_RECORD_SEC = 180;   % Thoi gian ghi toi da (giay) - hoac tu dung khi UAV ha canh
WP_TOL_M       = 1.8;   % Ban kinh nhan dien UAV da den diem gieo (m)

if ~isfile('mission_waypoints.csv')
    error('Chua co mission_waypoints.csv! Hay chay Stage1_Survey_And_MissionGen.m truoc.');
end
T_wp = readtable('mission_waypoints.csv');
N = height(T_wp);

%% 1. KET NOI ROS 2 (KHONG CAN BIEN DICH px4_msgs!)
setenv('ROS_DOMAIN_ID', num2str(ROS_DOMAIN_ID));
fprintf('[ROS2] Dang ket noi Gazebo (/uav_odom & /servo_cmd)...\n');
node     = ros2node('/matlab_px4_live_tracker');
pubServo = ros2publisher(node, '/servo_cmd', 'std_msgs/Float64');
msgServo = ros2message(pubServo);
subOdom  = ros2subscriber(node, '/uav_odom', 'nav_msgs/Odometry');

fprintf('[ROS2] Cho du lieu vi tri dau tien tu Gazebo (/uav_odom)...\n');
try
    firstMsg = receive(subOdom, 10);
catch
    error(['Khong nhan duoc du lieu tu /uav_odom sau 10 giay!\n' ...
           'Kiem tra: (1) Da chay lai Terminal 3 ros_gz_bridge voi file servo_bridge.yaml moi chua?\n' ...
           '          (2) Ben Ubuntu go "ros2 topic echo /uav_odom --once" xem co du lieu khong?']);
end

% Luu vi tri xuat phat lam goc tham chieu (0,0,0)
x0 = firstMsg.pose.pose.position.x;
y0 = firstMsg.pose.pose.position.y;
z0 = firstMsg.pose.pose.position.z;
fprintf('[OK] Da nhan vi tri goc Gazebo: (%.2f, %.2f, %.2f). Hay bam START MISSION trong QGC!\n', x0, y0, z0);

%% 2. GHI QUY DAO THUC TE & TU DONG GUI GOC SERVO TAI MOI WAYPOINT
traj_t = []; traj_x = []; traj_y = []; traj_z = [];
wp_visited = false(N, 1);
wp_real_err = nan(N, 1);
alpha_sent  = zeros(N, 1);

% Cua so ve truc tiep (Live 3D Plot)
figLive = figure('Name','LIVE 3D: Quy dao PX4 SITL Gazebo vs Tham chieu','Color','w','Position',[60 60 980 620]);
plot3(T_wp.X_m, T_wp.Y_m, T_wp.Z_UAV_m, 'b--o', 'LineWidth', 1.8, 'MarkerFaceColor', 'b'); hold on;
hReal = plot3(nan, nan, nan, 'r-', 'LineWidth', 2.4);
hUav  = plot3(0, 0, 0, 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'y');
grid on; axis equal; view(-35, 28);
xlabel('Dong X (m)'); ylabel('Bac Y (m)'); zlabel('Cao do Z (m)');
title('LIVE: Quy dao bay thuc te PX4 SITL (Do) vs Quy dao tham chieu (Xanh)');
legend('Quy dao tham chieu (MATLAB)','Quy dao bay that (PX4 SITL Gazebo)','Vi tri UAV hien tai','Location','best');

tStart = tic;
hasTakenOff = false;
fprintf('Dang ghi quy dao bay... (Tu dong dung khi UAV ha canh sau khi xong nhiem vu)\n');

while toc(tStart) < MAX_RECORD_SEC
    try
        pMsg = receive(subOdom, 1.0);
    catch
        continue;
    end
    tNow = toc(tStart);
    % Quy doi he toa do Gazebo ENU ve goc (0,0,0)
    xr = pMsg.pose.pose.position.x - x0;
    yr = pMsg.pose.pose.position.y - y0;
    zr = pMsg.pose.pose.position.z - z0;

    traj_t(end+1) = tNow; %#ok<SAGROW>
    traj_x(end+1) = xr;   %#ok<SAGROW>
    traj_y(end+1) = yr;   %#ok<SAGROW>
    traj_z(end+1) = zr;   %#ok<SAGROW>

    if zr > 2.0, hasTakenOff = true; end

    % Kiem tra UAV da toi gan diem gieo nao chua -> tu dong xoay Servo alpha_i!
    for i = 1:N
        if ~wp_visited(i)
            dXY = hypot(xr - T_wp.X_m(i), yr - T_wp.Y_m(i));
            if dXY <= WP_TOL_M && zr > 2.0
                wp_visited(i) = true;
                wp_real_err(i) = dXY;
                if T_wp.Allow_Shoot(i) == 1
                    alpha_sent(i) = T_wp.Alpha_Servo_deg(i);
                else
                    alpha_sent(i) = 0;
                end
                msgServo.data = deg2rad(alpha_sent(i));
                send(pubServo, msgServo);
                fprintf('[t=%5.1fs] Den WP %2d | Sai so ngang = %.2f m | Gui Servo = %.1f deg | Ban = %d\n', ...
                    tNow, i, dXY, alpha_sent(i), T_wp.Allow_Shoot(i));
            end
        end
    end

    % Cap nhat hinh 3D Live moi 3 mau
    if mod(length(traj_t), 3) == 0 && isvalid(figLive)
        set(hReal, 'XData', traj_x, 'YData', traj_y, 'ZData', traj_z);
        set(hUav,  'XData', xr,     'YData', yr,     'ZData', zr);
        drawnow limitrate;
    end

    % Tu dong ket thuc khi da di qua het (hoac gan het) va UAV da ha canh
    if hasTakenOff && zr < 0.35 && sum(wp_visited) >= max(1, N-2)
        fprintf('[DONE] UAV da hoan thanh nhiem vu & ha canh an toan sau %.1f giay!\n', tNow);
        break;
    end
end

%% 3. LUU LOG & VE BIEU DO SO SANH QUY DAO THUC TE PX4 SITL
T_log = table(traj_t(:), traj_x(:), traj_y(:), traj_z(:), 'VariableNames', {'Time_s','X_m','Y_m','Z_m'});
writetable(T_log, 'gazebo_real_flight_log.csv');
fprintf('[OK] Da luu log quy dao bay that: gazebo_real_flight_log.csv (%d mau)\n', height(T_log));

% Tinh sai so trung binh thuc te tai cac diem da di qua
valid_err = wp_real_err(~isnan(wp_real_err));
fprintf('\n=== KET QUA BAY THUC TE TRONG GAZEBO (PX4 SITL) ===\n');
fprintf('So diem gieo da hoan thanh : %d / %d\n', sum(wp_visited), N);
if ~isempty(valid_err)
    fprintf('Sai so vi tri ngang TB     : %.2f m (Max: %.2f m)\n', mean(valid_err), max(valid_err));
end

figure('Name','So sanh Quy dao PX4 SITL Gazebo vs Tham chieu (2D & Cao do)','Color','w','Position',[100 100 1080 460]);
subplot(1,2,1);
plot(T_wp.X_m, T_wp.Y_m, 'b--o', 'LineWidth', 1.8, 'MarkerFaceColor', 'b'); hold on;
plot(traj_x, traj_y, 'r-', 'LineWidth', 2.2);
grid on; axis equal;
xlabel('Dong X (m)'); ylabel('Bac Y (m)');
title('Quy dao mat bang XY: PX4 SITL Gazebo vs Tham chieu');
legend('Tham chieu (MATLAB)','Bay thuc te (PX4 SITL)','Location','best');

subplot(1,2,2);
plot(traj_t, traj_z, 'r-', 'LineWidth', 2); hold on;
yline(7.0, 'b--', 'LineWidth', 1.5, 'Label', 'Do cao ban chuan 7.0 m');
grid on;
xlabel('Thoi gian bay (s)'); ylabel('Cao do Z (m)');
title('Bien thien cao do bay thuc te trong Gazebo');
