% =========================================================================
% GIAI DOAN 1: KHAO SAT DIA HINH DOC & XUAT NHIEM VU BAY (.plan) CHO QGC
% De tai: Drone tu hanh gieo hat Keo la tram tren dia hinh doc (0-30 do)
% Nhom SVNCKH - Truong Dai hoc Bach khoa, DHDN
% =========================================================================
clear; clc; close all;

%% 1. CAU HINH KHU VUC BAY & THONG SO HAT GIONG (TCVN 14289:2024 & 9362:2012)
% Toa do goc Home (trung voi goc PX4 SITL mac dinh: Zurich hoac Da Nang)
% Luu y: De bay trong Gazebo mac dinh khong bi lech ban do, giu Home PX4 SITL:
homeLat = 47.397742;
homeLon = 8.545594;
homeAlt = 488.0;

H_hover  = 7.0;        % Do cao bay cach mat dat (m) - dong bo TF-Luna EKF2_RNG_A_HMAX=7.5m
m_seed   = 0.003;      % Khoi luong hat boc (3 g)
d_seed   = 0.010;      % Duong kinh hat (10 mm)
A_seed   = pi*(d_seed/2)^2;
D_req    = 0.020;      % Do sau cam dat yeu cau (>= 2.0 cm)
CI_med   = 1.0e6;      % Do cung dat trung binh (1.0 MPa - Dat ferralit a set)
rw       = 0.045;      % Ban kinh banh da (45 mm)
eta      = 0.90;       % Hieu suat truyen dong

%% 2. TAO MO HINH DIA HINH DOI DOC 3D (40m x 30m, beta in [0, 30] deg)
[X, Y] = meshgrid(0:1:40, 0:1:30);
% Mat doi cong muot co do doc thay doi tu ~5 deg den ~28 deg
Z = 0.25*X + 0.004*(X.^2) + 1.8*sin(Y/8);

% Tinh gradient & goc doc cuc bo beta(x,y)
[dzdx, dzdy] = gradient(Z, 1, 1);
Slope_deg = atand(hypot(dzdx, dzdy));

% Dinh nghia vung cam (da tang / goc cay) khong duoc ban
obs_center = [22, 16];
obs_radius = 4.5;

%% 3. TAO QUY DAO CHU Z (LAWNMOWER) & TINH GOC BAN VUONG GOC alpha_i = beta_i
x_pts = 5:7:35;
y_pts = 5:7:25;

waypoints = []; % [id, x, y, z_ground, z_uav, beta_deg, alpha_deg, Vout, RPM, allow_shoot]
wp_id = 0;
for iy = 1:length(y_pts)
    xs = x_pts;
    if mod(iy, 2) == 0, xs = fliplr(xs); end % di zic-zac toi uu pin
    for ix = 1:length(xs)
        x = xs(ix);
        y = y_pts(iy);
        zg = interp2(X, Y, Z, x, y);
        beta_i = interp2(X, Y, Slope_deg, x, y);
        beta_i = min(max(beta_i, 0), 30); % gioi han trong [0, 30] do

        % Kiem tra vung cam (mo phong AI YOLOv8 phan loai mat dat)
        dist_obs = hypot(x - obs_center(1), y - obs_center(2));
        allow_shoot = double(dist_obs > obs_radius);

        % Goc nghieng nong ban de tia ban vuong goc mat doc
        alpha_i = beta_i;

        % Van toc phap tuyen yeu cau & van toc dau nong (bu can khi dong 20% -> dat 100% >= 2.0 cm)
        Vn_req = sqrt(2 * CI_med * A_seed * D_req / m_seed);
        V_out  = Vn_req * 1.20;
        RPM    = (V_out / (rw * eta)) * 60 / (2*pi);

        wp_id = wp_id + 1;
        waypoints(end+1, :) = [wp_id, x, y, zg, zg + H_hover, beta_i, alpha_i, V_out, RPM, allow_shoot]; %#ok<SAGROW>
    end
end

T_wp = array2table(waypoints, 'VariableNames', ...
    {'ID','X_m','Y_m','Z_ground_m','Z_UAV_m','Beta_deg','Alpha_Servo_deg','Vout_mps','Flywheel_RPM','Allow_Shoot'});
disp('=== BANG DIEM GIEO HAT & THONG SO BAN (GIAI DOAN 1) ===');
disp(T_wp);
writetable(T_wp, 'mission_waypoints.csv');
fprintf('[OK] Da luu bang diem gieo hat: mission_waypoints.csv (%d diem, %d diem duoc phep ban)\n', ...
    height(T_wp), sum(T_wp.Allow_Shoot));

%% 4. XUAT FILE NHIEM VU .plan CHUAN QGROUNDCONTROL (PX4)
R_earth = 6378137.0;
items = {};
seq = 1;

% Item 1: Takeoff (MAV_CMD_NAV_TAKEOFF = 22)
items{end+1} = struct( ...
    'AMSLAltAboveTerrain', H_hover, ...
    'Altitude', H_hover, ...
    'AltitudeMode', 1, ...
    'autoContinue', true, ...
    'command', 22, ...
    'doJumpId', seq, ...
    'frame', 3, ...
    'params', {{0, 0, 0, NaN, homeLat, homeLon, H_hover}}, ...
    'type', 'SimpleItem');

% Cac diem bay & dung hover 3 giay tai diem ban (MAV_CMD_NAV_WAYPOINT = 16)
for i = 1:height(T_wp)
    seq = seq + 1;
    dNorth = T_wp.Y_m(i);
    dEast  = T_wp.X_m(i);
    lat = homeLat + (dNorth / R_earth) * (180/pi);
    lon = homeLon + (dEast / (R_earth * cosd(homeLat))) * (180/pi);
    alt_rel = T_wp.Z_UAV_m(i);
    hold_sec = 3.0 * T_wp.Allow_Shoot(i); % Dung 3s tai diem ban de Servo nghieng & ban hat

    items{end+1} = struct( ...
        'AMSLAltAboveTerrain', H_hover, ...
        'Altitude', alt_rel, ...
        'AltitudeMode', 1, ...
        'autoContinue', true, ...
        'command', 16, ...
        'doJumpId', seq, ...
        'frame', 3, ...
        'params', {{hold_sec, 0.5, 0, NaN, lat, lon, alt_rel}}, ...
        'type', 'SimpleItem');
end

% Item cuoi: Return to Launch (MAV_CMD_NAV_RETURN_TO_LAUNCH = 20)
seq = seq + 1;
items{end+1} = struct( ...
    'autoContinue', true, ...
    'command', 20, ...
    'doJumpId', seq, ...
    'frame', 2, ...
    'params', {{0, 0, 0, 0, 0, 0, 0}}, ...
    'type', 'SimpleItem');

plan = struct( ...
    'fileType', 'Plan', ...
    'geoFence', struct('circles', {{}}, 'polygons', {{}}, 'version', 2), ...
    'groundStation', 'QGroundControl', ...
    'mission', struct( ...
        'cruiseSpeed', 3.0, ...
        'firmwareType', 12, ...
        'globalPlanAltitudeMode', 1, ...
        'hoverSpeed', 1.5, ...
        'items', {items}, ...
        'plannedHomePosition', [homeLat, homeLon, homeAlt], ...
        'vehicleType', 2, ...
        'version', 2), ...
    'rallyPoints', struct('points', {{}}, 'version', 2), ...
    'version', 1);

fid = fopen('Mission_SeedShooting_QGC.plan', 'w');
fwrite(fid, jsonencode(plan, 'PrettyPrint', true), 'char');
fclose(fid);
fprintf('[OK] Da xuat file nhiem vu QGC: Mission_SeedShooting_QGC.plan\n');

%% 5. VE DO THI 3D DIA HINH, VUNG CAM & QUY DAO BAY
figure('Name','Giai doan 1 - Ban do dia hinh & Quy dao gieo hat','Color','w','Position',[80 80 1050 620]);
surf(X, Y, Z, Slope_deg, 'EdgeAlpha', 0.25); hold on;
colormap(turbo); cb = colorbar; cb.Label.String = 'Do doc dia hinh \beta (do)';

% Ve vung cam (da/goc cay)
th = linspace(0, 2*pi, 60);
xo = obs_center(1) + obs_radius*cos(th);
yo = obs_center(2) + obs_radius*sin(th);
zo = interp2(X, Y, Z, xo, yo) + 0.15;
fill3(xo, yo, zo, [0.9 0.2 0.2], 'FaceAlpha', 0.55, 'EdgeColor', 'r', 'LineWidth', 2);

% Ve quy dao UAV o do cao cach dat 7m
plot3(T_wp.X_m, T_wp.Y_m, T_wp.Z_UAV_m, 'b-o', 'LineWidth', 2.2, 'MarkerFaceColor', 'b');

% Ve tia ban vuong goc mat doc tai cac diem duoc phep ban
idx_ok = T_wp.Allow_Shoot == 1;
plot3(T_wp.X_m(idx_ok), T_wp.Y_m(idx_ok), T_wp.Z_ground_m(idx_ok)+0.1, 'go', ...
    'MarkerSize', 8, 'MarkerFaceColor', [0.1 0.8 0.2]);
for i = find(idx_ok)'
    plot3([T_wp.X_m(i), T_wp.X_m(i)], [T_wp.Y_m(i), T_wp.Y_m(i)], ...
          [T_wp.Z_UAV_m(i), T_wp.Z_ground_m(i)], 'g--', 'LineWidth', 1.2);
end

xlabel('Dong X (m)'); ylabel('Bac Y (m)'); zlabel('Cao do Z (m)');
title('Giai doan 1: Quy dao bay bam dia hinh doc (H = 7m) & Phan vung cam AI');
legend('Dia hinh doc \beta','Vung cam (Da/Goc cay)','Quy dao UAV (7m)','Diem gieo hop le','Tia ban vuong goc','Location','best');
grid on; axis tight; view(-35, 28);
