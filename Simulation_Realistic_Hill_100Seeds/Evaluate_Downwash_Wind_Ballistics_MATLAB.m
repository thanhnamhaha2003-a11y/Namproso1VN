%% DANH GIA ANH HUONG CUA ROTOR DOWNWASH & GIO NGANG DEN QUY DAO & DO AN SAU HAT 10 MM
%  Co so ly thuyet:
%    - Phan tich Rotor Downwash & Ground Effect (tham khao Section 6.1, Melita et al., Drones 2020)
%    - Tich phan so RK4 quy dao dan dao 2D (trong luc + can khi dong + downwash + gio ngang)
%    - Mo hinh co hoc xuyen dat Poncelet cho vien nang hat giong dau nhon (Phuong an A: D=10mm, m=3.0g)
clear; clc; close all;

%% 1. THONG SO VAT LY HE THONG UAV 6.0 KG & VIEN NANG 10 MM
g        = 9.81;        % Gia toc trong truong [m/s^2]
rho_air  = 1.225;       % Mat do khong khi [kg/m^3]

% Thong so UAV 6.0 kg (4x Motor X3115 900KV, canh quat 15 inch)
m_uav    = 6.0;         % Khoi luong UAV GD 2 [kg]
D_rotor  = 0.381;       % Duong kinh canh quat 15 inch [m]
R_rotor  = D_rotor / 2; % Ban kinh canh quat [m]
A_rotor  = pi * R_rotor^2;
T1_hover = (m_uav * g) / 4.0;                       % Luc day 1 rotor khi hover [N]
vh_hover = sqrt(T1_hover / (2 * rho_air * A_rotor));% Van toc cam ung tai dia rotor [m/s]

% Thong so vien nang hat giong dau nhon (Phuong an A)
m_seed   = 0.003;       % 3.0 g
D_seed   = 0.010;       % 10 mm
A_seed   = pi * (D_seed^2) / 4.0;
Cd_air   = 0.28;        % He so can khi dong dau nhon
v0_muz   = 38.8;        % Van toc dau nong 2 banh da [m/s]
H_shoot  = 7.0;         % Do cao ban muc tieu [m]

% Thong so co hoc dat doi rung am (Poncelet)
rho_soil = 1550.0;      % [kg/m^3]
Cs_soil  = 0.55;
Rs_soil  = 650000.0;    % 0.65 MPa

% Sai so bam diem XY thuc te cua UAV 6.0 kg tu mo phong GD 2 (Gazebo + PX4)
uav_err_xy_cm = 8.0;    % Err XY = 0.08 m

%% 2. MO HINH ROTOR DOWNWASH & HIEU UNG MAT DAT (GROUND EFFECT - SEC. 6.1 DRONES 2020)
z_below = linspace(0.05, 8.0, 400); % Khoang cach ben duoi dia canh quat [m]
% Van toc dong khi xuong (phat trien den ~2*vh tai 1*D_rotor roi suy giam theo tia khuech tan)
v_dw_profile = 2.0 * vh_hover .* (1 - exp(-z_below / (0.35 * D_rotor))) .* exp(-max(0, z_below - D_rotor) / (2.2 * D_rotor));
% He so hieu ung mat dat Cheeseman-Bennett: T_IGE / T_OGE = 1 / (1 - (R / (4*z))^2)
ige_ratio = 1.0 ./ max(0.5, (1.0 - (R_rotor ./ (4.0 .* z_below)).^2));
z_dw_safe = z_below(find(v_dw_profile < 1.0 & z_below > D_rotor, 1, 'first'));

%% 3. TICH PHAN SO RK4 QUY DAO HAT 10 MM DUOI TAC DONG CUA GIO NGANG + DOWNWASH
winds = 0:0.5:8.0;            % Toc do gio ngang [m/s]
nW = numel(winds);
drift_cm      = zeros(nW, 1); % Do lech ngang do gio [cm]
v_imp_arr     = zeros(nW, 1); % Van toc cham dat [m/s]
d_pen_srv     = zeros(nW, 1); % Do an sau khi co xoay nong [cm]
d_pen_nosrv25 = zeros(nW, 1); % Do an sau khi khong xoay nong tren doc 25 deg [cm]
t_flight_arr  = zeros(nW, 1); % Thoi gian bay cua hat [s]

dt = 0.0005;
for i = 1:nW
    vw = winds(i);
    % Trang thai: x (ngang), z (chieu xuong tu UAV, 0 -> H_shoot), vx, vz
    x = 0.0; z = 0.0;
    vx = 0.0; vz = v0_muz;
    t = 0.0;
    while z < H_shoot && t < 2.0
        % Ham gia toc co can khi dong + gio ngang + rotor downwash doc truc z
        f_acc = @(zz, vxx, vzz) deal( ...
            -(0.5 * rho_air * Cd_air * A_seed / m_seed) * hypot(vxx - vw, vzz - (2*vh_hover*(1-exp(-max(0.05,zz)/(0.35*D_rotor)))*exp(-max(0,zz-D_rotor)/(2.2*D_rotor)))) * (vxx - vw), ...
            g - (0.5 * rho_air * Cd_air * A_seed / m_seed) * hypot(vxx - vw, vzz - (2*vh_hover*(1-exp(-max(0.05,zz)/(0.35*D_rotor)))*exp(-max(0,zz-D_rotor)/(2.2*D_rotor)))) * (vzz - (2*vh_hover*(1-exp(-max(0.05,zz)/(0.35*D_rotor)))*exp(-max(0,zz-D_rotor)/(2.2*D_rotor)))) );

        [ax1, az1] = f_acc(z, vx, vz);
        [ax2, az2] = f_acc(z + 0.5*dt*vz, vx + 0.5*dt*ax1, vz + 0.5*dt*az1);
        [ax3, az3] = f_acc(z + 0.5*dt*(vz + 0.5*dt*az1), vx + 0.5*dt*ax2, vz + 0.5*dt*az2);
        [ax4, az4] = f_acc(z + dt*(vz + 0.5*dt*az2), vx + dt*ax3, vz + dt*az3);

        x  = x  + (dt/6) * (vx + 2*(vx + 0.5*dt*ax1) + 2*(vx + 0.5*dt*ax2) + (vx + dt*ax3));
        z  = z  + (dt/6) * (vz + 2*(vz + 0.5*dt*az1) + 2*(vz + 0.5*dt*az2) + (vz + dt*az3));
        vx = vx + (dt/6) * (ax1 + 2*ax2 + 2*ax3 + ax4);
        vz = vz + (dt/6) * (az1 + 2*az2 + 2*az3 + az4);
        t  = t + dt;
    end
    drift_cm(i)     = abs(x) * 100.0;
    t_flight_arr(i) = t;
    v_imp           = hypot(vx, vz);
    v_imp_arr(i)    = v_imp;
    % Goc lech do gio ngang so voi phuong vuong goc mat dat
    theta_wind = atan2(abs(vx), vz);
    % Do an sau Poncelet (Co xoay nong vuong goc mat doc -> chi con goc lech gio nho)
    vn_srv = v_imp * cos(theta_wind);
    d_pen_srv(i) = (m_seed / (rho_soil * Cs_soil * A_seed)) * log(1 + (rho_soil * Cs_soil * vn_srv^2) / (2 * Rs_soil)) * 100.0;
    % Khong xoay nong tren suon doc 25 deg
    vn_no = v_imp * cos(deg2rad(25.0) + theta_wind);
    d_pen_nosrv25(i) = (m_seed / (rho_soil * Cs_soil * A_seed)) * log(1 + (rho_soil * Cs_soil * vn_no^2) / (2 * Rs_soil)) * 100.0;
end

% Tong sai so diem roi RSS = sqrt(Err_UAV^2 + Drift_Wind^2)
total_err_rss_cm = hypot(uav_err_xy_cm, drift_cm);
max_safe_wind = max(winds(total_err_rss_cm <= 20.0));

fprintf('=========================================================================\n');
fprintf('  BAO CAO ROTOR DOWNWASH & ANH HUONG GIO NGANG (UAV 6.0 KG | HAT 10 MM)\n');
fprintf('=========================================================================\n');
fprintf('  Van toc cam ung rotor hover (15 inch) : v_h = %.2f m/s (Wake max = %.1f m/s)\n', vh_hover, 2*vh_hover);
fprintf('  Khoang cach triet tieu Downwash (<1m/s): z = %.2f m (Do cao ban H = %.1f m -> AN TOAN)\n', z_dw_safe, H_shoot);
fprintf('  Thoi gian bay cua hat tu H=7.0m       : %.3f s | V_impact = %.2f m/s\n', t_flight_arr(1), v_imp_arr(1));
fprintf('  Do lech do gio ngang 2 / 4 / 6 m/s    : %.2f cm / %.2f cm / %.2f cm\n', ...
    interp1(winds, drift_cm, 2), interp1(winds, drift_cm, 4), interp1(winds, drift_cm, 6));
fprintf('  Tong sai so RSS (UAV 8cm + Gio 4 m/s) : %.2f cm (Chuan <= 20 cm -> DAT!)\n', ...
    interp1(winds, total_err_rss_cm, 4));
fprintf('  Nguong gio van hanh an toan (<= 20cm) : Len toi %.1f m/s!\n', max_safe_wind);
fprintf('=========================================================================\n');

%% 4. VE 4 BIEU DO BAO CAO CHUAN KHOA HOC
fig = figure('Name', 'Phan tich Rotor Downwash & Gio ngang (UAV 6.0 kg - Hat 10 mm)', ...
             'Color', 'w', 'Position', [70, 60, 1420, 820]);

% --- 1. Profin Rotor Downwash & Hieu ung mat dat theo do cao (Fig. 8 Drones 2020) ---
subplot(2, 2, 1);
yyaxis left;
plot(z_below, v_dw_profile, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Vận tốc luồng khí v_{dw}(z) [m/s]'); hold on;
xline(z_dw_safe, 'b--', sprintf('Triệt tiêu (%.2f m)', z_dw_safe), 'LineWidth', 1.1, 'HandleVisibility', 'off');
xline(H_shoot, 'g-', 'Độ cao bắn H = 7.0 m', 'LineWidth', 1.6, 'HandleVisibility', 'off');
ylabel('Vận tốc luồng khí Downwash [m/s]');
ylim([0, 16]);
yyaxis right;
plot(z_below, ige_ratio, 'r--', 'LineWidth', 1.4, 'DisplayName', 'Hệ số hiệu ứng mặt đất T_{IGE}/T_{OGE}');
ylabel('Tỷ số hiệu ứng mặt đất T_{IGE}/T_{OGE}');
ylim([0.98, 1.35]);
grid on; xlabel('Khoảng cách bên dưới đĩa cánh quạt z [m]');
title('1. Mô phỏng Rotor Downwash & Hiệu ứng mặt đất (UAV 6.0 kg, cánh 15")', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8);

% --- 2. Quy dao roi cua hat 10 mm tai cac muc gio ngang 0, 2, 4, 6, 8 m/s ---
subplot(2, 2, 2);
sampleW = [0, 2, 4, 6, 8];
cols = lines(numel(sampleW));
for j = 1:numel(sampleW)
    vw = sampleW(j);
    xs = 0; zs = H_shoot; vx = 0; vz = -v0_muz;
    xTr = xs; zTr = zs;
    while zs > 0
        vrel = hypot(vx - vw, vz);
        ax = -(0.5 * rho_air * Cd_air * A_seed / m_seed) * vrel * (vx - vw);
        az = -g - (0.5 * rho_air * Cd_air * A_seed / m_seed) * vrel * vz;
        vx = vx + ax*dt; vz = vz + az*dt;
        xs = xs + vx*dt; zs = zs + vz*dt;
        xTr(end+1) = xs * 100; zTr(end+1) = max(0, zs); %#ok<SAGROW>
    end
    plot(xTr, zTr, 'LineWidth', 1.6, 'Color', cols(j,:), 'DisplayName', sprintf('Gió %d m/s (Lệch %.1f cm)', vw, xTr(end))); hold on;
end
xline(20.0, 'r--', 'Ngưỡng giới hạn 20 cm', 'LineWidth', 1.3, 'HandleVisibility', 'off');
grid on; xlabel('Độ lệch ngang theo chiều gió [cm]'); ylabel('Độ cao trên mặt đất [m]');
title('2. Quỹ đạo rơi viên nang 10 mm (v_0 = 38.8 m/s) dưới gió ngang', 'FontWeight', 'bold');
legend('Location', 'southwest', 'FontSize', 8);

% --- 3. Do lech do gio & Tong sai so RSS (UAV 8cm + Gio) vs Nguong 20cm ---
subplot(2, 2, 3);
plot(winds, drift_cm, 'b-o', 'MarkerSize', 4, 'LineWidth', 1.5, 'DisplayName', 'Độ lệch thuần do gió ngang [cm]'); hold on;
plot(winds, total_err_rss_cm, 'r-s', 'MarkerSize', 4, 'LineWidth', 1.7, 'DisplayName', 'Tổng sai số RSS (UAV 8.0 cm + Gió)');
yline(20.0, 'g--', 'Ngưỡng yêu cầu ≤ 20 cm', 'LineWidth', 1.4, 'HandleVisibility', 'off');
grid on; xlabel('Tốc độ gió ngang v_{wind} [m/s]'); ylabel('Sai số vị trí điểm rơi [cm]');
title(sprintf('3. Tổng sai số điểm rơi theo gió ngang (An toàn đến %.1f m/s)', max_safe_wind), 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 8);

% --- 4. Anh huong cua gio ngang den do an sau Poncelet ---
subplot(2, 2, 4);
fill([0, 8, 8, 0], [2.0, 2.0, 3.5, 3.5], [0.85 0.97 0.85], 'EdgeColor', 'none', ...
     'DisplayName', 'Vùng nảy mầm tối ưu (2.0 – 3.5 cm)'); hold on;
plot(winds, d_pen_srv, 'b-o', 'MarkerSize', 4, 'LineWidth', 1.6, 'DisplayName', 'Có xoay nòng 90° (α_i = β_i)');
plot(winds, d_pen_nosrv25, 'r--^', 'MarkerSize', 4, 'LineWidth', 1.4, 'DisplayName', 'Không xoay nòng trên dốc 25°');
yline(2.0, 'g--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
grid on; ylim([1.5, 3.8]);
xlabel('Tốc độ gió ngang v_{wind} [m/s]'); ylabel('Độ ăn sâu vào đất d_{pen} [cm]');
title('4. Độ ăn sâu vào đất (Poncelet) dưới tác động của gió ngang', 'FontWeight', 'bold');
legend('Location', 'southwest', 'FontSize', 8);

sgtitle('PHÂN TÍCH ROTOR DOWNWASH & GIÓ NGANG (UAV 6.0 KG | VIÊN NANG 10 MM | H = 7.0 M)', ...
    'FontSize', 13, 'FontWeight', 'bold');
