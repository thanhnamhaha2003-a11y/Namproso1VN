% =========================================================================
% MO PHONG & TOI UU: BAN HAT VUONG GOC MAT DOC (BAN SUA LOI HINH HOC)
% Quy uoc: x ngang, y huong LEN. Drone hover tai (0,H).
% Mat dat: y = -x*tan(alpha)  (doc xuong ve phia +x, cao dan ve phia -x)
% Phap tuyen huong ra ngoai: n = (sin a, cos a)
% Vuong goc  <=>  v_impact // -n = (-sin a, -cos a)  => BAN NGHIENG VE PHIA SUON CAO (x<0)
% Chua chay thu tren may nay - hay chay va kiem tra residual in ra.
% =========================================================================
clear; clc; close all;

%% 1. THONG SO
P.m = 0.003; P.d = 0.01; P.A = pi*(P.d/2)^2;
P.Cd = 0.47; P.rho = 1.225; P.g = 9.81;
P.H = 7;                   % do cao hover (m)
P.wx = 0;                  % gio ngang (m/s), + la thoi ve +x
CI_list = [0.5 1.0 1.5]*1e6;   % do cung dat (Pa) - THAY BANG SO DO THUC TE
D_req = 0.02;              % do cam yeu cau (m)
alpha_list = 0:10:40;      % goc doc (do)

% Co cau banh da
rw  = 0.045;               % ban kinh banh da (m) - da tang tu 30 mm
eta = 0.90;                % hieu suat truyen dong (CAN DO THUC NGHIEM)
KV = 1100; Vbat = 11.1; load_factor = 0.85;   % X2216 + 3S
RPM_max = KV*Vbat*load_factor;

%% 2. VAN TOC CHAM YEU CAU THEO DO CUNG DAT (dung thanh phan PHAP TUYEN)
% D = m*vn^2/(2*CI*A)  ->  vn = sqrt(2*CI*A*D/m)
fprintf('--- Van toc phap tuyen yeu cau de cam %.0f mm ---\n', D_req*1e3);
for CI = CI_list
    vn = sqrt(2*CI*P.A*D_req/P.m);
    fprintf('CI = %.1f MPa -> vn = %.1f m/s\n', CI/1e6, vn);
end
CI = 1.0e6;                                   % chon muc de toi uu (doi theo do thuc te)
V_req = sqrt(2*CI*P.A*D_req/P.m);

%% 3. TOI UU THEO GOC DOC
res = zeros(numel(alpha_list), 6);
opt = optimset('Display','off','TolX',1e-5,'TolFun',1e-8);
guess = [V_req+2, 5];
for k = 1:numel(alpha_list)
    a = alpha_list(k);
    f = @(x) cost(x, P, a, V_req);
    [x, fval] = fminsearch(f, guess, opt);
    guess = x;
    [Vi, thi, ~] = fly(x(1), x(2), P, a);
    RPM = x(1)/(rw*eta)*60/(2*pi);
    res(k,:) = [a, x(1), x(2), Vi, thi, RPM];
    fprintf('a=%2d | Vout=%.2f | theta=%.2f | Vimp=%.2f | angle=%.2f | RPM=%.0f | cost=%.2e\n', ...
        a, x(1), x(2), Vi, thi, RPM, fval);
end
T = array2table(res, 'VariableNames', ...
    {'Alpha_deg','Vout_mps','ServoTheta_deg','Vimpact_mps','ImpactAngle_deg','FlywheelRPM'});
disp(T);
fprintf('RPM toi da khoi dong co (%.0fS): %.0f. Dat yeu cau? %d\n', Vbat/3.7, RPM_max, max(res(:,6))<=RPM_max);
writetable(T, 'lookup_table.csv');

%% 4. MONTE CARLO (sai so servo, truot banh da, gio ngang)
N = 1000; sig_th = 1.5; sig_V = 0.03;    % do, ti le
sig_w = 1.5;                              % m/s
a = 20;  x0 = res(res(:,1)==a, 2:3);
dep = zeros(N,1); beta = zeros(N,1);
for i = 1:N
    Pi = P; Pi.wx = sig_w*randn;
    Vo = x0(1)*(1+sig_V*randn); th = x0(2)+sig_th*randn;
    [Vi, thi, vn] = fly(Vo, th, Pi, a);
    beta(i) = thi - a;                    % lech khoi phap tuyen (do)
    dep(i)  = P.m*vn^2/(2*CI*P.A);
end
fprintf('\nMonte Carlo (alpha=%d): do cam TB = %.1f mm, std = %.1f mm, P(>=%.0fmm) = %.0f%%\n', ...
    a, mean(dep)*1e3, std(dep)*1e3, D_req*1e3, 100*mean(dep>=D_req));
fprintf('Lech phap tuyen TB = %.1f deg, std = %.1f deg\n', mean(beta), std(beta));

%% 5. VE QUY DAO DUNG HINH HOC
a = 20; xo = res(res(:,1)==a, 2:3);
[~, ~, ~, S] = fly(xo(1), xo(2), P, a);
figure; plot(S(:,1), S(:,2), 'b-', 'LineWidth', 2); hold on;
xh = S(end,1); yh = S(end,2);
xg = linspace(xh-3, 1, 50); plot(xg, -xg*tand(a), 'k-', 'LineWidth', 3);
plot(0, P.H, 'go', 'MarkerFaceColor', 'g'); plot(xh, yh, 'ro', 'MarkerFaceColor', 'r');
quiver(xh, yh, sind(a), cosd(a), 1.5, 'r', 'LineWidth', 2);          % phap tuyen ngoai
vh = S(end,3:4)/norm(S(end,3:4));
quiver(xh, yh, -vh(1), -vh(2), 1.5, 'g', 'LineWidth', 2);            % -v (phai trung phap tuyen)
axis equal; grid on; xlabel('x (m)'); ylabel('y (m)');
legend('Quy dao','Mat doc','Drone','Diem cham','Phap tuyen n','-V cham');
title(sprintf('alpha=%d, theta=%.1f, Vout=%.1f m/s', a, xo(2), xo(1)));

%% ===== HAM =====
function c = cost(x, P, a, Vreq)
    [Vi, thi, ~] = fly(x(1), x(2), P, a);
    c = ((Vi - Vreq)/Vreq)^2 + ((thi - a)/10)^2;   % chuan hoa
end

function [Vi, ang, vn, S] = fly(Vout, th_deg, P, a)
    th = deg2rad(th_deg);
    s0 = [0; P.H; -Vout*sin(th); -Vout*cos(th)];   % ban nghieng ve phia x<0 (suon cao)
    k = 0.5*P.rho*P.Cd*P.A/P.m;
    ode = @(t,s) [s(3); s(4); ...
        -k*hypot(s(3)-P.wx,s(4))*(s(3)-P.wx); ...
        -P.g - k*hypot(s(3)-P.wx,s(4))*s(4)];
    ev = @(t,s) deal(s(2)+s(1)*tand(a), 1, -1);
    o = odeset('Events', ev, 'RelTol',1e-7,'AbsTol',1e-8);
    [~, S] = ode45(ode, [0 3], s0, o);
    vx = S(end,3); vy = S(end,4);
    Vi  = hypot(vx, vy);
    ang = atan2d(-vx, -vy);               % goc cua -v so voi phuong thang dung (+ ve suon cao)
    vn  = Vi*cosd(ang - a);               % thanh phan phap tuyen
end
