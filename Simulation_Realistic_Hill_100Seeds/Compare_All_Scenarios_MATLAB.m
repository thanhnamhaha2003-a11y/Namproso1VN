%% SO SANH TOAN DIEN 4 KICH BAN MO PHONG GIEO 102 HAT -> CHOT CAU HINH TOI UU NHAT
%  Du an: UAV tu hanh ban hat giong Keo la tram (SVNCKH 2025-2026 - DUT)
%  Cac kich ban doi chieu (cung dia hinh doi cong 3D 5.8->26.3 deg, cung pin 6S 10.6 Ah):
%    1. KB1_slow    : Bay cham ky (v=3.5m/s, hold=1.5s), co xoay, chua bu goc
%    2. KB2_nocomp  : Bay nhanh (v=4.5m/s, hold=0.8s), co xoay, chua bu goc
%    3. KB3_opt     : TOI UU (v=4.5m/s, hold=0.8s), CO XOAY 90 deg + BU TOA DO PHAP TUYEN
%    4. KB4_noservo : DOI CHUNG THUC NGHIEM (v=4.5m/s, hold=0.8s), KHOA NONG alpha=0 deg
clear; clc; close all;

baseDir = 'F:\Dự án Drone bắn hạt giống\Simulation_Realistic_Hill_100Seeds';
T = readtable(fullfile(baseDir, 'hill_100seeds_targets.csv'));
okIdx = (T.Allow_Shoot == 1);
xt_ok = T.X_m(okIdx); yt_ok = T.Y_m(okIdx);

cases = {
    'KB1_slow',    'KB1: Chậm (3.5m/s, chưa bù)';
    'KB2_nocomp',  'KB2: Nhanh (4.5m/s, chưa bù)';
    'KB3_opt',     'KB3: Siết 15cm (Xoay 90°+Bù)';
    'KB4_noservo', 'KB4: Khóa nòng α=0° (15cm)';
    'KB5_pareto',  'KB5: Tối ưu Pareto (30cm+Bù)'
};

resName = {}; tAirArr = []; batRemArr = []; seedErrArr = []; depthArr = []; optPctArr = [];
shotTables = struct();

fprintf('=================================================================================================\n');
fprintf('  BANG SO SANH THUC NGHIEM MO PHONG 4 KICH BAN (102 HAT | UAV 6.0 kg | PIN 6S 10,600 mAh)\n');
fprintf('=================================================================================================\n');
fprintf('%-32s | %8s | %9s | %11s | %9s | %8s\n', ...
    'Kich ban', 'Bay(ph)', 'Pin 6S(%)', 'Lech hat(cm)', 'Do sau(cm)', 'Dat(%)');
fprintf('-------------------------------------------------------------------------------------------------\n');

for k = 1:size(cases, 1)
    cid = cases{k, 1};
    lbl = cases{k, 2};
    fLog  = fullfile(baseDir, ['log_' cid '.csv']);
    fShot = fullfile(baseDir, ['shots_' cid '.csv']);
    if ~isfile(fLog) || ~isfile(fShot)
        fprintf('%-32s | (Chua chay - hay chay de bo sung vao bang so sanh)\n', lbl);
        continue;
    end
    L = readtable(fLog);
    S = readtable(fShot);
    shotTables.(cid) = S;

    airIdx = (L.Z_m > 0.5);
    tAir = (max(L.Time_s(airIdx)) - min(L.Time_s(airIdx))) / 60.0;
    batRem = (1.0 - (tAir / 60.0) * 49.5 / 10.6) * 100.0;

    if ismember('Seed_Err_XY_m', S.Properties.VariableNames)
        sErrCm = mean(S.Seed_Err_XY_m) * 100.0;
    else
        % Tinh khoang cach tu diem roi thuc (X_impact, Y_impact) toi diem muc tieu gan nhat
        errs = zeros(height(S), 1);
        for i = 1:height(S)
            idxT = find(T.ID == S.WP_ID(i), 1);
            if ~isempty(idxT)
                errs(i) = hypot(S.X_impact_m(i) - T.X_m(idxT), S.Y_impact_m(i) - T.Y_m(idxT));
            end
        end
        sErrCm = mean(errs) * 100.0;
    end

    if ismember('Depth_Actual_cm', S.Properties.VariableNames)
        dMean = mean(S.Depth_Actual_cm);
        optPct = 100.0 * mean(S.Depth_Actual_cm >= 2.0 & S.Depth_Actual_cm <= 3.5);
    else
        dMean = mean(S.Depth_WithServo_cm);
        optPct = 100.0 * mean(S.Optimal_2to35cm);
    end

    resName{end+1} = lbl; %#ok<SAGROW>
    tAirArr(end+1) = tAir; %#ok<SAGROW>
    batRemArr(end+1) = batRem; %#ok<SAGROW>
    seedErrArr(end+1) = sErrCm; %#ok<SAGROW>
    depthArr(end+1) = dMean; %#ok<SAGROW>
    optPctArr(end+1) = optPct; %#ok<SAGROW>

    fprintf('%-32s | %8.2f | %8.1f%% | %11.1f | %9.2f | %7.1f%%\n', ...
        lbl, tAir, batRem, sErrCm, dMean, optPct);
end
fprintf('=================================================================================================\n');

if isempty(resName)
    error('Chua co file log kich ban nao!');
end

%% VE 4 BIEU DO SO SANH & CHOT CAU HINH TOI UU
fig = figure('Name', 'So sanh toi uu hoa 4 kich ban mo phong (102 hat - UAV 6.0 kg)', ...
             'Color', 'w', 'Position', [70, 70, 1400, 800]);
xCat = categorical(resName, resName);

subplot(2, 2, 1);
b1 = bar(xCat, batRemArr, 'FaceColor', [0.18 0.55 0.85]); hold on;
yline(20, 'r--', 'Biên an toàn pin 20%', 'LineWidth', 1.4);
grid on; ylabel('Pin 6S 10.6Ah còn lại [%]');
title('1. Khả năng đáp ứng Pin 6S (10,600 mAh)', 'FontWeight', 'bold');
xtips = b1.XEndPoints; ytips = max(2, b1.YEndPoints);
text(xtips, ytips, compose('%.1f%%', batRemArr), 'HorizontalAlignment','center','VerticalAlignment','bottom','FontWeight','bold');

subplot(2, 2, 2);
b2 = bar(xCat, seedErrArr, 'FaceColor', [0.90 0.45 0.12]); hold on;
yline(20, 'g--', 'Ngưỡng chuẩn ±20 cm', 'LineWidth', 1.5);
grid on; ylabel('Sai số điểm rơi hạt TB [cm]');
title('2. Độ chính xác vị trí rơi hạt (Yêu cầu ≤ ±20 cm)', 'FontWeight', 'bold');
xtips = b2.XEndPoints; ytips = b2.YEndPoints;
text(xtips, ytips, compose('%.1f cm', seedErrArr), 'HorizontalAlignment','center','VerticalAlignment','bottom','FontWeight','bold');

subplot(2, 2, 3);
b3 = bar(xCat, depthArr, 'FaceColor', [0.20 0.68 0.35]); hold on;
yline(2.0, 'r--', 'Tối thiểu 2.0 cm', 'LineWidth', 1.2);
yline(3.5, 'k:', 'Tối đa 3.5 cm', 'LineWidth', 1.1);
grid on; ylim([0, 3.8]); ylabel('Độ ăn sâu TB vào đất [cm]');
title('3. Độ ăn sâu trung bình vào đất (102 hạt)', 'FontWeight', 'bold');
xtips = b3.XEndPoints; ytips = b3.YEndPoints;
text(xtips, ytips, compose('%.2f cm', depthArr), 'HorizontalAlignment','center','VerticalAlignment','bottom','FontWeight','bold');

subplot(2, 2, 4);
if (isfield(shotTables, 'KB5_pareto') || isfield(shotTables, 'KB3_opt')) && isfield(shotTables, 'KB4_noservo')
    if isfield(shotTables, 'KB5_pareto')
        S3 = shotTables.KB5_pareto; srvLbl = 'KB5 Thực chạy: Tối ưu Pareto (Xoay 90°+Bù)';
    else
        S3 = shotTables.KB3_opt; srvLbl = 'KB3 Thực chạy: Xoay 90° + Bù góc';
    end
    S4 = shotTables.KB4_noservo;
    fill([5, 28, 28, 5], [2.0, 2.0, 3.5, 3.5], [0.85 0.97 0.85], 'EdgeColor', 'none', ...
         'DisplayName', 'Vùng nảy mầm tối ưu (2.0-3.5 cm)'); hold on;
    scatter(S3.Beta_deg, S3.Depth_Actual_cm, 30, 'b', 'filled', 'DisplayName', srvLbl);
    scatter(S4.Beta_deg, S4.Depth_Actual_cm, 30, 'r', '^', 'filled', 'DisplayName', 'KB4 Thực chạy: Khóa nòng α=0°');
    % Duong ly thuyet Poncelet (KB5: vien nang dau nhon Cs=0.55, V=38.0 m/s; KB4: cau Cs=0.80, alpha=0 deg)
    bLine = linspace(5, 27, 40);
    coefP_cap = 0.003 / (0.55 * 1550 * (pi * 0.01^2 / 4));
    coefP_sph = 0.003 / (0.80 * 1550 * (pi * 0.01^2 / 4));
    dTheoSrv = coefP_cap * log(1 + 0.55*1550*38.0^2 / (2*650000)) * 100 * ones(size(bLine));
    dTheoNo  = coefP_sph * log(1 + 0.80*1550*(37.2*cosd(bLine)).^2 / (2*650000)) * 100 .* max(0.45, 1 - 0.65*sind(bLine).^2);
    plot(bLine, dTheoSrv, 'b--', 'LineWidth', 1.3, 'DisplayName', 'Lý thuyết Poncelet (Viên nang 10×24mm, 90°)');
    plot(bLine, dTheoNo,  'r--', 'LineWidth', 1.3, 'DisplayName', 'Lý thuyết Poncelet (Khóa nòng α=0°)');
    grid on; ylim([1.4, 3.6]); xlabel('Độ dốc sườn đồi \beta_i [°]'); ylabel('Độ ăn sâu [cm]');
    title('4. Đối chiếu Thực chạy (KB5 vs KB4) & Lý thuyết Poncelet', 'FontWeight', 'bold');
    legend('Location', 'southwest', 'FontSize', 7.5);
else
    b4 = bar(xCat, tAirArr, 'FaceColor', [0.45 0.35 0.78]); hold on;
    yline(10.28, 'r--', 'Giới hạn pin 6S an toàn (10.3 ph)', 'LineWidth', 1.3);
    grid on; ylabel('Thời gian bay trên không [phút]');
    title('4. Thời gian bay thực tế (Chạy thêm KB3 & KB4 để so sánh đầy đủ)', 'FontWeight', 'bold');
    text(b4.XEndPoints, b4.YEndPoints, compose('%.2f ph', tAirArr), 'HorizontalAlignment','center','VerticalAlignment','bottom','FontWeight','bold');
end

sgtitle('ĐÁNH GIÁ ĐA KỊCH BẢN MÔ PHỎNG → CHỐT CẤU HÌNH TỐI ƯU NHẤT (KB5 — PARETO)', 'FontSize', 13, 'FontWeight', 'bold');
