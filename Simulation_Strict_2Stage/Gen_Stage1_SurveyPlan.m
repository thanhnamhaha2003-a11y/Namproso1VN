% =========================================================================
% TAO FILE BAY KHAO SAT GIAI DOAN 1 (UAV 5.0 KG - THAO CUM BAN)
% Bay quet lien tuc NGAY BEN TREN mat doc 20 do (X in [8..38], Y in [4..26])
% KHONG ban hat - chi thu du lieu LiDAR TF-Luna tu Gazebo de lap ban do DEM!
% =========================================================================
clear; clc;

% Dong bo 100% voi <spherical_coordinates> cua seed_slope_world.sdf!
homeLat = 47.397971;
homeLon = 8.546164;
homeAlt = 488.0;
R_earth = 6378137.0;

% Quet luoi chu Z phu toan bo mat doc 20 do (X: 8 -> 36m, Y: 5 -> 25m)
% Cao do bay an toan Z_survey = 22.0m (cao hon dinh doc 13.7m va tang da)
Z_survey = 22.0;
x_lines  = [8, 36];
y_lines  = [5, 11, 16, 21, 25];

items = {};
seq = 1;
% Takeoff len 10m
items{end+1} = struct('AMSLAltAboveTerrain', 10, 'Altitude', 10, 'AltitudeMode', 1, ...
    'autoContinue', true, 'command', 22, 'doJumpId', seq, 'frame', 3, ...
    'params', {{0, 0, 0, NaN, homeLat, homeLon, 10}}, 'type', 'SimpleItem');

for iy = 1:length(y_lines)
    xs = x_lines;
    if mod(iy, 2) == 0, xs = fliplr(xs); end
    for x = xs
        seq = seq + 1;
        y = y_lines(iy);
        lat = homeLat + (y / R_earth) * (180/pi);
        lon = homeLon + (x / (R_earth * cosd(homeLat))) * (180/pi);
        items{end+1} = struct('AMSLAltAboveTerrain', Z_survey, 'Altitude', Z_survey, 'AltitudeMode', 1, ...
            'autoContinue', true, 'command', 16, 'doJumpId', seq, 'frame', 3, ...
            'params', {{0, 0.5, 0, NaN, lat, lon, Z_survey}}, 'type', 'SimpleItem');
    end
end

% Return to Launch
seq = seq + 1;
items{end+1} = struct('autoContinue', true, 'command', 20, 'doJumpId', seq, 'frame', 2, ...
    'params', {{0, 0, 0, 0, 0, 0, 0}}, 'type', 'SimpleItem');

plan = struct('fileType', 'Plan', ...
    'geoFence', struct('circles', {{}}, 'polygons', {{}}, 'version', 2), ...
    'groundStation', 'QGroundControl', ...
    'mission', struct('cruiseSpeed', 3.5, 'firmwareType', 12, 'globalPlanAltitudeMode', 1, ...
        'hoverSpeed', 2.0, 'items', {items}, 'plannedHomePosition', [homeLat, homeLon, homeAlt], ...
        'vehicleType', 2, 'version', 2), ...
    'rallyPoints', struct('points', {{}}, 'version', 2), 'version', 1);

fid = fopen('Mission_Stage1_Survey.plan', 'w');
fwrite(fid, jsonencode(plan, 'PrettyPrint', true), 'char');
fclose(fid);
fprintf('[OK] Da tao Mission_Stage1_Survey.plan (Bay quet khao sat Giai doan 1 - UAV 5.0 kg)!\n');
