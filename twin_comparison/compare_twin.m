function results = compare_twin(folder)
% COMPARE_TWIN  Exercise G: digital twin vs real arm.
%
%   compare_twin            uses the CSV files in the current folder
%   compare_twin(folder)    uses the CSV files in that folder
%
% Inputs (fill them in during the test session):
%   twin_trials.csv  one row per move:
%       point, trial          which test point, which repeat (1..3)
%       target_x/y/z          what you typed after MOVE (mm)
%       fw_x/y/z              the firmware's own FK, last 3 numbers of the
%                             LOG line the Nano prints after DONE
%       real_x/y/z            where the ball centre really was (measured)
%   tee_trials.csv   trial, success (1/0), cycle_time_s, notes
%
% What it compares:
%   twin vs target   MATLAB twin FK(IK(target)): should be ~0 mm (checks the twin)
%   C vs twin        firmware FK vs twin: should be ~0 mm (checks ik.c = twin)
%   real vs twin     the real accuracy of the arm (calibration, backlash, sag)
%   repeatability    spread of the 3 trials around their own mean (ISO 9283 style)
%
% Outputs: a table in the command window, results struct, and three PNGs.

if nargin < 1, folder = pwd; end

% ---- arm geometry: MUST match ik.c / the firmware GEO line / Step 1 ----
geo.H = 90; geo.L1 = 146.1; geo.L2 = 370; geo.L3 = 81;
pitch = 0;                                  % operating pitch (gripper level)

T = readtable(fullfile(folder, 'twin_trials.csv'));
keep = ~isnan(T.real_x);                    % rows that have been measured
if ~any(keep), error('No measured rows yet: fill in real_x/y/z in twin_trials.csv'); end

point  = T.point(keep);
target = [T.target_x(keep) T.target_y(keep) T.target_z(keep)];
real   = [T.real_x(keep)   T.real_y(keep)   T.real_z(keep)];
fw     = [T.fw_x(keep)     T.fw_y(keep)     T.fw_z(keep)];
n = size(target, 1);

% ---- twin prediction ----------------------------------------------------
twin = nan(n, 3);
for k = 1:n
    twin(k, :) = twin_predict(target(k, :), pitch, geo);
end

err_twin_target = vecnorm3(twin - target);
err_real_twin   = vecnorm3(real - twin);
err_xyz         = real - twin;              % signed, per axis

has_fw = ~all(isnan(fw(:, 1)));
if has_fw
    err_fw_twin = vecnorm3(fw - twin);
end

% ---- repeatability per point -------------------------------------------
pts = unique(point);
rep = nan(numel(pts), 1);  acc = rep;  r_xy = rep;
for i = 1:numel(pts)
    rows = point == pts(i);
    P = real(rows, :);
    c = mean(P, 1);
    l = vecnorm3(P - c);
    if size(P, 1) > 1
        rep(i) = mean(l) + 3 * std(l);      % ISO 9283 repeatability RP
    end
    acc(i)  = norm(c - mean(twin(rows, :), 1));   % ISO 9283 accuracy AP
    r_xy(i) = hypot(mean(target(rows, 1)), mean(target(rows, 2)));
end

% ---- print ---------------------------------------------------------------
fprintf('\n=== Digital twin vs real arm (%d moves, %d points) ===\n', n, numel(pts));
fprintf('twin vs target : mean %.2f  max %.2f mm   (should be ~0)\n', ...
        mean(err_twin_target), max(err_twin_target));
if has_fw
    fprintf('C vs twin      : mean %.2f  max %.2f mm   (should be < 1)\n', ...
            mean(err_fw_twin), max(err_fw_twin));
end
fprintf('real vs twin   : mean %.1f  max %.1f  RMS %.1f mm\n', ...
        mean(err_real_twin), max(err_real_twin), sqrt(mean(err_real_twin.^2)));
fprintf('mean signed error x %.1f  y %.1f  z %.1f mm\n', mean(err_xyz, 1));
fprintf('\npoint  reach_mm  accuracy_AP_mm  repeatability_RP_mm\n');
for i = 1:numel(pts)
    fprintf('%5d  %8.0f  %14.1f  %19.1f\n', pts(i), r_xy(i), acc(i), rep(i));
end

% ---- tee trials --------------------------------------------------------
results.tee = struct();
teefile = fullfile(folder, 'tee_trials.csv');
if exist(teefile, 'file')
    E = readtable(teefile);
    ok = E.success(~isnan(E.success));
    ct = E.cycle_time_s(E.success == 1 & ~isnan(E.cycle_time_s));
    if ~isempty(ok)
        sr = 100 * mean(ok);
        fprintf('\nTee trials: %d/%d successful (%.0f%%)', sum(ok), numel(ok), sr);
        if ~isempty(ct)
            fprintf(', cycle time mean %.1f s (min %.1f, max %.1f)', mean(ct), min(ct), max(ct));
        end
        fprintf('\n');
        results.tee = struct('success_rate', sr, 'cycle_times', ct);
    end
end

% ---- figures -------------------------------------------------------------
f1 = figure('Name', 'Top view: twin vs real');
plot(twin(:, 1), twin(:, 2), 'ko', 'MarkerSize', 8); hold on
plot(real(:, 1), real(:, 2), 'r.', 'MarkerSize', 14);
quiver(twin(:, 1), twin(:, 2), real(:, 1) - twin(:, 1), real(:, 2) - twin(:, 2), 0, 'r');
plot(0, 0, 'b^', 'MarkerFaceColor', 'b');
axis equal; grid on; xlabel('x (mm)'); ylabel('y (mm)');
legend('twin prediction', 'real (measured)', 'error', 'base', 'Location', 'southwest');
title('Top view: real ball position vs digital twin (arrows to scale)');

f2 = figure('Name', 'Error vs reach');
r_all = hypot(target(:, 1), target(:, 2));
plot(r_all, err_real_twin, 'o'); grid on
xlabel('horizontal reach r (mm)'); ylabel('|real - twin| (mm)');
title('Position error vs reach');

f3 = figure('Name', 'Error per axis');
bar(err_xyz); grid on
legend('x', 'y', 'z'); xlabel('move number'); ylabel('real - twin (mm)');
title('Signed error per axis (a constant offset = calibration, not noise)');

print(f1, fullfile(folder, 'twin_top_view.png'), '-dpng');
print(f2, fullfile(folder, 'twin_error_vs_reach.png'), '-dpng');
print(f3, fullfile(folder, 'twin_error_axes.png'), '-dpng');

results.err_twin_target = err_twin_target;
results.err_real_twin = err_real_twin;
results.err_xyz = err_xyz;
results.accuracy_AP = acc;
results.repeatability_RP = rep;
if has_fw, results.err_fw_twin = err_fw_twin; end
end

% =========================================================================
function p = twin_predict(target, pitch_deg, geo)
% Where the digital twin says the ball centre ends up for this target.
% TO USE THE STEP 1 TWIN instead of this analytic version, replace the body
% with your twin's own calls, e.g. for a rigidBodyTree model:
%     q = your_ik(target);                          % joint angles
%     Tm = getTransform(robot, q, 'ball_centre');   % end frame
%     p = Tm(1:3, 4)';
pitch = deg2rad(pitch_deg);
x = target(1); y = target(2); z = target(3);
base = atan2(y, x);
r = hypot(x, y);
rw = r - geo.L3 * cos(pitch);
zw = z - geo.H - geo.L3 * sin(pitch);
D = (rw^2 + zw^2 - geo.L1^2 - geo.L2^2) / (2 * geo.L1 * geo.L2);
if abs(D) > 1, p = [nan nan nan]; return; end   % out of reach
elbow = -acos(D);                                % elbow up
shoulder = atan2(zw, rw) - atan2(geo.L2 * sin(elbow), geo.L1 + geo.L2 * cos(elbow));
wrist = pitch - shoulder - elbow;
% forward kinematics of those angles
a1 = shoulder; a2 = a1 + elbow; a3 = a2 + wrist;
rr = geo.L1 * cos(a1) + geo.L2 * cos(a2) + geo.L3 * cos(a3);
zz = geo.H + geo.L1 * sin(a1) + geo.L2 * sin(a2) + geo.L3 * sin(a3);
p = [rr * cos(base), rr * sin(base), zz];
end

function d = vecnorm3(M)
d = sqrt(sum(M.^2, 2));
end
