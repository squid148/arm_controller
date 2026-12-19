function results = compare_twin(logfile, realfile, teefile)
% COMPARE_TWIN  Exercise G: firmware vs digital twin vs real arm.
%
%   compare_twin('sim/g_workspace_log.txt')
%       C firmware (run in the PC simulator) vs the MATLAB twin over the
%       whole workspace. No arm needed.
%
%   compare_twin('locked_session.txt', 'real_measurements.csv')
%       Real arm (elbow locked) vs the twin. locked_session.txt is the
%       Serial Monitor output saved to a file; real_measurements.csv has
%       one row per move, in the same order as the LOG lines:
%           point, trial, real_x, real_y, real_z     (mm, measured)
%
%   compare_twin(..., ..., 'tee_trials.csv')   also summarises the tee runs
%
% The firmware prints after every move:
%   LOG,t_ms,target_x,target_y,target_z,pitch,base,shoulder,elbow,wrist,fk_x,fk_y,fk_z
% (angles = IK angles in degrees). Lines with a "[  123 ms]" prefix from the
% simulator are read too.
%
% Three comparisons:
%   C vs twin      firmware FK vs MATLAB twin FK for the same angles.
%                  Should be < 0.1 mm: proves ik.c matches the twin.
%   twin vs target the twin's position vs the target asked for.
%                  Should be < 0.1 mm: proves the IK is right.
%   real vs twin   measured position vs twin: the real accuracy.
%                  Plus repeatability per point (ISO 9283 RP = mean + 3 sd).

if nargin < 2, realfile = ''; end
if nargin < 3, teefile = ''; end

% ---- arm geometry: MUST match GEO in arm_controller.ino ----
geo.H = 90; geo.L1 = 146.1; geo.L2 = 370; geo.L3 = 81;

L = read_log(logfile);
n = size(L, 1);
if n == 0, error('No LOG lines found in %s', logfile); end
target = L(:, 2:4);
angles = L(:, 6:9);                  % IK degrees: base shoulder elbow wrist
fw     = L(:, 10:12);

twin = zeros(n, 3);
for k = 1:n
    twin(k, :) = twin_fk(angles(k, :), geo);
end

e_c_twin = vecnorm3(fw - twin);
e_twin_target = vecnorm3(twin - target);

fprintf('\n=== %s: %d moves ===\n', logfile, n);
fprintf('C vs twin       mean %.3f  max %.3f mm   (should be < 0.1)\n', mean(e_c_twin), max(e_c_twin));
fprintf('twin vs target  mean %.3f  max %.3f mm   (should be < 0.1)\n', mean(e_twin_target), max(e_twin_target));
fprintf('pitch reached   %.1f to %.1f deg\n', min(L(:, 5)), max(L(:, 5)));

results.target = target; results.twin = twin; results.fw = fw; results.angles = angles;
results.err_c_twin = e_c_twin; results.err_twin_target = e_twin_target;

[folder, base] = fileparts(logfile);
if isempty(folder), folder = pwd; end

% ---- workspace plot (always) ----
f1 = figure('Name', 'Workspace tested');
r = hypot(target(:, 1), target(:, 2));
scatter3(target(:, 1), target(:, 2), target(:, 3), 30, e_c_twin, 'filled'); hold on
plot3(0, 0, 0, 'k^', 'MarkerFaceColor', 'k');
cb = colorbar; ylabel(cb, '|C - twin| (mm)');
axis equal; grid on; xlabel('x (mm)'); ylabel('y (mm)'); zlabel('z (mm)');
title(sprintf('Targets tested (%d), coloured by firmware-twin difference', n));
view(-30, 30);
print(f1, fullfile(folder, [base '_workspace.png']), '-dpng');

% ---- real measurements ----
if ~isempty(realfile)
    R = readtable(realfile);
    keep = ~isnan(R.real_x);
    m = sum(keep);
    if m ~= n
        warning('%d measured rows but %d LOG lines: using the first %d of each.', m, n, min(m, n));
    end
    m = min(m, n);
    point = R.point(keep); point = point(1:m);
    real = [R.real_x(keep) R.real_y(keep) R.real_z(keep)]; real = real(1:m, :);
    tw = twin(1:m, :);
    e = vecnorm3(real - tw);
    exyz = real - tw;
    fprintf('\nreal vs twin    mean %.1f  max %.1f  RMS %.1f mm\n', mean(e), max(e), sqrt(mean(e.^2)));
    fprintf('mean signed error x %.1f  y %.1f  z %.1f mm\n', mean(exyz, 1));

    pts = unique(point);
    AP = nan(numel(pts), 1); RP = AP; rr = AP;
    for i = 1:numel(pts)
        rows = point == pts(i);
        P = real(rows, :); c = mean(P, 1);
        l = vecnorm3(P - c);
        if size(P, 1) > 1, RP(i) = mean(l) + 3 * std(l); end
        AP(i) = norm(c - mean(tw(rows, :), 1));
        rr(i) = hypot(mean(tw(rows, 1)), mean(tw(rows, 2)));
    end
    fprintf('\npoint  reach_mm  accuracy_AP_mm  repeatability_RP_mm\n');
    for i = 1:numel(pts)
        fprintf('%5d  %8.0f  %14.1f  %19.1f\n', pts(i), rr(i), AP(i), RP(i));
    end

    f2 = figure('Name', 'Top view: twin vs real');
    plot(tw(:, 1), tw(:, 2), 'ko', 'MarkerSize', 8); hold on
    plot(real(:, 1), real(:, 2), 'r.', 'MarkerSize', 14);
    quiver(tw(:, 1), tw(:, 2), exyz(:, 1), exyz(:, 2), 0, 'r');
    axis equal; grid on; xlabel('x (mm)'); ylabel('y (mm)');
    legend('twin prediction', 'real (measured)', 'error', 'Location', 'southwest');
    title('Top view: real ball position vs digital twin (arrows to scale)');
    print(f2, fullfile(folder, [base '_top_view.png']), '-dpng');

    f3 = figure('Name', 'Error per axis');
    bar(exyz); grid on; legend('x', 'y', 'z');
    xlabel('move number'); ylabel('real - twin (mm)');
    title('Signed error per axis (a constant offset = calibration, not noise)');
    print(f3, fullfile(folder, [base '_error_axes.png']), '-dpng');

    results.real = real; results.err_real_twin = e; results.err_xyz = exyz;
    results.accuracy_AP = AP; results.repeatability_RP = RP;
end

% ---- tee trials ----
if ~isempty(teefile)
    E = readtable(teefile);
    ok = E.success(~isnan(E.success));
    ct = E.cycle_time_s(E.success == 1 & ~isnan(E.cycle_time_s));
    if ~isempty(ok)
        fprintf('\nTee trials: %d/%d successful (%.0f%%)', sum(ok), numel(ok), 100 * mean(ok));
        if ~isempty(ct)
            fprintf(', cycle time mean %.1f s (min %.1f, max %.1f)', mean(ct), min(ct), max(ct));
        end
        fprintf('\n');
        results.tee_success_rate = 100 * mean(ok);
        results.tee_cycle_times = ct;
    end
end
end

% =========================================================================
function L = read_log(file)
% Every LOG line as a row of 12 numbers (t_ms ... fk_z).
txt = fileread(file);
lines = regexp(txt, '[^\r\n]+', 'match');
L = zeros(0, 12);
for i = 1:numel(lines)
    k = strfind(lines{i}, 'LOG,');
    if isempty(k), continue; end
    v = str2double(strsplit(lines{i}(k(1) + 4:end), ','));
    if numel(v) == 12 && all(~isnan(v)), L(end + 1, :) = v; end %#ok<AGROW>
end
end

function p = twin_fk(a_deg, geo)
% Digital twin forward kinematics: IK angles (deg) -> ball centre (mm).
% TO USE THE STEP 1 TWIN instead, replace the body with its own call, e.g.
%     Tm = getTransform(robot, deg2rad(a_deg), 'ball_centre'); p = Tm(1:3, 4)';
a = deg2rad(a_deg);
a1 = a(2); a2 = a1 + a(3); a3 = a2 + a(4);
r = geo.L1 * cos(a1) + geo.L2 * cos(a2) + geo.L3 * cos(a3);
z = geo.H + geo.L1 * sin(a1) + geo.L2 * sin(a2) + geo.L3 * sin(a3);
p = [r * cos(a(1)), r * sin(a(1)), z];
end

function d = vecnorm3(M)
d = sqrt(sum(M.^2, 2));
end
