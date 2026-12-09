function report = compareControllers(saveArtifacts)
% COMPARECONTROLLERS Compare PID, Native MATLAB Fuzzy Logic Toolbox (DIA42_Fuzzy_PD.fis),
% and LQR across 4 scenarios on the realistic DIA42B10W21A hardware rig.

if nargin < 1 || isempty(saveArtifacts), saveArtifacts = true; end

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(rootDir));

p = dia42Parameters(2.75e-4);
if exist(p.fuzzy.fisFile, 'file') == 2
    fis = readfis(p.fuzzy.fisFile);
else
    fis = createFuzzyFIS(p.fuzzy.fisFile);
end

modes = {'PID', 'Fuzzy', 'LQR'};
labels = {'PID', 'Fuzzy (Toolbox)', 'LQR'};
colors = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.13 0.55 0.13];
styles = {'-', '--', '-.'};

%% Scenario 1: 6 deg Initial Tilt Recovery
resNom = cell(1, 3);
for k = 1:3
    resNom{k} = simulateRobot(p, modes{k}, struct('fis', fis));
end

%% Scenario 2: 0.030 N m External Push Disturbance (0.12 s at t = 1.5 s)
pDist = p;
pDist.initial.theta = 0.0;
resDist = cell(1, 3);
distOpts = struct('fis', fis, 'disturbanceEnabled', true, ...
    'disturbanceMagnitude', 0.030, 'disturbanceStart', 1.5, 'disturbanceDuration', 0.12);
for k = 1:3
    resDist{k} = simulateRobot(pDist, modes{k}, distOpts);
end

%% Scenario 3: Wheel Inertia Uncertainty Sweep (Iw = 2.0e-4 .. 3.5e-4 kg m^2)
iwVals = [2.0e-4, 2.75e-4, 3.5e-4];
resSweep = cell(numel(iwVals), 3);
for i = 1:numel(iwVals)
    pIw = dia42Parameters(iwVals(i));
    for k = 1:3
        resSweep{i, k} = simulateRobot(pIw, modes{k}, struct('fis', fis));
    end
end

%% Scenario 4: Maximum Recoverable Tilt Angle Envelope (2..15 deg)
maxCatch = zeros(3, 1);
for k = 1:3
    best = 0;
    for aDeg = 2:15
        pA = p; pA.initial.theta = deg2rad(aDeg);
        rT = simulateRobot(pA, modes{k}, struct('fis', fis));
        ok = isfinite(rT.metrics.SettlingTime) && abs(rad2deg(rT.log.theta(end))) < 2.0 && rT.metrics.MaximumBodyAngle_deg < 31.9;
        if ok, best = aDeg; else, break; end
    end
    maxCatch(k) = best;
end

%% Metrics Summary Table
ts = zeros(3,1); ov = zeros(3,1); rmsDeg = zeros(3,1); ssDeg = zeros(3,1);
maxRPM = zeros(3,1); maxTau = zeros(3,1); maxI = zeros(3,1); effort = zeros(3,1);
distPeak = zeros(3,1);

for k = 1:3
    m = resNom{k}.metrics;
    ts(k) = m.SettlingTime;
    ov(k) = m.Overshoot;
    rmsDeg(k) = m.RMSBodyError_deg;
    ssDeg(k) = m.SteadyStateError_deg;
    maxRPM(k) = m.MaxWheelRPM;
    maxTau(k) = m.MaxTorque_mNm;
    maxI(k) = m.MaxCurrent_A;
    effort(k) = m.ControlEffort;
    distPeak(k) = resDist{k}.metrics.MaximumBodyAngle_deg;
end

summaryTable = table(labels(:), ts, ov, rmsDeg, ssDeg, maxRPM, maxTau, maxI, effort, distPeak, maxCatch, ...
    'VariableNames', {'Controller', 'SettlingTime_s', 'Overshoot_pct', 'RMS_deg', ...
    'SteadyState_deg', 'MaxWheel_RPM', 'MaxTorque_mNm', 'MaxCurrent_A', ...
    'ControlEffort', 'DisturbancePeak_deg', 'MaxRecoverable_deg'});

fprintf('\n=== DIA42B10W21A Controller Comparison (PID vs Native Fuzzy Toolbox vs LQR) ===\n');
disp(summaryTable);

[~, K_lqr] = lqrController([0;0;0], p);
fprintf('Arduino Uno 200 Hz (Ts = %.3f s) Controller Settings:\n', p.sim.Ts);
fprintf('  PID   : Kp=%.3f, Ki=%.3f, Kd=%.3f, Kw=%.4f\n', p.pid.Kp, p.pid.Ki, p.pid.Kd, p.pid.Kw);
fprintf('  Fuzzy : %s | Se=%.1f, Sd=%.2f, Stau=%.3f, Kw=%.4f\n', p.fuzzy.fisFile, p.fuzzy.Se, p.fuzzy.Sd, p.fuzzy.Stau, p.fuzzy.Kw);
fprintf('  LQR   : K=[%.6f, %.6f, %.6f]\n\n', K_lqr(1), K_lqr(2), K_lqr(3));

%% Generate 5 Comparison Figures
rpmScale = 60 / (2 * pi);

f1 = figure('Name', '01 - 6 deg Tilt Recovery', 'Color', 'w', 'Position', [60 40 1240 800]);
tl1 = tiledlayout(f1, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl1, 'DIA42B10W21A 6 deg Tilt Recovery (Arduino Uno 200 Hz + HW-290 + V-Stops)', 'FontWeight', 'bold');
nexttile(tl1); hold on;
for k = 1:3, plot(resNom{k}.log.t, rad2deg(resNom{k}.log.theta), styles{k}, 'Color', colors(k,:), 'LineWidth', 1.6); end
yline(2, 'k:'); yline(-2, 'k:'); xlabel('Time (s)'); ylabel('Angle (deg)'); title('Body Tilt \theta'); grid on; legend(labels, 'Location', 'best');
nexttile(tl1); hold on;
for k = 1:3, plot(resNom{k}.log.t, rad2deg(resNom{k}.log.thetaDot), styles{k}, 'Color', colors(k,:), 'LineWidth', 1.5); end
xlabel('Time (s)'); ylabel('Rate (deg/s)'); title('Body Angular Rate'); grid on;
nexttile(tl1); hold on;
for k = 1:3, plot(resNom{k}.log.t, resNom{k}.log.phiDot * rpmScale, styles{k}, 'Color', colors(k,:), 'LineWidth', 1.5); end
xlabel('Time (s)'); ylabel('Speed (RPM)'); title('Wheel Speed (RPM)'); grid on;
nexttile(tl1); hold on;
for k = 1:3, plot(resNom{k}.log.t, 1000 * resNom{k}.log.torqueActual, styles{k}, 'Color', colors(k,:), 'LineWidth', 1.5); end
yline(100, 'r--'); yline(-100, 'r--'); xlabel('Time (s)'); ylabel('Torque (mN m)'); title('Motor Torque (\pm100 mN m)'); grid on;
nexttile(tl1); hold on;
for k = 1:3, plot(resNom{k}.log.t, 100 * resNom{k}.log.pwmDuty, styles{k}, 'Color', colors(k,:), 'LineWidth', 1.4); end
xlabel('Time (s)'); ylabel('PWM (%)'); title('Arduino 8-bit PWM Duty'); grid on;
nexttile(tl1); hold on;
for k = 1:3, plot(resNom{k}.log.t, rad2deg(resNom{k}.log.estThetaError), styles{k}, 'Color', colors(k,:), 'LineWidth', 1.3); end
xlabel('Time (s)'); ylabel('Error (deg)'); title('HW-290 Complementary Filter Error'); grid on;

f2 = figure('Name', '02 - Disturbance Rejection', 'Color', 'w', 'Position', [90 70 1160 400]);
tl2 = tiledlayout(f2, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl2, 'External Push Disturbance Rejection (0.030 N m, 0.12 s at t = 1.5 s)', 'FontWeight', 'bold');
nexttile(tl2); hold on;
for k = 1:3, plot(resDist{k}.log.t, rad2deg(resDist{k}.log.theta), styles{k}, 'Color', colors(k,:), 'LineWidth', 1.6); end
xline(1.5, 'k:', 'Push'); xlabel('Time (s)'); ylabel('Angle (deg)'); title('Body Angle'); grid on; legend(labels, 'Location', 'best');
nexttile(tl2); hold on;
for k = 1:3, plot(resDist{k}.log.t, resDist{k}.log.phiDot * rpmScale, styles{k}, 'Color', colors(k,:), 'LineWidth', 1.5); end
xlabel('Time (s)'); ylabel('Speed (RPM)'); title('Wheel Speed'); grid on;
nexttile(tl2); hold on;
for k = 1:3, plot(resDist{k}.log.t, 1000 * resDist{k}.log.torqueActual, styles{k}, 'Color', colors(k,:), 'LineWidth', 1.5); end
xlabel('Time (s)'); ylabel('Torque (mN m)'); title('Motor Torque'); grid on;

f3 = figure('Name', '03 - Metrics Comparison', 'Color', 'w', 'Position', [120 90 1120 650]);
tl3 = tiledlayout(f3, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl3, 'Quantitative Metrics: PID vs Native Fuzzy Toolbox vs LQR', 'FontWeight', 'bold');
cats = categorical(labels); cats = reordercats(cats, labels);
mData = {ts, ov, rmsDeg, maxRPM, distPeak, maxCatch};
mTitles = {'Settling Time (s)', 'Peak Overshoot (%)', 'RMS Body Error (deg)', ...
    'Peak Wheel Speed (RPM)', 'Disturbance Peak (deg)', 'Max Recoverable Tilt (deg)'};
for idx = 1:6
    nexttile(tl3);
    b = bar(cats, mData{idx}); b.FaceColor = 'flat';
    for c = 1:3, b.CData(c,:) = colors(c,:); end
    title(mTitles{idx}); grid on;
end

f4 = figure('Name', '04 - Iw Sweep & Motor Envelope', 'Color', 'w', 'Position', [150 110 1140 480]);
tl4 = tiledlayout(f4, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl4, 'Inertia Uncertainty (I_w = 2.0..3.5e-4) & DIA42 24 V Torque-Speed Envelope', 'FontWeight', 'bold');
nexttile(tl4); hold on;
iwTxt = {'I_w=2.0e-4', 'I_w=2.75e-4', 'I_w=3.5e-4'};
for i = 1:3
    plot(resSweep{i,3}.log.t, rad2deg(resSweep{i,3}.log.theta), styles{i}, 'Color', colors(3,:), 'LineWidth', 1.5, 'DisplayName', ['LQR ' iwTxt{i}]);
    plot(resSweep{i,2}.log.t, rad2deg(resSweep{i,2}.log.theta), styles{i}, 'Color', colors(2,:), 'LineWidth', 1.2, 'DisplayName', ['Fuzzy ' iwTxt{i}]);
end
xlabel('Time (s)'); ylabel('Angle (deg)'); title('6 deg Recovery Across I_w Range'); grid on; legend('Location', 'best');
nexttile(tl4); hold on;
rpmEnv = linspace(-3900, 3900, 200); omegaEnv = rpmEnv * 2 * pi / 60;
vEff = p.motor.Vdc - p.motor.Vdrop;
plot(rpmEnv, 1000 * min(p.motor.Tmax, max(0, p.motor.Kt * (vEff - p.motor.Ke * omegaEnv) / p.motor.Req)), 'k--', 'LineWidth', 1.2, 'DisplayName', '24 V Envelope');
plot(rpmEnv, 1000 * max(-p.motor.Tmax, min(0, p.motor.Kt * (-vEff - p.motor.Ke * omegaEnv) / p.motor.Req)), 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
for k = 1:3
    plot(resNom{k}.log.phiDot * rpmScale, 1000 * resNom{k}.log.torqueActual, 'Color', colors(k,:), 'LineWidth', 1.5, 'DisplayName', labels{k});
end
xlabel('Wheel Speed (RPM)'); ylabel('Torque (mN m)'); title('Operating Trajectories inside DIA42 Limit'); grid on; legend('Location', 'best');

% Figure 5 uses MATLAB Fuzzy Logic Toolbox native plotmf / gensurf
f5 = figure('Name', '05 - Native Fuzzy Toolbox Surface & MFs', 'Color', 'w', 'Position', [180 130 1120 460]);
subplot(1, 2, 1);
gensurf(fis);
title('Native Fuzzy Toolbox Control Surface (gensurf)');
subplot(1, 2, 2);
plotmf(fis, 'input', 1);
title('Input 1 (Error) Membership Functions (plotmf)');

if saveArtifacts
    plotDir = fullfile(rootDir, 'Results', 'plots');
    dataDir = fullfile(rootDir, 'Results', 'exportedData');
    if ~exist(plotDir, 'dir'), mkdir(plotDir); end
    if ~exist(dataDir, 'dir'), mkdir(dataDir); end
    exportgraphics(f1, fullfile(plotDir, '01_TiltRecovery_PID_Fuzzy_LQR.png'), 'Resolution', 180);
    exportgraphics(f2, fullfile(plotDir, '02_DisturbanceRejection.png'), 'Resolution', 180);
    exportgraphics(f3, fullfile(plotDir, '03_MetricsComparison.png'), 'Resolution', 180);
    exportgraphics(f4, fullfile(plotDir, '04_IwSweep_MotorEnvelope.png'), 'Resolution', 180);
    exportgraphics(f5, fullfile(plotDir, '05_NativeFuzzySurface_MFs.png'), 'Resolution', 180);
    writetable(summaryTable, fullfile(dataDir, 'DIA42_Comparison.csv'));
    save(fullfile(dataDir, 'DIA42_Comparison.mat'), 'p', 'summaryTable', 'resNom', 'resDist', 'resSweep', 'maxCatch', 'K_lqr');
    fprintf('Saved 5 plots to %s and CSV/MAT to %s\n', plotDir, dataDir);
end

report = struct('parameters', p, 'summaryTable', summaryTable, 'nominal', {resNom}, ...
    'disturbance', {resDist}, 'iwSweep', {resSweep}, 'maxCatch', maxCatch, 'K_lqr', K_lqr);
end
