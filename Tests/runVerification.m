function runVerification()
% RUNVERIFICATION Verify mechanical signs, DIA42 driver, HW-290 filter,
% +/-32 deg V-stop rails, native Fuzzy Toolbox (.fis), PID, and LQR.

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(rootDir));
p = dia42Parameters(2.75e-4);

% 1. Mechanical plant sign & instability check
assert(norm(mechanicalPlant([0;0;0], 0, 0, p)) < 1e-12, 'Zero equilibrium failed.');
dPlus = mechanicalPlant([0.05;0;0], 0, 0, p);
dTorque = mechanicalPlant([0;0;0], 0.05, 0, p);
assert(dPlus(2) > 0 && dTorque(2) < 0 && dTorque(3) > 0, 'Sign convention check failed.');
[~, A] = mechanicalPlant([0;0;0], 0, 0, p);
assert(max(real(eig(A))) > 0, 'Upright equilibrium must be unstable open-loop.');

% 2. DIA42 driver stall torque & back-EMF droop
drv = struct('current', 0, 'dir', 0, 'deadTimer', 0);
for k = 1:40, [drv, tauStall] = dia42MotorDriver(0.10, 0, 0, p, drv, 5e-4, false); end
assert(tauStall > 0.085 && tauStall <= 0.105, 'DIA42 stall torque check failed.');
drvH = struct('current', 0, 'dir', 1, 'deadTimer', 0);
wHigh = 3500 * 2 * pi / 60;
for k = 1:40, [drvH, tauHigh] = dia42MotorDriver(0.10, wHigh, wHigh, p, drvH, 5e-4, false); end
assert(tauHigh < 0.04, 'DIA42 high-RPM back-EMF droop check failed.');

% 3. Native MATLAB Fuzzy Logic Toolbox (.fis) check
fis = createFuzzyFIS(p.fuzzy.fisFile);
fisLoaded = readfis(p.fuzzy.fisFile);
assert(abs(evalfis(fisLoaded, [0 0])) < 1e-6, 'Fuzzy zero-input output must be zero.');
assert(evalfis(fisLoaded, [0.8 0.5]) > 0.5 && evalfis(fisLoaded, [-0.8 -0.5]) < -0.5, 'Fuzzy sign check failed.');

% 4. Closed-loop 6 deg recovery for PID, Native Fuzzy Toolbox, and LQR
for mode = {'PID', 'Fuzzy', 'LQR'}
    r = simulateRobot(p, mode{1}, struct('fis', fisLoaded));
    ok = isfinite(r.metrics.SettlingTime) && abs(rad2deg(r.log.theta(end))) < 2.0 && r.metrics.MaximumBodyAngle_deg < 32.0;
    assert(ok, sprintf('%s failed 6 deg closed-loop settling check.', mode{1}));
    fprintf('[PASS] %-6s | Ts=%.3fs | Ov=%.1f%% | MaxRPM=%.0f | Final=%.2f deg\n', ...
        mode{1}, r.metrics.SettlingTime, r.metrics.Overshoot, r.metrics.MaxWheelRPM, rad2deg(r.log.theta(end)));
end

% 5. Open-loop drop V-rail stop check (+/- 32 deg)
pDrop = p; pDrop.initial.theta = deg2rad(10);
rDrop = simulateRobot(pDrop, 'OpenLoop', struct('useDriver', false, 'Tstop', 2.0));
assert(abs(rad2deg(rDrop.log.theta(end)) - 32.0) < 0.5, 'V-stop rail failed to catch open-loop drop.');
fprintf('[PASS] V-Stop | Open-loop drop caught cleanly at %.2f deg\n', rad2deg(rDrop.log.theta(end)));
fprintf('\nAll verification checks passed!\n');
end
