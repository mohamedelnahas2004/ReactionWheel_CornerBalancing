function [s, out] = simulateStep(s, p, cfg)
% SIMULATESTEP One 200 Hz Arduino loop step + nested RK4/driver sub-steps + V-stop rails.
dtM = p.sim.Ts;
nSub = max(1, round(p.sim.nSub));
dt = dtM / nSub;

% 1. HW-290 IMU complementary filter + motor FG/encoder speed measurement
estState = struct('estTheta', s.estTheta, 'estThetaDot', s.estThetaDot, 'estPhiDot', s.estPhiDot);
[meas, estState, estInfo] = hw290Estimator(s.theta, s.thetaDot, s.thetaDDot, s.phiDot, p, estState, dtM);
s.estTheta = estState.estTheta;
s.estThetaDot = estState.estThetaDot;
s.estPhiDot = estState.estPhiDot;

% 2. Supervisory controller (200 Hz ZOH torque request)
switch lower(strrep(cfg.mode, ' ', ''))
    case {'pid', 'pidcontrol'}
        [tauRef, s.pidIntegral] = pidController(meas(1), meas(2), s.pidIntegral, p, dtM, meas(3));
    case {'fuzzy', 'fuzzypd', 'fuzzypdcontrol'}
        if isempty(cfg.fis)
            if exist(p.fuzzy.fisFile, 'file') == 2
                cfg.fis = readfis(p.fuzzy.fisFile);
            else
                cfg.fis = createFuzzyFIS(p.fuzzy.fisFile);
            end
        end
        tauRef = fuzzyController(meas(1), meas(2), meas(3), p, cfg.fis);
    case {'lqr', 'lqrcontrol'}
        tauRef = lqrController(meas, p);
    case {'open', 'openloop'}
        tauRef = 0.0;
    case 'manual'
        tauRef = cfg.manualTorque;
    otherwise
        error('Unknown controller mode: %s', cfg.mode);
end
tauRef = max(-p.motor.Tmax, min(p.motor.Tmax, tauRef));
s.lastTorqueRef = tauRef;

% 3. Optional external push disturbance
tauDist = 0.0;
if cfg.disturbanceEnabled && s.t >= cfg.disturbanceStart && s.t < cfg.disturbanceStart + cfg.disturbanceDuration
    tauDist = cfg.disturbanceMagnitude;
end

brakeEngaged = cfg.useDriver && p.motor.brakeOnOverTilt && (abs(s.theta) > p.limits.maxSafeBodyAngle);

% 4. Fast sub-steps: DIA42 built-in driver + RK4 mechanical plant + V-rail end-stops
for k = 1:nSub
    if cfg.useDriver
        drvState = struct('current', s.drvCurrent, 'dir', s.drvDir, 'deadTimer', s.drvDeadTimer);
        [drvState, tauWheel, drvInfo] = dia42MotorDriver(tauRef, s.phiDot, meas(3), p, drvState, dt, brakeEngaged);
        s.drvCurrent = drvState.current;
        s.drvDir = drvState.dir;
        s.drvDeadTimer = drvState.deadTimer;
        s.pwmDuty = drvInfo.pwmDuty;
        s.pwmCount = drvInfo.pwmCount;
        s.voltage = drvInfo.voltage;
        s.currentSaturated = drvInfo.currentSaturated;
        s.voltageSaturated = drvInfo.voltageSaturated;
        s.speedSaturated = drvInfo.speedSaturated;
    else
        tauWheel = tauRef;
        s.pwmDuty = abs(tauRef) / p.motor.Tmax;
        s.pwmCount = round(s.pwmDuty * 255);
        s.voltage = 0;
        s.currentSaturated = false;
        s.voltageSaturated = false;
        s.speedSaturated = false;
    end

    oldPhiDot = s.phiDot;
    xm = [s.theta; s.thetaDot; s.phiDot];
    f = @(xx) mechanicalPlant(xx, tauWheel, tauDist, p);
    k1 = f(xm);
    k2 = f(xm + 0.5 * dt * k1);
    k3 = f(xm + 0.5 * dt * k2);
    k4 = f(xm + dt * k3);
    xn = xm + (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);

    s.theta = xn(1);
    s.thetaDot = xn(2);
    s.phiDot = xn(3);
    s.phi = s.phi + 0.5 * (oldPhiDot + s.phiDot) * dt;

    if p.mechanics.useEndStops && abs(s.theta) >= p.mechanics.endStopAngle
        s.theta = sign(s.theta) * p.mechanics.endStopAngle;
        if s.theta * s.thetaDot > 0
            s.thetaDot = -p.mechanics.endStopRestitution * s.thetaDot;
            if abs(s.thetaDot) < 0.05, s.thetaDot = 0; end
        end
        s.thetaDDot = 0;
    else
        dxNow = f([s.theta; s.thetaDot; s.phiDot]);
        s.thetaDDot = dxNow(2);
    end
    s.lastWheelTorque = tauWheel;
end
s.t = s.t + dtM;

out = struct( ...
    't', s.t, 'theta', s.theta, 'thetaDot', s.thetaDot, 'phi', s.phi, 'phiDot', s.phiDot, ...
    'torqueRef', s.lastTorqueRef, 'torqueActual', s.lastWheelTorque, ...
    'current', s.drvCurrent, 'voltage', s.voltage, 'pwmDuty', s.pwmDuty, ...
    'estTheta', s.estTheta, 'estThetaError', estInfo.estThetaError);
end
