function [drvState, tauMotor, info] = dia42MotorDriver(tauRef, phiDotTrue, phiDotMeas, p, drvState, dt, brakeEngaged)
% DIA42MOTORDRIVER MinebeaMitsumi DIA42B10W21A 24 V built-in driver BLDC model.
% Models: back-EMF compensated voltage command, 8-bit Arduino PWM (0..255),
% CW/CCW reversal blanking dead-time, 10% min-duty deadband, active BRAKE
% pin shutoff, exact exponential RL current update, and 3 A OCP clamp.

if nargin < 7 || isempty(brakeEngaged), brakeEngaged = false; end
if nargin < 6 || isempty(dt), dt = p.sim.Ts / p.sim.nSub; end
if nargin < 5 || isempty(drvState)
    drvState = struct('current', 0, 'dir', 0, 'deadTimer', 0);
end

m = p.motor;
tauCmd = max(-m.Tmax, min(m.Tmax, tauRef));
vMax = max(m.Vdc - m.Vdrop, eps);

vDes = (m.Req / m.Kt) * tauCmd + m.Ke * phiDotMeas;
vSat = abs(vDes) > vMax;
vDes = max(-vMax, min(vMax, vDes));

if vDes > 1e-6
    newDir = 1;
elseif vDes < -1e-6
    newDir = -1;
else
    newDir = 0;
end

levels = (2^m.pwmBits) - 1;
pwmCount = round((abs(vDes) / vMax) * levels);
dutyQ = pwmCount / levels;

if m.deadbandCompensated
    minCut = m.residualDeadzone;
else
    minCut = m.minDuty;
end

if dutyQ <= minCut
    dutyEff = 0.0;
    newDir = 0;
else
    dutyEff = dutyQ;
end

if newDir ~= 0 && drvState.dir ~= 0 && newDir ~= drvState.dir
    drvState.deadTimer = m.dirSwitchDeadTime;
end
if newDir ~= 0
    drvState.dir = newDir;
end

if brakeEngaged
    vEff = 0.0; dutyEff = 0.0; pwmCount = 0;
elseif drvState.deadTimer > 0
    vEff = 0.0;
    drvState.deadTimer = max(0, drvState.deadTimer - dt);
else
    vEff = drvState.dir * dutyEff * vMax;
end

speedLimited = false;
if abs(phiDotTrue) >= m.omegaMax * p.limits.wheelSpeedWarningFraction && (vEff * phiDotTrue > 0)
    vEff = 0.0;
    speedLimited = true;
end

% Exact exponential step for armature RL circuit: L*di/dt = vEff - Req*i - Ke*phiDot
iSteady = (vEff - m.Ke * phiDotTrue) / m.Req;
iNext = iSteady + (drvState.current - iSteady) * exp(-(m.Req / m.Leq) * dt);

currentSat = abs(iNext) > m.Imax;
if abs(iNext) > m.Iocp
    iNext = sign(iNext) * m.Iocp;
    currentSat = true;
end
drvState.current = iNext;

tauMotor = m.Kt * iNext - m.tauCoulomb * tanh(phiDotTrue / 2.0);
if brakeEngaged && abs(phiDotTrue) < 1e-3
    tauMotor = 0;
end

info = struct('pwmDuty', dutyEff, 'pwmCount', pwmCount, 'voltage', vEff, ...
    'current', iNext, 'currentSaturated', currentSat, ...
    'voltageSaturated', vSat, 'speedSaturated', speedLimited);
end
