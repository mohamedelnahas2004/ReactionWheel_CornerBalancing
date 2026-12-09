function [meas, estState, info] = hw290Estimator(thetaTrue, thetaDotTrue, thetaDDotTrue, phiDotTrue, p, estState, dt)
% HW290ESTIMATOR 200 Hz Arduino Uno + HW-290 (MPU-6050) complementary filter + FG/encoder speed.
% Returns meas = [thetaHat; thetaDotHat; phiDotHat].

if nargin < 7 || isempty(dt), dt = p.sim.Ts; end
if nargin < 6 || isempty(estState)
    estState = struct('estTheta', thetaTrue, 'estThetaDot', thetaDotTrue, 'estPhiDot', phiDotTrue);
end

s = p.sensors;
if ~s.useHW290
    meas = [thetaTrue; thetaDotTrue; phiDotTrue];
    info = struct('estThetaError', 0);
    return;
end

if s.noiseEnabled
    nAx = s.accelNoiseStd * randn();
    nAy = s.accelNoiseStd * randn();
    nGyro = s.gyroNoiseStd * randn();
    nEnc = s.encoderNoiseStd * randn();
    bias = s.gyroBias;
else
    nAx = 0; nAy = 0; nGyro = 0; nEnc = 0; bias = 0;
end

ax = p.mechanics.g * sin(thetaTrue) + s.rImu * thetaDDotTrue + nAx;
ay = p.mechanics.g * cos(thetaTrue) - s.rImu * (thetaDotTrue^2) + nAy;
thetaAcc = atan2(ax, ay);
thetaDotGyro = thetaDotTrue + bias + nGyro;

estTheta = s.compFilterAlpha * (estState.estTheta + thetaDotGyro * dt) + (1 - s.compFilterAlpha) * thetaAcc;
estThetaDot = thetaDotGyro;

rawPhiDot = phiDotTrue + nEnc;
if s.encoderSpeedQuantum > 0
    rawPhiDot = round(rawPhiDot / s.encoderSpeedQuantum) * s.encoderSpeedQuantum;
end
estPhiDot = s.encoderFilterAlpha * rawPhiDot + (1 - s.encoderFilterAlpha) * estState.estPhiDot;

estState.estTheta = estTheta;
estState.estThetaDot = estThetaDot;
estState.estPhiDot = estPhiDot;

meas = [estTheta; estThetaDot; estPhiDot];
info = struct('estThetaError', estTheta - thetaTrue);
end
