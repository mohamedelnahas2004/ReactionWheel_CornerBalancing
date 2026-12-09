function p = dia42Parameters(Iw)
% DIA42PARAMETERS Physical, motor, sensor, and controller parameters for your real rig:
% - Frame: 120 x 120 mm hollow square (60 g) pivoting on fixed corner bearing
% - End-stops: V-shaped mechanical stop rails at +/- 32 deg
% - Wheel: 105 mm diameter 3-spoke wheel (160 g), Iw in [2.0e-4, 3.5e-4] kg m^2
% - Motor: MinebeaMitsumi DIA42B10W21A (150 g, 24 V offboard supply, 8-pin built-in driver)
% - Onboard IMU + wires: HW-290 (MPU-6050) + tether (~15 g). Arduino Uno/panel are offboard.

if nargin < 1 || isempty(Iw)
    Iw = 2.75e-4; % kg m^2, midpoint of [2.0e-4, 3.5e-4]
end

% Geometry & Mass Breakdown (M = 0.385 kg moving assembly)
s = 0.120;
l = s / sqrt(2);
mFrame = 0.060;
mWheel = 0.160;
mMotor = 0.150;
mOnboardIMUAndWires = 0.015;
M = mFrame + mWheel + mMotor + mOnboardIMUAndWires;

Irotor = 1.3e-6; % DIA42 low-inertia rotor (13 g cm^2)
Jw = Iw + Irotor;
Jframe = 0.25 * mFrame * s^2 + mFrame * l^2;
JwheelLocked = Jw + mWheel * l^2;
Jmotor = 0.5 * mMotor * (0.021^2) + mMotor * l^2;
Jelec = 0.05e-4 + mOnboardIMUAndWires * l^2;
J0 = Jframe + JwheelLocked + Jmotor + Jelec;

p.geometry.sideLength = s;
p.geometry.wheelDiameter = 0.105;

p.mechanics.M = M;
p.mechanics.l = l;
p.mechanics.J0 = J0;
p.mechanics.Jw = Jw;
p.mechanics.Iw = Iw;
p.mechanics.g = 9.81;
p.mechanics.bTheta = 0.0010;
p.mechanics.bWheel = 1.5e-5;
p.mechanics.useEndStops = true;
p.mechanics.endStopAngle = deg2rad(32.0);
p.mechanics.endStopRestitution = 0.15;

% MinebeaMitsumi DIA42B10W21A built-in driver BLDC
p.motor.Vdc = 24.0;
p.motor.Vdrop = 0.8;
p.motor.Req = 5.2;
p.motor.Leq = 0.0020;
p.motor.Ke = 0.0568;
p.motor.Kt = 0.042;
p.motor.Imax = 2.5;
p.motor.Iocp = 3.0;
p.motor.Tmax = 0.100;
p.motor.omegaMax = 3900 * 2 * pi / 60; % ~408.4 rad/s (3900 RPM no-load)
p.motor.pwmBits = 8;
p.motor.minDuty = 0.10;
p.motor.deadbandCompensated = true;
p.motor.residualDeadzone = 0.015;
p.motor.dirSwitchDeadTime = 0.0015;
p.motor.tauCoulomb = 0.0012;
p.motor.brakeOnOverTilt = true;

% Arduino Uno 200 Hz loop & initial conditions
p.sim.Ts = 0.005;               % 200 Hz Arduino loop
p.sim.nSub = 10;                % 10 electrical/RK4 sub-steps per loop (0.5 ms)
p.sim.Tstop = 5.0;
p.initial.theta = deg2rad(6.0);
p.initial.thetaDot = 0.0;
p.initial.phi = 0.0;
p.initial.phiDot = 0.0;

% HW-290 (MPU-6050) + Complementary Filter + DIA42 FG/Encoder
p.sensors.useHW290 = true;
p.sensors.noiseEnabled = true;
p.sensors.rImu = l;
p.sensors.accelNoiseStd = 0.08;
p.sensors.gyroNoiseStd = 0.008;
p.sensors.gyroBias = 0.003;
p.sensors.compFilterAlpha = 0.98;
p.sensors.encoderSpeedQuantum = 0.5;
p.sensors.encoderNoiseStd = 0.3;
p.sensors.encoderFilterAlpha = 0.7;
p.sensors.randomSeed = 7;

% Tuned PID controller (+ wheel-speed desaturation Kw)
p.pid.Kp = 1.40;
p.pid.Ki = 0.25;
p.pid.Kd = 0.145;
p.pid.Kaw = 2.0;
p.pid.Kw = 0.0020;

% Tuned Native MATLAB Fuzzy Logic Toolbox controller (5x5 / 25-rule DIA42_Fuzzy_PD.fis)
p.fuzzy.Se = 14.0;
p.fuzzy.Sd = 1.0;
p.fuzzy.Stau = 0.200;
p.fuzzy.Kw = 0.0020;
p.fuzzy.fisFile = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'Controllers', 'DIA42_Fuzzy_PD.fis');

% Tuned LQR controller (Control System Toolbox lqr(A,B,Q,R) + verified CARE fallback)
p.lqr.Q = diag([180, 1.8, 0.0005]);
p.lqr.R = 120;
p.lqr.K = [];
p.lqr.K_fallback = [-1.908321, -0.188022, -0.002056];

% Reporting limits
p.limits.settlingBand = deg2rad(2.0);
p.limits.maxSafeBodyAngle = deg2rad(32.0);
p.limits.wheelSpeedWarningFraction = 0.95;

assert(p.mechanics.J0 > p.mechanics.Jw && p.mechanics.Jw > 0, 'Require J0 > Jw > 0.');
assert(p.motor.Tmax > 0 && p.motor.Req > 0 && p.motor.Kt > 0, 'Motor constants must be positive.');
end
