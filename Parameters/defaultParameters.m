function p = defaultParameters()
% DEFAULTPARAMETERS Illustrative, editable simulation parameters.
% These are engineering starting values, NOT measured hardware data.
p.project.name = '1D Reaction-Wheel Corner Balancer';
p.project.parameterStatus = 'Illustrative simulation values; replace with identified hardware data.';

% Geometry and mechanics
p.geometry.sideLength = 0.20;             % m, square side length
p.mechanics.M = 3.00;                     % kg, total moving assembly mass
p.mechanics.l = 0.141421356;              % m, pivot to total COM (s/sqrt(2))
p.mechanics.J0 = 0.0800;                  % kg m^2, inertia about pivot with wheel locked
p.mechanics.Jw = 0.0100;                 % kg m^2, wheel+rotor spin-axis inertia
p.mechanics.g = 9.81;                     % m/s^2
p.mechanics.bTheta = 0.025;                % N m s/rad, pivot viscous damping
p.mechanics.bWheel = 0.00005;              % N m s/rad, relative bearing damping
p.mechanics.useFriction = true;

% PMSM, direct drive, surface PMSM illustrative values
p.motor.Rs = 0.35;                        % ohm, phase-equivalent dq resistance
p.motor.Ld = 0.00080;                     % H
p.motor.Lq = 0.00080;                     % H
p.motor.psiF = 0.025;                     % Wb
p.motor.polePairs = 7;                    % integer pole-pair count
p.motor.theta0 = 0.0;                     % rad, electrical alignment offset
p.motor.Vdc = 96.0;                       % V
p.motor.Vmax = p.motor.Vdc/sqrt(3);       % V, phase-neutral vector limit for SVPWM
p.motor.Imax = 8.0;                       % A, dq current-vector magnitude limit
p.motor.Tmax = 1.80;                      % N m, independent torque limit
p.motor.omegaMax = 300.0;                 % rad/s, rotor speed relative to stator
p.motor.currentLoopBandwidth = 500;       % Hz, PI design bandwidth
p.motor.switchingFrequency = 10000;       % Hz, only used in switching inverter mode
p.motor.inverterMode = 'averaged';        % 'averaged' (default) or 'switching'
p.motor.gearRatio = 1.0;                  % motor speed / wheel speed; direct drive
p.motor.gearEfficiency = 1.0;
p.motor.TsFOC = 1e-4;                     % s, electrical/current-loop sample time

% Supervisory control and simulation
p.sim.TsMechanical = 1e-3;                % s, body/control sample time
p.sim.Tstop = 8.0;                        % s
p.sim.solver = 'RK4 mechanical + discrete dq current integration';
p.initial.theta = deg2rad(6);              % rad
p.initial.thetaDot = 0.0;                 % rad/s
p.initial.phi = 0.0;                      % rad
p.initial.phiDot = 0.0;                   % rad/s
p.initial.id = 0.0;                       % A
p.initial.iq = 0.0;                       % A

% Mamdani Fuzzy PD scales and domain
p.fuzzy.Se = 3.0;                         % 1/rad
p.fuzzy.Sd = 2.0;                        % s/rad
p.fuzzy.Stau = 3.0;                       % N m
p.fuzzy.mfWidthScale = 1.0;              % relative MF support width, allowed 0.65..1.50
p.fuzzy.inputRange = [-1 1];
p.fuzzy.outputRange = [-1 1];
p.fuzzy.numSurfacePoints = 41;
p.fuzzy.numOutputPoints = 301;

% Conventional PID benchmark (torque command)
p.pid.Kp = 16.0;                          % N m/rad
p.pid.Ki = 1.0;                           % N m/(rad s)
p.pid.Kd = 2.2;                           % N m s/rad
p.pid.Kaw = 2.0;                          % anti-windup back-calculation gain

% Optional LQR benchmark
p.lqr.Q = diag([150 18 0.35]);
p.lqr.R = 1.0;
p.lqr.K = [];

% Disturbance and sensor settings
p.disturbance.magnitude = 0.0;            % N m, positive clockwise on body
p.disturbance.startTime = 2.0;            % s
p.disturbance.duration = 0.15;            % s
p.sensors.noiseEnabled = false;
p.sensors.angleNoiseStd = deg2rad(0.03);   % rad
p.sensors.rateNoiseStd = 0.01;            % rad/s
p.sensors.delay = 0.0;                    % s; zero-order measurement delay
p.sensors.randomSeed = 7;

% Limits / thresholds for reporting
p.limits.settlingBand = deg2rad(2.0);
p.limits.maxSafeBodyAngle = deg2rad(35);
p.limits.wheelSpeedWarningFraction = 0.95;
end
