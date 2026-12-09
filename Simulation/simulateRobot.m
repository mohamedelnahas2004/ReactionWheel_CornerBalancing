function result = simulateRobot(p, mode, opts)
% SIMULATEROBOT Run closed-loop or open-loop simulation and compute performance metrics.
% mode: 'PID', 'Fuzzy', 'LQR', 'OpenLoop', or 'Manual'

if nargin < 1 || isempty(p), p = dia42Parameters(); end
if nargin < 2 || isempty(mode), mode = 'LQR'; end
if nargin < 3, opts = struct(); end

cfg.mode = mode;
cfg.useDriver = getOpt(opts, 'useDriver', true);
cfg.manualTorque = getOpt(opts, 'manualTorque', 0.0);
cfg.Tstop = getOpt(opts, 'Tstop', p.sim.Tstop);
cfg.disturbanceEnabled = getOpt(opts, 'disturbanceEnabled', false);
cfg.disturbanceMagnitude = getOpt(opts, 'disturbanceMagnitude', 0.030);
cfg.disturbanceStart = getOpt(opts, 'disturbanceStart', 1.5);
cfg.disturbanceDuration = getOpt(opts, 'disturbanceDuration', 0.12);
cfg.fis = getOpt(opts, 'fis', []);

if isempty(cfg.fis) && contains(lower(cfg.mode), 'fuzzy')
    if exist(p.fuzzy.fisFile, 'file') == 2
        cfg.fis = readfis(p.fuzzy.fisFile);
    else
        cfg.fis = createFuzzyFIS(p.fuzzy.fisFile);
    end
end

if p.sensors.noiseEnabled
    rng(p.sensors.randomSeed);
end

N = ceil(cfg.Tstop / p.sim.Ts) + 1;
fields = {'t', 'theta', 'thetaDot', 'phi', 'phiDot', 'torqueRef', 'torqueActual', ...
          'current', 'voltage', 'pwmDuty', 'estTheta', 'estThetaError'};
for k = 1:numel(fields)
    log.(fields{k}) = zeros(N, 1);
end

s = struct( ...
    't', 0, 'theta', p.initial.theta, 'thetaDot', p.initial.thetaDot, 'thetaDDot', 0, ...
    'phi', p.initial.phi, 'phiDot', p.initial.phiDot, 'pidIntegral', 0, ...
    'estTheta', p.initial.theta, 'estThetaDot', p.initial.thetaDot, 'estPhiDot', p.initial.phiDot, ...
    'drvCurrent', 0, 'drvDir', 0, 'drvDeadTimer', 0, ...
    'pwmDuty', 0, 'pwmCount', 0, 'voltage', 0, ...
    'lastTorqueRef', 0, 'lastWheelTorque', 0, ...
    'currentSaturated', false, 'voltageSaturated', false, 'speedSaturated', false);

log.theta(1) = s.theta; log.thetaDot(1) = s.thetaDot;
log.phi(1) = s.phi; log.phiDot(1) = s.phiDot; log.estTheta(1) = s.estTheta;

n = 1;
for k = 2:N
    if s.t >= cfg.Tstop, break; end
    [s, o] = simulateStep(s, p, cfg);
    for f = 1:numel(fields)
        log.(fields{f})(k) = o.(fields{f});
    end
    n = k;
end
for f = 1:numel(fields)
    log.(fields{f}) = log.(fields{f})(1:n);
end

result.log = log;
result.parameters = p;
result.mode = cfg.mode;
result.metrics = computeMetrics(log, p);
end

function v = getOpt(s, field, defaultVal)
if isfield(s, field) && ~isempty(s.(field)), v = s.(field); else, v = defaultVal; end
end

function m = computeMetrics(log, p)
t = log.t(:);
e = log.theta(:);
rpmScale = 60 / (2 * pi);

m.SettlingTime = NaN;
lastOut = find(abs(e) > p.limits.settlingBand, 1, 'last');
if isempty(lastOut)
    m.SettlingTime = 0;
elseif lastOut < numel(t)
    m.SettlingTime = t(lastOut + 1);
end

m.Overshoot = NaN;
if abs(e(1)) > 1e-6
    opp = max(abs(e(e .* e(1) < 0)));
    if isempty(opp), opp = 0; end
    m.Overshoot = 100 * opp / abs(e(1));
end

m.RMSBodyError_deg = rad2deg(sqrt(mean(e.^2)));
m.MaximumBodyAngle_deg = rad2deg(max(abs(e)));
m.SteadyStateError_deg = rad2deg(mean(abs(e(max(1, round(0.9 * numel(e))):end))));
m.MaxWheelRPM = max(abs(log.phiDot)) * rpmScale;
m.MaxTorque_mNm = max(abs(log.torqueActual)) * 1000;
m.MaxCurrent_A = max(abs(log.current));
m.ControlEffort = trapz(t, log.torqueActual(:).^2);
end
