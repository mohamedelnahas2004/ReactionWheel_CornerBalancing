function app = buildDashboard(p)
% BUILDDASHBOARD Interactive 2D test-stand simulator matching your real DIA42 rig.
% Features PID, Native Fuzzy Logic Toolbox (evalfis), and LQR control,
% plus direct buttons to launch Fuzzy Logic Designer or run 3-way comparisons.

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(rootDir));

if nargin < 1 || isempty(p), p = dia42Parameters(); end
if exist(p.fuzzy.fisFile, 'file') == 2
    fis = readfis(p.fuzzy.fisFile);
else
    fis = createFuzzyFIS(p.fuzzy.fisFile);
end

cfg = struct('mode', 'Fuzzy', 'useDriver', true, 'manualTorque', 0, 'Tstop', p.sim.Tstop, ...
    'disturbanceEnabled', false, 'disturbanceMagnitude', 0.030, ...
    'disturbanceStart', 1.5, 'disturbanceDuration', 0.12, 'fis', fis);

fig = uifigure('Name', 'DIA42 Reaction Wheel Corner Balancer', 'Position', [70 60 1380 860]);
fig.CloseRequestFcn = @onClose;
timerObj = [];

rootGrid = uigridlayout(fig, [3 2]);
rootGrid.RowHeight = {42, 310, '1x'};
rootGrid.ColumnWidth = {'1.15x', '1x'};

% Top toolbar
topBar = uigridlayout(rootGrid, [1 9]);
topBar.Layout.Row = 1; topBar.Layout.Column = [1 2];
topBar.ColumnWidth = repmat({'1x'}, 1, 9); topBar.Padding = [2 2 2 2];
uibutton(topBar, 'Text', 'Start', 'ButtonPushedFcn', @onStart);
uibutton(topBar, 'Text', 'Pause', 'ButtonPushedFcn', @onPause);
uibutton(topBar, 'Text', 'Resume', 'ButtonPushedFcn', @onResume);
uibutton(topBar, 'Text', 'Reset', 'ButtonPushedFcn', @onReset);
uibutton(topBar, 'Text', 'Compare All 3', 'ButtonPushedFcn', @onCompare);
uibutton(topBar, 'Text', 'Fuzzy Designer', 'ButtonPushedFcn', @onOpenFuzzy);
uibutton(topBar, 'Text', 'Reload .fis', 'ButtonPushedFcn', @onReloadFIS);
uibutton(topBar, 'Text', 'Build Simulink', 'ButtonPushedFcn', @onBuildSimulink);
uibutton(topBar, 'Text', 'Export PNGs', 'ButtonPushedFcn', @(~,~)compareControllers(true));

% Left middle: 2D physical rig animation
animPanel = uipanel(rootGrid, 'Title', 'Physical Test Stand (120mm Square, V-Stops, 105mm 3-Spoke Wheel)');
animPanel.Layout.Row = 2; animPanel.Layout.Column = 1;
axRobot = uiaxes(uigridlayout(animPanel, [1 1]));
robot = initRobotAxes(axRobot, p);

% Right middle: Parameters & controller panel (mirrors physical P/I/D knobs + Fuzzy scales)
ctrlPanel = uipanel(rootGrid, 'Title', 'Hardware & Controller Tuning');
ctrlPanel.Layout.Row = 2; ctrlPanel.Layout.Column = 2;
sg = uigridlayout(ctrlPanel, [9 4]);
sg.ColumnWidth = {135, '1x', 135, '1x'};
sg.RowHeight = repmat({27}, 1, 9); sg.Padding = [8 6 8 6];

addLbl(sg, 1, 1, 'Controller');
F.mode = uidropdown(sg, 'Items', {'PID', 'Fuzzy', 'LQR', 'OpenLoop'}, 'Value', cfg.mode);
F.mode.Layout.Row = 1; F.mode.Layout.Column = 2;
F.useDriver = uicheckbox(sg, 'Text', 'DIA42 Driver + HW-290', 'Value', true);
F.useDriver.Layout.Row = 1; F.useDriver.Layout.Column = [3 4];

F.theta0 = addNum(sg, 2, 1, 2, 'Init Angle (deg)', rad2deg(p.initial.theta));
F.Iw = addNum(sg, 2, 3, 4, 'Wheel Iw (kg m^2)', p.mechanics.Iw);
F.Kp = addNum(sg, 3, 1, 2, 'PID Kp', p.pid.Kp);
F.Ki = addNum(sg, 3, 3, 4, 'PID Ki', p.pid.Ki);
F.Kd = addNum(sg, 4, 1, 2, 'PID Kd', p.pid.Kd);
F.Kw = addNum(sg, 4, 3, 4, 'Wheel Kw', p.pid.Kw);
F.Se = addNum(sg, 5, 1, 2, 'Fuzzy Se', p.fuzzy.Se);
F.Sd = addNum(sg, 5, 3, 4, 'Fuzzy Sd', p.fuzzy.Sd);
F.Stau = addNum(sg, 6, 1, 2, 'Fuzzy Stau (Nm)', p.fuzzy.Stau);
F.Tstop = addNum(sg, 6, 3, 4, 'Duration (s)', p.sim.Tstop);
F.distEnable = uicheckbox(sg, 'Text', 'Push Disturbance', 'Value', false);
F.distEnable.Layout.Row = 7; F.distEnable.Layout.Column = [1 2];
F.distMag = addNum(sg, 7, 3, 4, 'Push (N m)', 0.030);
F.noise = uicheckbox(sg, 'Text', 'IMU/Encoder Noise', 'Value', true);
F.noise.Layout.Row = 8; F.noise.Layout.Column = [1 2];
F.speed = addNum(sg, 8, 3, 4, 'Playback Speed', 1.0);
F.speed.Limits = [0.25 4];
lblTelemetry = uilabel(sg, 'Text', 'Ready. Click Start or Compare All 3.', 'FontSize', 11);
lblTelemetry.Layout.Row = 9; lblTelemetry.Layout.Column = [1 4];

% Bottom: 2x2 live telemetry plots
pg = uigridlayout(rootGrid, [2 2]);
pg.Layout.Row = 3; pg.Layout.Column = [1 2];
axAng = uiaxes(pg); title(axAng, 'Body Angle (deg)'); xlabel(axAng, 'Time (s)'); ylabel(axAng, 'deg'); grid(axAng, 'on');
axRPM = uiaxes(pg); title(axRPM, 'Wheel Speed (RPM)'); xlabel(axRPM, 'Time (s)'); ylabel(axRPM, 'RPM'); grid(axRPM, 'on');
axTau = uiaxes(pg); title(axTau, 'Motor Torque (mN m)'); xlabel(axTau, 'Time (s)'); ylabel(axTau, 'mN m'); grid(axTau, 'on');
axPWM = uiaxes(pg); title(axPWM, 'Arduino PWM (%) & Current (A)'); xlabel(axPWM, 'Time (s)'); grid(axPWM, 'on');

L.ang = plot(axAng, nan, nan, 'LineWidth', 1.5);
L.rpm = plot(axRPM, nan, nan, 'LineWidth', 1.4);
L.tau = plot(axTau, nan, nan, 'LineWidth', 1.4);
hold(axPWM, 'on'); L.pwm = plot(axPWM, nan, nan, 'LineWidth', 1.3); L.cur = plot(axPWM, nan, nan, 'LineWidth', 1.3);
legend(axPWM, {'PWM % / 10', 'Current (A)'}, 'Location', 'best'); hold(axPWM, 'off');

simState = initState(p);
hist = emptyHist();
timerObj = timer('ExecutionMode', 'fixedRate', 'Period', 0.02, 'BusyMode', 'drop', 'TimerFcn', @onTick);
updateRig(robot, simState, p);
app = struct('Figure', fig, 'Timer', timerObj, 'Parameters', p);

    function applyInputs()
        p = dia42Parameters(F.Iw.Value);
        p.initial.theta = deg2rad(F.theta0.Value);
        p.pid.Kp = F.Kp.Value; p.pid.Ki = F.Ki.Value; p.pid.Kd = F.Kd.Value; p.pid.Kw = F.Kw.Value;
        p.fuzzy.Se = F.Se.Value; p.fuzzy.Sd = F.Sd.Value; p.fuzzy.Stau = F.Stau.Value; p.fuzzy.Kw = F.Kw.Value;
        p.sim.Tstop = F.Tstop.Value;
        p.sensors.noiseEnabled = F.noise.Value;
        p.sensors.useHW290 = F.useDriver.Value;
        cfg.mode = F.mode.Value; cfg.useDriver = F.useDriver.Value; cfg.Tstop = F.Tstop.Value;
        cfg.disturbanceEnabled = F.distEnable.Value; cfg.disturbanceMagnitude = F.distMag.Value;
    end

    function onStart(~,~)
        try
            applyInputs();
            if strcmp(timerObj.Running, 'on'), stop(timerObj); end
            if p.sensors.noiseEnabled, rng(p.sensors.randomSeed); end
            simState = initState(p); hist = emptyHist();
            hist = appendHist(hist, simState);
            robot = initRobotAxes(axRobot, p);
            updateUI(); start(timerObj);
        catch ME
            uialert(fig, ME.message, 'Start error');
        end
    end
    function onPause(~,~), if strcmp(timerObj.Running, 'on'), stop(timerObj); end; end
    function onResume(~,~), if strcmp(timerObj.Running, 'off') && simState.t < cfg.Tstop, start(timerObj); end; end
    function onReset(~,~)
        if strcmp(timerObj.Running, 'on'), stop(timerObj); end
        applyInputs(); simState = initState(p); hist = emptyHist();
        robot = initRobotAxes(axRobot, p); updateUI();
    end
    function onTick(~,~)
        nSteps = max(1, round(4 * F.speed.Value));
        for ii = 1:nSteps
            if simState.t >= cfg.Tstop, break; end
            [simState, o] = simulateStep(simState, p, cfg);
            hist = appendHist(hist, o);
        end
        updateUI();
        if simState.t >= cfg.Tstop, stop(timerObj); end
    end
    function updateUI()
        set(L.ang, 'XData', hist.t, 'YData', rad2deg(hist.theta));
        set(L.rpm, 'XData', hist.t, 'YData', hist.phiDot * 60 / (2 * pi));
        set(L.tau, 'XData', hist.t, 'YData', 1000 * hist.torqueActual);
        set(L.pwm, 'XData', hist.t, 'YData', 10 * hist.pwmDuty);
        set(L.cur, 'XData', hist.t, 'YData', hist.current);
        updateRig(robot, simState, p);
        lblTelemetry.Text = sprintf('t=%.2fs | theta=%.2f deg | wheel=%.0f RPM | tau=%.1f mN m | I=%.2f A | PWM=%d/255', ...
            simState.t, rad2deg(simState.theta), simState.phiDot * 60 / (2 * pi), ...
            1000 * simState.lastWheelTorque, simState.drvCurrent, simState.pwmCount);
        drawnow limitrate;
    end
    function onCompare(~,~), applyInputs(); compareControllers(false); end
    function onOpenFuzzy(~,~), openFuzzyDesigner(); end
    function onReloadFIS(~,~)
        cfg.fis = readfis(p.fuzzy.fisFile);
        lblTelemetry.Text = ['Reloaded native FIS: ' p.fuzzy.fisFile];
    end
    function onBuildSimulink(~,~)
        try
            applyInputs();
            buildSimulinkModel(p, cfg.mode);
        catch ME
            uialert(fig, ME.message, 'Simulink build error');
        end
    end
    function onClose(~,~)
        try, if strcmp(timerObj.Running, 'on'), stop(timerObj); end; delete(timerObj); catch, end
        delete(fig);
    end
end

function s = initState(p)
s = struct('t', 0, 'theta', p.initial.theta, 'thetaDot', p.initial.thetaDot, 'thetaDDot', 0, ...
    'phi', p.initial.phi, 'phiDot', p.initial.phiDot, 'pidIntegral', 0, ...
    'estTheta', p.initial.theta, 'estThetaDot', p.initial.thetaDot, 'estPhiDot', p.initial.phiDot, ...
    'drvCurrent', 0, 'drvDir', 0, 'drvDeadTimer', 0, 'pwmDuty', 0, 'pwmCount', 0, ...
    'voltage', 0, 'lastTorqueRef', 0, 'lastWheelTorque', 0, ...
    'currentSaturated', false, 'voltageSaturated', false, 'speedSaturated', false);
end
function h = emptyHist()
h = struct('t', [], 'theta', [], 'phiDot', [], 'torqueActual', [], 'pwmDuty', [], 'current', []);
end
function h = appendHist(h, o)
h.t(end+1,1) = o.t; h.theta(end+1,1) = o.theta; h.phiDot(end+1,1) = o.phiDot;
if isfield(o, 'torqueActual')
    h.torqueActual(end+1,1) = o.torqueActual; h.pwmDuty(end+1,1) = o.pwmDuty; h.current(end+1,1) = o.current;
else
    h.torqueActual(end+1,1) = o.lastWheelTorque; h.pwmDuty(end+1,1) = o.pwmDuty; h.current(end+1,1) = o.drvCurrent;
end
end
function addLbl(g, r, c, txt), h = uilabel(g, 'Text', txt); h.Layout.Row = r; h.Layout.Column = c; end
function h = addNum(g, r, cLbl, cVal, txt, val)
addLbl(g, r, cLbl, txt);
h = uieditfield(g, 'numeric', 'Value', val); h.Layout.Row = r; h.Layout.Column = cVal;
end

function h = initRobotAxes(ax, p)
cla(ax); hold(ax, 'on');
s = p.geometry.sideLength;
plot(ax, [-1.45*s 1.45*s], [0 0], 'Color', [0.76 0.65 0.48], 'LineWidth', 4.0);
plot(ax, [0 0], [-0.15*s 1.70*s], 'k--', 'LineWidth', 0.9);
stopAng = p.mechanics.endStopAngle; railLen = 0.95 * s; railSlope = max(0.05, pi/4 - stopAng);
rx = railLen * cos(railSlope); ry = railLen * sin(railSlope);
plot(ax, [0 rx], [0 ry], 'Color', [0.12 0.12 0.12], 'LineWidth', 3.2);
plot(ax, [0 -rx], [0 ry], 'Color', [0.12 0.12 0.12], 'LineWidth', 3.2);
v = [0 0; s/sqrt(2) s/sqrt(2); 0 sqrt(2)*s; -s/sqrt(2) s/sqrt(2)];
h.body = patch(ax, v(:,1), v(:,2), [0.16 0.18 0.21], 'FaceAlpha', 0.82, 'EdgeColor', [0.05 0.05 0.05], 'LineWidth', 2.0);
inset = 0.14 * s;
vIn = [0 inset*sqrt(2); (s-2*inset)/sqrt(2) s/sqrt(2); 0 sqrt(2)*s-inset*sqrt(2); -(s-2*inset)/sqrt(2) s/sqrt(2)];
h.cutout = patch(ax, vIn(:,1), vIn(:,2), [0.97 0.97 0.98], 'FaceAlpha', 0.88, 'EdgeColor', [0.3 0.3 0.3], 'LineWidth', 1.0);
r = 0.5 * p.geometry.wheelDiameter; ang = linspace(0, 2*pi, 80); c = [0 sqrt(2)*s/2];
h.wheel = line(ax, c(1)+r*cos(ang), c(2)+r*sin(ang), 'Color', [0.12 0.14 0.18], 'LineWidth', 4.5);
h.spoke1 = line(ax, [c(1) c(1)], [c(2) c(2)+r], 'Color', [0.85 0.15 0.15], 'LineWidth', 2.4);
h.spoke2 = line(ax, [c(1) c(1)+r*sin(2*pi/3)], [c(2) c(2)+r*cos(2*pi/3)], 'Color', [0.20 0.22 0.26], 'LineWidth', 2.2);
h.spoke3 = line(ax, [c(1) c(1)+r*sin(4*pi/3)], [c(2) c(2)+r*cos(4*pi/3)], 'Color', [0.20 0.22 0.26], 'LineWidth', 2.2);
plot(ax, 0, 0, 'ko', 'MarkerFaceColor', [0.75 0.78 0.82], 'MarkerSize', 8);
h.motor = plot(ax, c(1), c(2), 'ko', 'MarkerFaceColor', [0.35 0.38 0.42], 'MarkerSize', 10);
h.angleTxt = text(ax, 0.55*s, 0.12*s, 'theta = 0 deg', 'FontSize', 10);
axis(ax, 'equal'); xlim(ax, [-1.45*s 1.45*s]); ylim(ax, [-0.20*s 1.75*s]); grid(ax, 'on');
hold(ax, 'off');
end

function updateRig(h, s, p)
side = p.geometry.sideLength;
R = [cos(s.theta) sin(s.theta); -sin(s.theta) cos(s.theta)];
v = [0 0; side/sqrt(2) side/sqrt(2); 0 sqrt(2)*side; -side/sqrt(2) side/sqrt(2)];
vg = (R * v')'; set(h.body, 'XData', vg(:,1), 'YData', vg(:,2));
inset = 0.14 * side;
vIn = [0 inset*sqrt(2); (side-2*inset)/sqrt(2) side/sqrt(2); 0 sqrt(2)*side-inset*sqrt(2); -(side-2*inset)/sqrt(2) side/sqrt(2)];
vInG = (R * vIn')'; set(h.cutout, 'XData', vInG(:,1), 'YData', vInG(:,2));
c = (R * [0; sqrt(2)*side/2])';
r = 0.5 * p.geometry.wheelDiameter; a = linspace(0, 2*pi, 80);
set(h.wheel, 'XData', c(1)+r*cos(a), 'YData', c(2)+r*sin(a));
aw = s.theta + s.phi;
p1 = c + r*[sin(aw) cos(aw)]; p2 = c + r*[sin(aw+2*pi/3) cos(aw+2*pi/3)]; p3 = c + r*[sin(aw+4*pi/3) cos(aw+4*pi/3)];
set(h.spoke1, 'XData', [c(1) p1(1)], 'YData', [c(2) p1(2)]);
set(h.spoke2, 'XData', [c(1) p2(1)], 'YData', [c(2) p2(2)]);
set(h.spoke3, 'XData', [c(1) p3(1)], 'YData', [c(2) p3(2)]);
set(h.motor, 'XData', c(1), 'YData', c(2));
set(h.angleTxt, 'String', sprintf('theta = %.2f deg', rad2deg(s.theta)));
end
