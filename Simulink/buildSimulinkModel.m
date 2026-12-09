function modelFile = buildSimulinkModel(p, mode)
% BUILDSIMULINKMODEL Create Simulink/ReactionWheel_DIA42.slx with visual
% PID, Native MATLAB Fuzzy Logic Controller, and LQR branches wired to the
% DIA42B10W21A + HW-290 plant S-function.
%
% mode: 'PID' (1), 'Fuzzy' (2, default), or 'LQR' (3).

if nargin < 1 || isempty(p), p = dia42Parameters(); end
if nargin < 2 || isempty(mode), mode = 'Fuzzy'; end

if ~license('test', 'Simulink')
    error('Simulink license is unavailable.');
end

root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(root));

if exist(p.fuzzy.fisFile, 'file') == 2
    DIA42_FIS = readfis(p.fuzzy.fisFile);
else
    DIA42_FIS = createFuzzyFIS(p.fuzzy.fisFile);
end

[~, K_lqr] = lqrController([0; 0; 0], p);

switch lower(strrep(mode, ' ', ''))
    case {'pid', 'pidcontrol'}, modeIdx = 1;
    case {'fuzzy', 'fuzzypd', 'fuzzypdcontrol'}, modeIdx = 2;
    case {'lqr', 'lqrcontrol'}, modeIdx = 3;
    otherwise, modeIdx = 2;
end

RW_SIM_CFG = struct('mode', 'Manual', 'useDriver', true, 'manualTorque', 0, ...
    'Tstop', p.sim.Tstop, 'disturbanceEnabled', false, ...
    'disturbanceMagnitude', 0.030, 'disturbanceStart', 1.5, 'disturbanceDuration', 0.12, ...
    'fis', DIA42_FIS);

assignin('base', 'RW_PARAMS', p);
assignin('base', 'RW_SIM_CFG', RW_SIM_CFG);
assignin('base', 'DIA42_FIS', DIA42_FIS);
assignin('base', 'K_LQR', K_lqr);

model = 'ReactionWheel_DIA42';
if bdIsLoaded(model), close_system(model, 0); end
modelFile = fullfile(root, 'Simulink', [model '.slx']);
if exist(modelFile, 'file'), delete(modelFile); end

load_system('fuzblock');
new_system(model);
set_param(model, 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', num2str(p.sim.Ts, 16), 'StopTime', num2str(p.sim.Tstop, 16), ...
    'SaveTime', 'on', 'SaveOutput', 'on');

% --- Plant & Sensors Block ---
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/DIA42_Plant_And_Sensors'], 'FunctionName', 'rwSimulinkSFunction', ...
    'Position', [780 220 960 320]);

add_block('simulink/Signal Routing/Demux', [model '/Demux_States'], ...
    'Outputs', '3', 'Position', [1010 190 1020 270]);

add_block('simulink/Signal Routing/Demux', [model '/Demux_Telemetry'], ...
    'Outputs', '5', 'Position', [1010 310 1020 430]);

% --- Scopes & Workspace Logging ---
add_block('simulink/Sinks/Scope', [model '/Scope_Angle_deg'], 'Position', [1090 290 1140 320]);
add_block('simulink/Sinks/Scope', [model '/Scope_Wheel_RPM'], 'Position', [1090 330 1140 360]);
add_block('simulink/Sinks/Scope', [model '/Scope_Torque_mNm'], 'Position', [1090 370 1140 400]);
add_block('simulink/Sinks/Scope', [model '/Scope_Current_A'], 'Position', [1090 410 1140 440]);
add_block('simulink/Sinks/To Workspace', [model '/LogToWorkspace'], ...
    'VariableName', 'rw_simulink_out', 'SaveFormat', 'Structure With Time', ...
    'Position', [1090 460 1190 495]);

% --- Branch 1: PID Controller ---
add_block('simulink/Math Operations/Gain', [model '/Gain_Kp'], ...
    'Gain', num2str(p.pid.Kp, 16), 'Position', [260 60 330 90]);
add_block('simulink/Discrete/Discrete-Time Integrator', [model '/PID_Integrator'], ...
    'SampleTime', num2str(p.sim.Ts, 16), 'LimitOutput', 'on', ...
    'UpperSaturationLimit', '0.5', 'LowerSaturationLimit', '-0.5', ...
    'Position', [260 105 310 140]);
add_block('simulink/Math Operations/Gain', [model '/Gain_Ki'], ...
    'Gain', num2str(p.pid.Ki, 16), 'Position', [350 108 415 138]);
add_block('simulink/Math Operations/Gain', [model '/Gain_Kd'], ...
    'Gain', num2str(p.pid.Kd, 16), 'Position', [260 155 330 185]);
add_block('simulink/Math Operations/Gain', [model '/Gain_Kw_PID'], ...
    'Gain', num2str(p.pid.Kw, 16), 'Position', [260 200 330 230]);
add_block('simulink/Math Operations/Sum', [model '/Sum_PID'], ...
    'Inputs', '++++', 'Position', [460 95 490 195]);

% --- Branch 2: Native MATLAB Fuzzy Logic Toolbox Controller ---
add_block('simulink/Math Operations/Gain', [model '/Gain_Se'], ...
    'Gain', num2str(p.fuzzy.Se, 16), 'Position', [230 265 295 295]);
add_block('simulink/Discontinuities/Saturation', [model '/Sat_E'], ...
    'UpperLimit', '1', 'LowerLimit', '-1', 'Position', [320 265 360 295]);
add_block('simulink/Math Operations/Gain', [model '/Gain_Sd'], ...
    'Gain', num2str(p.fuzzy.Sd, 16), 'Position', [230 315 295 345]);
add_block('simulink/Discontinuities/Saturation', [model '/Sat_D'], ...
    'UpperLimit', '1', 'LowerLimit', '-1', 'Position', [320 315 360 345]);
add_block('simulink/Signal Routing/Mux', [model '/Mux_FuzzyIn'], ...
    'Inputs', '2', 'Position', [390 270 395 340]);
add_block(sprintf('fuzblock/Fuzzy Logic \nController'), [model '/Fuzzy_Logic_Controller'], ...
    'FIS', 'DIA42_FIS', 'Position', [425 275 510 335]);
add_block('simulink/Math Operations/Gain', [model '/Gain_Stau'], ...
    'Gain', num2str(p.fuzzy.Stau, 16), 'Position', [535 290 595 320]);
add_block('simulink/Math Operations/Gain', [model '/Gain_Kw_Fuzzy'], ...
    'Gain', num2str(p.fuzzy.Kw, 16), 'Position', [425 360 495 390]);
add_block('simulink/Math Operations/Sum', [model '/Sum_Fuzzy'], ...
    'Inputs', '++', 'Position', [620 295 645 360]);

% --- Branch 3: LQR Controller ---
add_block('simulink/Math Operations/Gain', [model '/Gain_LQR'], ...
    'Gain', '-K_LQR', 'Multiplication', 'Matrix(K*u)', 'Position', [460 430 560 470]);

% --- Controller Mode Switch & Torque Limit ---
add_block('simulink/Sources/Constant', [model '/Controller_Mode'], ...
    'Value', num2str(modeIdx), 'Position', [520 15 585 45]);
add_block('simulink/Signal Routing/Multiport Switch', [model '/Mode_Switch'], ...
    'Inputs', '3', 'DataPortOrder', 'One-based contiguous', ...
    'Position', [675 180 715 320]);
add_block('simulink/Discontinuities/Saturation', [model '/Torque_Saturation'], ...
    'UpperLimit', num2str(p.motor.Tmax, 16), 'LowerLimit', num2str(-p.motor.Tmax, 16), ...
    'Position', [735 255 765 285]);

% --- Wiring: Plant outputs -> Demuxes & Scopes ---
add_line(model, 'DIA42_Plant_And_Sensors/1', 'Demux_States/1', 'autorouting', 'on');
add_line(model, 'DIA42_Plant_And_Sensors/2', 'Demux_Telemetry/1', 'autorouting', 'on');
add_line(model, 'DIA42_Plant_And_Sensors/2', 'LogToWorkspace/1', 'autorouting', 'on');
add_line(model, 'Demux_Telemetry/1', 'Scope_Angle_deg/1', 'autorouting', 'on');
add_line(model, 'Demux_Telemetry/2', 'Scope_Wheel_RPM/1', 'autorouting', 'on');
add_line(model, 'Demux_Telemetry/3', 'Scope_Torque_mNm/1', 'autorouting', 'on');
add_line(model, 'Demux_Telemetry/4', 'Scope_Current_A/1', 'autorouting', 'on');

% --- Wiring: PID Branch ---
add_line(model, 'Demux_States/1', 'Gain_Kp/1', 'autorouting', 'on');
add_line(model, 'Demux_States/1', 'PID_Integrator/1', 'autorouting', 'on');
add_line(model, 'PID_Integrator/1', 'Gain_Ki/1', 'autorouting', 'on');
add_line(model, 'Demux_States/2', 'Gain_Kd/1', 'autorouting', 'on');
add_line(model, 'Demux_States/3', 'Gain_Kw_PID/1', 'autorouting', 'on');
add_line(model, 'Gain_Kp/1', 'Sum_PID/1', 'autorouting', 'on');
add_line(model, 'Gain_Ki/1', 'Sum_PID/2', 'autorouting', 'on');
add_line(model, 'Gain_Kd/1', 'Sum_PID/3', 'autorouting', 'on');
add_line(model, 'Gain_Kw_PID/1', 'Sum_PID/4', 'autorouting', 'on');

% --- Wiring: Native Fuzzy Branch ---
add_line(model, 'Demux_States/1', 'Gain_Se/1', 'autorouting', 'on');
add_line(model, 'Gain_Se/1', 'Sat_E/1', 'autorouting', 'on');
add_line(model, 'Demux_States/2', 'Gain_Sd/1', 'autorouting', 'on');
add_line(model, 'Gain_Sd/1', 'Sat_D/1', 'autorouting', 'on');
add_line(model, 'Sat_E/1', 'Mux_FuzzyIn/1', 'autorouting', 'on');
add_line(model, 'Sat_D/1', 'Mux_FuzzyIn/2', 'autorouting', 'on');
add_line(model, 'Mux_FuzzyIn/1', 'Fuzzy_Logic_Controller/1', 'autorouting', 'on');
add_line(model, 'Fuzzy_Logic_Controller/1', 'Gain_Stau/1', 'autorouting', 'on');
add_line(model, 'Demux_States/3', 'Gain_Kw_Fuzzy/1', 'autorouting', 'on');
add_line(model, 'Gain_Stau/1', 'Sum_Fuzzy/1', 'autorouting', 'on');
add_line(model, 'Gain_Kw_Fuzzy/1', 'Sum_Fuzzy/2', 'autorouting', 'on');

% --- Wiring: LQR Branch ---
add_line(model, 'DIA42_Plant_And_Sensors/1', 'Gain_LQR/1', 'autorouting', 'on');

% --- Wiring: Switch & Saturation -> Plant Input ---
add_line(model, 'Controller_Mode/1', 'Mode_Switch/1', 'autorouting', 'on');
add_line(model, 'Sum_PID/1', 'Mode_Switch/2', 'autorouting', 'on');
add_line(model, 'Sum_Fuzzy/1', 'Mode_Switch/3', 'autorouting', 'on');
add_line(model, 'Gain_LQR/1', 'Mode_Switch/4', 'autorouting', 'on');
add_line(model, 'Mode_Switch/1', 'Torque_Saturation/1', 'autorouting', 'on');
add_line(model, 'Torque_Saturation/1', 'DIA42_Plant_And_Sensors/1', 'autorouting', 'on');

save_system(model, modelFile);
open_system(model);
fprintf('Created %s (Active mode = %d: 1=PID, 2=Fuzzy, 3=LQR)\n', modelFile, modeIdx);
end
