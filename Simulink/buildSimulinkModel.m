function modelFile = buildSimulinkModel(p,cfg)
% BUILDSIMULINKMODEL Programmatically create an integrated discrete Simulink model.
% The Level-2 MATLAB S-function calls the exact same simulationStep() engine
% as the MATLAB dashboard, so plant, controllers, FOC and limits remain shared.
if nargin<1 || isempty(p), p=defaultParameters(); end
if nargin<2 || isempty(cfg), cfg=defaultSimulationConfig(p); end
if ~license('test','Simulink')
    error('Simulink license is unavailable. The MATLAB simulation and dashboard can still run.');
end
validateParameters(p);
root=fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
if isempty(cfg.fis) && contains(lower(cfg.mode),'fuzzy'), cfg.fis=buildMamdaniFIS(p); end
assignin('base','RW_PARAMS',p); assignin('base','RW_CONFIG',cfg);
model='ReactionWheel_1D';
if bdIsLoaded(model), close_system(model,0); end
if exist([model '.slx'],'file'), delete([model '.slx']); end
new_system(model);
set_param(model,'Solver','FixedStepDiscrete', ...
    'FixedStep',num2str(p.sim.TsMechanical,16), ...
    'StopTime',num2str(cfg.Tstop,16), ...
    'SaveTime','on','TimeSaveName','tout', ...
    'SaveOutput','on','OutputSaveName','yout');
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/ReactionWheelPlant_Controller_FOC'], ...
    'FunctionName','rwSimulinkSFunction','Position',[100 100 310 170]);
add_block('simulink/Sinks/Scope',[model '/AllSignalsScope'], ...
    'Position',[470 80 650 170]);
add_block('simulink/Sinks/To Workspace',[model '/LogToWorkspace'], ...
    'VariableName','rw_simulink_out','SaveFormat','Structure With Time', ...
    'Position',[470 220 650 270]);
add_line(model,'ReactionWheelPlant_Controller_FOC/1','AllSignalsScope/1','autorouting','on');
add_line(model,'ReactionWheelPlant_Controller_FOC/1','LogToWorkspace/1','autorouting','on');
set_param(model,'UserData',struct('Description', ...
    '1D reaction-wheel corner balancer. Output vector: theta, thetaDot, phi, phiDot, wheelAbsSpeed, id, iq, wheelTorque, torqueRef, vd, vq, motorRelativeSpeed, thetaElectrical.'));
save_system(model,fullfile(root,'Simulink',[model '.slx']));
modelFile=fullfile(root,'Simulink',[model '.slx']);
open_system(model);
fprintf('Created %s\n',modelFile);
end
