function main()
% MAIN Launch the Reaction Wheel Corner-Balancing project.
% All numerical values in the model are SI units (radians internally).
rootDir = fileparts(mfilename('fullpath'));
addpath(genpath(rootDir));
fprintf('\nReaction Wheel Corner-Balancing Robot\n');
fprintf('====================================\n');
report = checkRequirements();
disp(report);
p = initializeParameters();
validateParameters(p);
assignin('base','RW_PARAMS',p);
cfg = defaultSimulationConfig(p);
assignin('base','RW_CONFIG',cfg);
fprintf('\nIllustrative parameter set loaded. No hardware measurements are implied.\n');
fprintf('Mechanical inertia margin J0-Jw = %.6g kg m^2\n',p.mechanics.J0-p.mechanics.Jw);
fprintf('Open-loop unstable rate (small-angle estimate) = %.3f rad/s\n', ...
    sqrt(p.mechanics.M*p.mechanics.g*p.mechanics.l/(p.mechanics.J0-p.mechanics.Jw)));
choice = questdlg('Run automated model tests before opening the dashboard?', ...
    'Reaction Wheel Project','Run tests','Skip','Run tests');
if strcmp(choice,'Run tests')
    runAllTests();
end
buildReactionWheelDashboard(p,cfg);
end
