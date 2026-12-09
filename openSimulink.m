% OPENSIMULINK Build and open the visual Simulink model ReactionWheel_DIA42.slx
% featuring PID, Native Fuzzy Logic Controller block, and LQR wired to the DIA42 plant.
rootDir = fileparts(mfilename('fullpath'));
addpath(genpath(rootDir));

modelFile = buildSimulinkModel(dia42Parameters(), 'Fuzzy');

fprintf('\nSimulink model ready: %s\n', modelFile);
fprintf('  - Double-click "Controller_Mode" to switch: 1 = PID, 2 = Fuzzy, 3 = LQR\n');
fprintf('  - Double-click "Fuzzy_Logic_Controller" to inspect its DIA42_FIS binding\n');
fprintf('  - Press Run (Ctrl+T) and double-click the Scope blocks to view graphs!\n\n');
