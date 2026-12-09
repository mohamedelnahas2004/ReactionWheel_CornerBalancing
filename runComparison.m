% RUNCOMPARISON Run PID vs Native MATLAB Fuzzy Logic Toolbox vs LQR
% and generate all 5 comparison graphs in Results/plots/.
addpath(genpath(fileparts(mfilename('fullpath'))));
DIA42_REPORT = compareControllers(true);
