function fis = createFuzzyFIS(savePath)
% CREATEFUZZYFIS Build the 5-MF, 25-rule Mamdani FIS using MATLAB Fuzzy Logic Toolbox
% and export it to Controllers/DIA42_Fuzzy_PD.fis for Fuzzy Logic Designer & Simulink.

if nargin < 1 || isempty(savePath)
    savePath = fullfile(fileparts(mfilename('fullpath')), 'DIA42_Fuzzy_PD.fis');
end

if exist('mamfis', 'file') ~= 2 || ~license('test', 'Fuzzy_Toolbox')
    error('MATLAB Fuzzy Logic Toolbox (mamfis) is required.');
end

fis = mamfis('Name', 'DIA42_Fuzzy_PD', ...
    'AndMethod', 'min', 'OrMethod', 'max', ...
    'ImplicationMethod', 'min', 'AggregationMethod', 'max', ...
    'DefuzzificationMethod', 'centroid');

fis = addInput(fis, [-1 1], 'Name', 'Error');
fis = addInput(fis, [-1 1], 'Name', 'ErrorRate');
fis = addOutput(fis, [-1 1], 'Name', 'Torque');

labels = {'NB', 'NS', 'ZE', 'PS', 'PB'};
types  = {'trapmf', 'trimf', 'trimf', 'trimf', 'trapmf'};
params = {[-1 -1 -0.75 -0.40], [-0.75 -0.40 0], [-0.40 0 0.40], [0 0.40 0.75], [0.40 0.75 1 1]};

vars = {'Error', 'ErrorRate', 'Torque'};
for v = 1:3
    for k = 1:5
        fis = addMF(fis, vars{v}, types{k}, params{k}, 'Name', labels{k});
    end
end

% 5x5 skew-symmetric PD rule table (rows=Error NB..PB, cols=ErrorRate NB..PB)
ruleMatrix = [ ...
    1 1 2 3 4; ...
    1 1 2 4 5; ...
    1 2 3 4 5; ...
    1 2 4 5 5; ...
    2 3 4 5 5];

ruleList = zeros(25, 5);
idx = 0;
for r = 1:5
    for c = 1:5
        idx = idx + 1;
        ruleList(idx, :) = [r, c, ruleMatrix(r, c), 1, 1];
    end
end
fis = addRule(fis, ruleList);
writeFIS(fis, savePath);
end
