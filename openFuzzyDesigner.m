% OPENFUZZYDESIGNER Open Controllers/DIA42_Fuzzy_PD.fis in MATLAB's Fuzzy Logic Designer app.
rootDir = fileparts(mfilename('fullpath'));
addpath(genpath(rootDir));
fisPath = fullfile(rootDir, 'Controllers', 'DIA42_Fuzzy_PD.fis');

if exist(fisPath, 'file') ~= 2
    fis = createFuzzyFIS(fisPath);
else
    fis = readfis(fisPath);
end

fprintf('\nOpening %s in MATLAB Fuzzy Logic Designer...\n', fisPath);
fprintf('(The app window may take 5-10 seconds to appear on first launch.)\n');
fprintf('How to edit & test:\n');
fprintf('  1. Edit Membership Functions (NB, NS, ZE, PS, PB) or the 25 Rules in the app.\n');
fprintf('  2. On the toolstrip click Save / Export -> Export Fuzzy Inference System to File and overwrite:\n     %s\n', fisPath);
fprintf('  3. Run "runComparison" or click "Reload .fis" in the dashboard to test your changes!\n\n');
drawnow;

fuzzyLogicDesigner(fis);
