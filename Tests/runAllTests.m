function summary = runAllTests()
% RUNALLTESTS Execute the project acceptance checks.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
checks={@validateMechanicalModel,@validateMotorModel,@validateFuzzyController,@validateFOC,@validateClosedLoop};
summary=struct(); summary.passed=true; summary.results=cell(numel(checks),1);
for k=1:numel(checks)
    name=func2str(checks{k});
    try
        summary.results{k}=checks{k}();
        fprintf('[PASS] %s\n',name);
    catch ME
        summary.passed=false; summary.results{k}=struct('passed',false,'message',ME.message);
        fprintf(2,'[FAIL] %s: %s\n',name,ME.message);
    end
end
outDir=fullfile(root,'Results','performanceMetrics');
if ~exist(outDir,'dir'), mkdir(outDir); end
stamp=datestr(now,'yyyymmdd_HHMMSS');
save(fullfile(outDir,['MATLAB_Test_Summary_' stamp '.mat']),'summary');
fid=fopen(fullfile(outDir,['MATLAB_Test_Summary_' stamp '.txt']),'w');
if fid>=0
    cleaner=onCleanup(@()fclose(fid)); %#ok<NASGU>
    fprintf(fid,'MATLAB acceptance test summary\n');
    fprintf(fid,'Overall passed: %d\n',summary.passed);
    for k=1:numel(checks)
        fprintf(fid,'%s: %d\n',func2str(checks{k}),summary.results{k}.passed);
    end
end
if ~summary.passed
    error('One or more acceptance tests failed. Do not regard this build as validated.');
end
fprintf('\nAll MATLAB project checks passed. Summary saved in Results/performanceMetrics.\n');
end
