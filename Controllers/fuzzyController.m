function [tauRef, normOut] = fuzzyController(theta, thetaDot, phiDot, p, fis)
% FUZZYCONTROLLER Native MATLAB Fuzzy Logic Toolbox controller (evalfis).
% Automatically loads Controllers/DIA42_Fuzzy_PD.fis if fis is not passed.

if nargin < 5 || isempty(fis)
    if exist(p.fuzzy.fisFile, 'file') == 2
        fis = readfis(p.fuzzy.fisFile);
    else
        fis = createFuzzyFIS(p.fuzzy.fisFile);
    end
end

E = max(-1, min(1, p.fuzzy.Se * theta));
D = max(-1, min(1, p.fuzzy.Sd * thetaDot));

normOut = evalfis(fis, [E, D]);
tauRef = p.fuzzy.Stau * normOut + p.fuzzy.Kw * phiDot;
tauRef = max(-p.motor.Tmax, min(p.motor.Tmax, tauRef));
end
