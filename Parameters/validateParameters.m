function validateParameters(p)
% VALIDATEPARAMETERS Fail early for nonphysical or inconsistent parameters.
req = {'M','l','J0','Jw','g','bTheta','bWheel'};
for k=1:numel(req)
    assert(isfield(p.mechanics,req{k}), 'Missing mechanics.%s',req{k});
    assert(isfinite(p.mechanics.(req{k})), 'mechanics.%s must be finite',req{k});
end
assert(p.mechanics.M>0 && p.mechanics.l>0 && p.mechanics.g>0,'M, l and g must be positive.');
assert(p.mechanics.Jw>0 && p.mechanics.J0>p.mechanics.Jw, ...
    'Require J0 > Jw > 0. The body inertia margin J0-Jw must be positive.');
assert(p.mechanics.bTheta>=0 && p.mechanics.bWheel>=0,'Damping coefficients cannot be negative.');
assert(p.motor.Rs>0 && p.motor.Ld>0 && p.motor.Lq>0 && p.motor.psiF>0,'PMSM R, Ld, Lq and psiF must be positive.');
assert(p.motor.polePairs>=1 && p.motor.polePairs==round(p.motor.polePairs),'polePairs must be a positive integer.');
assert(p.motor.Vdc>0 && p.motor.Vmax>0 && p.motor.Imax>0 && p.motor.Tmax>0 && p.motor.omegaMax>0,'Motor voltage/current/torque/speed limits must be positive.');
assert(p.motor.switchingFrequency>0,'Switching frequency must be positive.');
assert(p.motor.gearRatio>0 && p.motor.gearEfficiency>0 && p.motor.gearEfficiency<=1,'Invalid gearbox settings.');
assert(p.fuzzy.Se>0 && p.fuzzy.Sd>0 && p.fuzzy.Stau>0,'Fuzzy scaling factors must be positive.');
assert(p.fuzzy.mfWidthScale>=0.65 && p.fuzzy.mfWidthScale<=1.50, ...
    'Fuzzy MF width scale must be between 0.65 and 1.50 to preserve rule-surface coverage.');
assert(p.sim.TsMechanical>0 && p.motor.TsFOC>0 && p.sim.Tstop>0,'Simulation times must be positive.');
assert(p.sensors.delay>=0 && p.sensors.angleNoiseStd>=0 && p.sensors.rateNoiseStd>=0, ...
    'Sensor delay and noise standard deviations must be nonnegative.');
assert(p.disturbance.duration>=0,'Disturbance duration must be nonnegative.');
assert(p.limits.wheelSpeedWarningFraction>0 && p.limits.wheelSpeedWarningFraction<=1, ...
    'wheelSpeedWarningFraction must lie in (0,1].');
assert(p.geometry.sideLength>0,'Square side length must be positive.');
assert(p.sim.TsMechanical/p.motor.TsFOC >= 1,'FOC sample time must not exceed mechanical sample time.');
assert(abs(p.sim.TsMechanical/p.motor.TsFOC-round(p.sim.TsMechanical/p.motor.TsFOC))<1e-8, ...
    'TsMechanical/TsFOC must be an integer for the nested fixed-step simulation.');
assert(strcmpi(p.motor.inverterMode,'averaged') || strcmpi(p.motor.inverterMode,'switching'), ...
    'inverterMode must be averaged or switching.');
if strcmpi(p.motor.inverterMode,'switching')
    assert(p.motor.TsFOC<=1/(20*p.motor.switchingFrequency), ...
        'Switching inverter mode requires TsFOC <= 1/(20*switchingFrequency) for at least 20 samples per carrier period.');
end
end
