function m = motorParameters(p)
% MOTORPARAMETERS Derived PMSM constants for the direct-drive configuration.
if nargin < 1, p = defaultParameters(); end
m.Kt = 1.5*p.motor.polePairs*p.motor.psiF; % N m/A for SPMSM with id=0
m.Vmax = min(p.motor.Vmax,p.motor.Vdc/sqrt(3));
m.Imax = p.motor.Imax;
m.Tmax = p.motor.Tmax;
m.omegaMax = p.motor.omegaMax;
m.Ts = p.motor.TsFOC;
m.currentBandwidthRad = 2*pi*p.motor.currentLoopBandwidth;
end
