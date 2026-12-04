function [tauRef,normalizedOutput] = fuzzyPDController(theta,thetaDot,p,fis,thetaRef,thetaRefDot)
% FUZZYPDCONTROLLER Type-1 Mamdani PD, using centroid surface lookup.
if nargin<4 || isempty(fis), fis=buildMamdaniFIS(p); end
if nargin<5 || isempty(thetaRef), thetaRef=0; end
if nargin<6 || isempty(thetaRefDot), thetaRefDot=0; end
e=theta-thetaRef; ed=thetaDot-thetaRefDot;
E=max(-1,min(1,p.fuzzy.Se*e)); D=max(-1,min(1,p.fuzzy.Sd*ed));
normalizedOutput=interp2(fis.inputGrid,fis.inputGrid,fis.surface',E,D,'linear',0);
tauRef=p.fuzzy.Stau*normalizedOutput;
tauRef=max(-p.motor.Tmax,min(p.motor.Tmax,tauRef));
end
