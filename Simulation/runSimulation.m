function result = runSimulation(p,cfg)
% RUNSIMULATION Execute the same plant/controller step used by the dashboard.
if nargin<1 || isempty(p), p=defaultParameters(); end
if nargin<2 || isempty(cfg), cfg=defaultSimulationConfig(p); end
validateParameters(p);
assert(isfield(cfg,'Tstop') && isfinite(cfg.Tstop) && cfg.Tstop>0,'cfg.Tstop must be a positive finite duration.');
if isempty(cfg.fis) && contains(lower(cfg.mode),'fuzzy')
    cfg.fis=buildMamdaniFIS(p);
end
if p.sensors.noiseEnabled, rng(p.sensors.randomSeed); end
N=ceil(cfg.Tstop/p.sim.TsMechanical)+1;
fields={'t','theta','thetaDot','phi','phiDot','wheelAbsoluteSpeed','torqueRef', ...
    'torqueActual','motorTorque','id','iq','currentMagnitude','vd','vq','voltageMagnitude', ...
    'wheelMomentum','speedSaturated','currentSaturated','voltageSaturated','disturbanceTorque'};
for k=1:numel(fields), log.(fields{k})=zeros(N,1); end
s=initializeSimulationState(p); log=store(log,1,s,initialInfo(s,p));
for k=2:N
    if s.t>=cfg.Tstop, break; end
    [s,out]=simulationStep(s,p,cfg); log=store(log,k,s,out);
end
n=find(log.t~=0,1,'last'); if isempty(n), n=1; end
if N>1 && log.t(1)==0, n=max(n,1); end
for k=1:numel(fields), log.(fields{k})=log.(fields{k})(1:n); end
result.log=log; result.parameters=p; result.config=rmfieldSafe(cfg,'fis');
result.metrics=computeMetrics(log,p);
result.finalState=s;
end

function l=store(l,k,s,o)
l.t(k)=o.t; l.theta(k)=o.theta; l.thetaDot(k)=o.thetaDot; l.phi(k)=o.phi;
l.phiDot(k)=o.phiDot; l.wheelAbsoluteSpeed(k)=o.wheelAbsoluteSpeed;
l.torqueRef(k)=o.torqueRef; l.torqueActual(k)=o.torqueActual; l.motorTorque(k)=o.motorTorque;
l.id(k)=o.id; l.iq(k)=o.iq; l.currentMagnitude(k)=o.currentMagnitude;
l.vd(k)=o.vd; l.vq(k)=o.vq; l.voltageMagnitude(k)=o.voltageMagnitude;
l.wheelMomentum(k)=o.wheelMomentum; l.speedSaturated(k)=o.speedSaturated;
l.currentSaturated(k)=o.currentSaturated; l.voltageSaturated(k)=o.voltageSaturated;
l.disturbanceTorque(k)=o.disturbanceTorque;
end
function o=initialInfo(s,p)
o.t=0; o.theta=s.theta; o.thetaDot=s.thetaDot; o.phi=s.phi; o.phiDot=s.phiDot;
o.wheelAbsoluteSpeed=s.thetaDot+s.phiDot; o.torqueRef=0; o.torqueActual=0; o.motorTorque=0;
o.id=s.id; o.iq=s.iq; o.currentMagnitude=hypot(s.id,s.iq); o.vd=0; o.vq=0; o.voltageMagnitude=0;
o.wheelMomentum=p.mechanics.Jw*o.wheelAbsoluteSpeed; o.speedSaturated=false;
o.currentSaturated=false; o.voltageSaturated=false; o.disturbanceTorque=0;
end
function s=rmfieldSafe(s,f)
if isfield(s,f), s=rmfield(s,f); end
end
