function cfg = defaultSimulationConfig(p)
if nargin<1 || isempty(p), p=defaultParameters(); end
cfg.mode='Fuzzy PD Control';
cfg.useFOC=true;
cfg.manualTorque=0.0;                      % N m at wheel shaft
cfg.Tstop=p.sim.Tstop;
cfg.disturbanceEnabled=false;
cfg.disturbanceMagnitude=p.disturbance.magnitude;
cfg.disturbanceStart=p.disturbance.startTime;
cfg.disturbanceDuration=p.disturbance.duration;
cfg.fis=[];
cfg.saveHistory=true;
end
