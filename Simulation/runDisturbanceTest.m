function result = runDisturbanceTest(p,magnitude,startTime,duration,mode)
if nargin<1, p=defaultParameters(); end
if nargin<2, magnitude=0.35; end
if nargin<3, startTime=2; end
if nargin<4, duration=0.15; end
if nargin<5, mode='Fuzzy PD Control'; end
cfg=defaultSimulationConfig(p); cfg.mode=mode;
cfg.disturbanceEnabled=true; cfg.disturbanceMagnitude=magnitude;
cfg.disturbanceStart=startTime; cfg.disturbanceDuration=duration;
result=runSimulation(p,cfg);
end
