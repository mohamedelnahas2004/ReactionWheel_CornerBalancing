function result = runClosedLoop(p,mode,cfg)
if nargin<1, p=defaultParameters(); end
if nargin<2 || isempty(mode), mode='Fuzzy PD Control'; end
if nargin<3 || isempty(cfg), cfg=defaultSimulationConfig(p); end
cfg.mode=mode; result=runSimulation(p,cfg);
end
