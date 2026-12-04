function result = runOpenLoop(p,cfg)
if nargin<1, p=defaultParameters(); end
if nargin<2 || isempty(cfg), cfg=defaultSimulationConfig(p); end
cfg.mode='Open Loop'; cfg.useFOC=false; result=runSimulation(p,cfg);
end
