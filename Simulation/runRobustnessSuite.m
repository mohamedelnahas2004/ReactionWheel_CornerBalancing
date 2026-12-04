function [summary,results] = runRobustnessSuite(p,cfg)
% RUNROBUSTNESSSUITE Ten repeatable experiments; reports outcomes, not claims.
if nargin<1 || isempty(p), p=defaultParameters(); end
if nargin<2 || isempty(cfg), cfg=defaultSimulationConfig(p); end
baseP=p; baseCfg=cfg; baseCfg.Tstop=min(cfg.Tstop,8);
results=struct(); rows={};
% 1) Initial-angle variation
angles=[2 4 6 8];
for k=1:numel(angles)
    q=baseP; q.initial.theta=deg2rad(angles(k)); c=baseCfg; c.mode='Fuzzy PD Control';
    [rows,results]=addCase(rows,results,sprintf('Initial angle %g deg',angles(k)),q,c,sprintf('angle_%g',angles(k)));
end
% 2) Initial angular-rate variation
rates=[-0.15 0 0.15];
for k=1:numel(rates)
    q=baseP; q.initial.thetaDot=rates(k); c=baseCfg; c.mode='Fuzzy PD Control';
    [rows,results]=addCase(rows,results,sprintf('Initial body rate %g rad/s',rates(k)),q,c,sprintf('rate_%g',k));
end
% 3) External body disturbance
q=baseP; c=baseCfg; c.mode='Fuzzy PD Control'; c.disturbanceEnabled=true;
c.disturbanceMagnitude=0.25; c.disturbanceStart=2; c.disturbanceDuration=0.12;
[rows,results]=addCase(rows,results,'External disturbance 0.25 N m',q,c,'disturbance');
% 4) Mass variation
for scale=[0.8 1.2]
    q=baseP; q.mechanics.M=baseP.mechanics.M*scale; c=baseCfg; c.mode='Fuzzy PD Control';
    [rows,results]=addCase(rows,results,sprintf('Mass scale %.1f',scale),q,c,sprintf('mass_%g',scale));
end
% 5) Inertia variation preserving a positive J0-Jw margin
for scale=[0.8 1.2]
    q=baseP; q.mechanics.J0=baseP.mechanics.J0*scale; q.mechanics.Jw=baseP.mechanics.Jw*scale;
    c=baseCfg; c.mode='Fuzzy PD Control';
    [rows,results]=addCase(rows,results,sprintf('Inertia scale %.1f',scale),q,c,sprintf('inertia_%g',scale));
end
% 6) Friction variation
for scale=[0.25 3]
    q=baseP; q.mechanics.bTheta=baseP.mechanics.bTheta*scale; q.mechanics.bWheel=baseP.mechanics.bWheel*scale;
    c=baseCfg; c.mode='Fuzzy PD Control';
    [rows,results]=addCase(rows,results,sprintf('Friction scale %.2g',scale),q,c,sprintf('friction_%g',scale));
end
% 7) Sensor noise
q=baseP; q.sensors.noiseEnabled=true; c=baseCfg; c.mode='Fuzzy PD Control';
[rows,results]=addCase(rows,results,'Sensor noise enabled',q,c,'noise');
% 8) Motor current / voltage saturation
q=baseP; q.motor.Imax=2.0; q.motor.Vdc=24; q.motor.Vmax=q.motor.Vdc/sqrt(3);
c=baseCfg; c.mode='Fuzzy PD Control';
[rows,results]=addCase(rows,results,'Restricted motor current/voltage',q,c,'motor_saturation');
% 9) Reaction-wheel speed saturation
q=baseP; q.motor.omegaMax=60; c=baseCfg; c.mode='Fuzzy PD Control';
[rows,results]=addCase(rows,results,'Wheel speed limit 60 rad/s',q,c,'wheel_saturation');
% 10) Controller comparison, same plant and conditions
for mode={'Fuzzy PD Control','PID Control'}
    q=baseP; c=baseCfg; c.mode=mode{1};
    [rows,results]=addCase(rows,results,['Controller: ' mode{1}],q,c,matlab.lang.makeValidName(mode{1}));
end
summary=cell2table(rows,'VariableNames',{'Experiment','MaximumAngle_deg','SettlingTime_s', ...
    'RMSAngle_deg','IAE_rad_s','MaximumTorque_Nm','MaximumCurrent_A', ...
    'MaximumWheelRelativeSpeed_rad_s','Status'});
outDir=fullfile(fileparts(fileparts(mfilename('fullpath'))),'Results','exportedData');
if ~exist(outDir,'dir'), mkdir(outDir); end
stamp=datestr(now,'yyyymmdd_HHMMSS');
writetable(summary,fullfile(outDir,['Robustness_Summary_' stamp '.csv']));
save(fullfile(outDir,['Robustness_Results_' stamp '.mat']),'summary','results');
end

function [rows,results]=addCase(rows,results,label,p,c,key)
validateParameters(p); r=runSimulation(p,c); m=r.metrics;
if isfinite(m.SettlingTime), status='settled'; else, status='not settled in test window'; end
if m.MotorSpeedLimitReached, status=[status '; wheel speed limit approached']; end
if m.MotorCurrentLimitExceeded, status=[status '; current limit exceeded']; end
rows(end+1,:)={label,m.MaximumBodyAngle,m.SettlingTime,m.RMSBodyError*180/pi, ...
    m.IAE,m.MaximumMotorTorque,m.MaximumMotorCurrent,m.MaximumWheelRelativeSpeed,status}; %#ok<AGROW>
results.(key)=r;
end
