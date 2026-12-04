function result = validateClosedLoop()
% VALIDATECLOSEDLOOP Simulate the documented default Fuzzy+FOC operating case.
% This test is evaluated only when runAllTests() is executed in MATLAB.
p=defaultParameters(); cfg=defaultSimulationConfig(p);
cfg.mode='Fuzzy PD Control'; cfg.useFOC=true; cfg.Tstop=p.sim.Tstop;
cfg.fis=buildMamdaniFIS(p);
r=runSimulation(p,cfg);
result.finiteResponse=all(isfinite(r.log.theta)) && all(isfinite(r.log.phiDot));
result.withinDocumentedBodyLimit=max(abs(r.log.theta))<p.limits.maxSafeBodyAngle;
result.reducesBodyError=abs(r.log.theta(end))<abs(p.initial.theta);
result.settledWithinTwoDegrees=isfinite(r.metrics.SettlingTime) && abs(r.log.theta(end))<=p.limits.settlingBand;
result.currentWithinLimit=max(r.log.currentMagnitude)<=p.motor.Imax*1.001;
result.voltageWithinLimit=max(r.log.voltageMagnitude)<=p.motor.Vmax*1.001;
result.finalAngle_deg=rad2deg(r.log.theta(end));
result.maximumAngle_deg=r.metrics.MaximumBodyAngle;
result.maximumMotorCurrent_A=r.metrics.MaximumMotorCurrent;
result.settlingTime_s=r.metrics.SettlingTime;
result.passed=result.finiteResponse && result.withinDocumentedBodyLimit && ...
    result.reducesBodyError && result.settledWithinTwoDegrees && ...
    result.currentWithinLimit && result.voltageWithinLimit;
if ~result.passed
    error('Default closed-loop Fuzzy+FOC run did not meet the documented baseline acceptance conditions.');
end
fprintf('Closed-loop baseline: settled to %.4g deg final body angle.\n',result.finalAngle_deg);
end
