function result = validateFOC()
p=defaultParameters(); cs=struct('intD',0,'intQ',0);
[v,cs,info]=focController(0.5,0,0,0,0.2,p,cs,0,p.motor.TsFOC);
result.voltageWithinLimit=hypot(v(1),v(2))<=p.motor.Vdc/sqrt(3)+1e-9;
result.currentReferenceWithinLimit=abs(info.iqRef)<=p.motor.Imax+1e-12;
result.usesRelativeElectricalAngle=abs(info.electricalAngle-p.motor.polePairs*0.2)<1e-12;
[~,~,speedInfo]=focController(0.5,0,0,0.96*p.motor.omegaMax,0.2,p,cs,0,p.motor.TsFOC);
result.speedLimitBlocksOutwardTorque=speedInfo.speedSaturated && speedInfo.iqRef==0;
result.finitePI=all(isfinite([cs.intD cs.intQ v(:)']));
result.passed=all(struct2array(result));
if ~result.passed, error('FOC validation failed.'); end
fprintf('FOC: %d checks passed.\n',numel(fieldnames(result))-1);
end
