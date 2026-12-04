function result = validateMotorModel()
p=defaultParameters(); result=struct();
[di,tau]=pmsmDQModel(0,0,0,1,0,p);
result.qAxisPositiveVoltage=di(2)>0;
result.torquePositiveIq=tau==0;
[~,tauPos]=pmsmDQModel(0,2,0,0,0,p);
[~,tauNeg]=pmsmDQModel(0,-2,0,0,0,p);
result.torqueSign=tauPos>0 && tauNeg<0;
[~,tauSalient]=pmsmDQModel(1,2,0,0,0,p);
expected=1.5*p.motor.polePairs*(p.motor.psiF*2+(p.motor.Ld-p.motor.Lq)*2);
result.torqueEquation=abs(tauSalient-expected)<1e-12;
result.passed=result.qAxisPositiveVoltage && result.torquePositiveIq && result.torqueSign && result.torqueEquation;
if ~result.passed, error('PMSM model validation failed.'); end
fprintf('PMSM model: %d checks passed.\n',numel(fieldnames(result))-1);
end
