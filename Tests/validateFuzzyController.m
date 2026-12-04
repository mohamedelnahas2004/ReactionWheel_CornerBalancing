function result = validateFuzzyController()
p=defaultParameters(); fis=buildMamdaniFIS(p,fullfile(tempdir,'ReactionWheel_Test_FuzzyPD.fis'));
[tPos,~]=fuzzyPDController(0.20,0,p,fis);
[tNeg,~]=fuzzyPDController(-0.20,0,p,fis);
[tRatePos,~]=fuzzyPDController(0,0.8,p,fis);
[tHold,~]=fuzzyPDController(0.15,0,p,fis);
[tBrake,~]=fuzzyPDController(0.15,-2.0,p,fis);
result.positiveAngleRequestsPositiveTorque=tPos>0;
result.negativeAngleRequestsNegativeTorque=tNeg<0;
result.positiveRateRequestsPositiveTorque=tRatePos>0;
result.brakingReducesPositiveTorque=tBrake<tHold;
result.finiteSurface=all(isfinite(fis.surface(:)));
mid=ceil(size(fis.surface,2)/2);
result.monotonicPositiveSlice=all(diff(fis.surface(:,mid))>=-0.12);
result.symmetricAroundZero=abs(tPos+tNeg)<0.15;
result.ruleCount=numel(fis.ruleNames);
result.passed=result.positiveAngleRequestsPositiveTorque && result.negativeAngleRequestsNegativeTorque && ...
    result.positiveRateRequestsPositiveTorque && result.brakingReducesPositiveTorque && ...
    result.finiteSurface && result.monotonicPositiveSlice && result.symmetricAroundZero && result.ruleCount==49;
if ~result.passed, error('Fuzzy controller validation failed. Inspect the rule surface.'); end
fprintf('Fuzzy PD: %d checks passed (49 rules).\n',numel(fieldnames(result))-2);
end
