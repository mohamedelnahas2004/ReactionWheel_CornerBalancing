function m = computeMetrics(log,p)
% COMPUTEMETRICS Compute regulation metrics from logged simulation data.
t=log.t(:); e=log.theta(:); if numel(t)<2, error('At least two samples are required.'); end
m.IAE=trapz(t,abs(e)); m.ISE=trapz(t,e.^2); m.ITAE=trapz(t,t.*abs(e));
m.RMSBodyError=sqrt(mean(e.^2)); m.MaximumBodyAngle=rad2deg(max(abs(e)));
m.MaximumMotorTorque=max(abs(log.motorTorque));
m.MaximumWheelShaftTorque=max(abs(log.torqueActual));
m.MaximumMotorCurrent=max(log.currentMagnitude);
m.MaximumWheelRelativeSpeed=max(abs(log.phiDot));
m.MaximumMotorRelativeSpeed=max(abs(p.motor.gearRatio*log.phiDot));
m.MaximumWheelAbsoluteSpeed=max(abs(log.wheelAbsoluteSpeed));
m.ControlEffort=trapz(t,log.torqueActual(:).^2);
m.SteadyStateError=rad2deg(mean(abs(e(max(1,round(0.9*numel(e))):end))));
m.SettlingTime=NaN; band=p.limits.settlingBand;
lastOutside=find(abs(e)>band,1,'last');
if isempty(lastOutside), m.SettlingTime=0;
elseif lastOutside<numel(t), m.SettlingTime=t(lastOutside+1); end
m.RiseTime=NaN; e0=abs(e(1));
if e0>10*eps
    t10=find(abs(e)<=0.9*e0,1,'first'); t90=find(abs(e)<=0.1*e0,1,'first');
    if ~isempty(t10)&&~isempty(t90)&&t90>=t10, m.RiseTime=t(t90)-t(t10); end
end
m.Overshoot=NaN;
if abs(e(1))>10*eps
    opposite=max(abs(e(e.*e(1)<0)));
    if isempty(opposite), opposite=0; end
    m.Overshoot=100*opposite/abs(e(1));
end
m.Unsettled=~isfinite(m.SettlingTime);
m.MotorCurrentLimitExceeded=any(log.currentMagnitude>p.motor.Imax*1.001);
m.MotorSpeedLimitReached=any(abs(log.phiDot*p.motor.gearRatio)>=p.motor.omegaMax*p.limits.wheelSpeedWarningFraction);
m.SaturationSamples=struct('current',nnz(log.currentSaturated),'voltage',nnz(log.voltageSaturated),'speed',nnz(log.speedSaturated));
end
