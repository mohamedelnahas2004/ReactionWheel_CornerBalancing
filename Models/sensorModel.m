function y = sensorModel(theta,thetaDot,p)
% SENSORMODEL Optional additive measurement noise. Delay is documented and
% implemented by the simulation buffer; this function applies noise only.
if p.sensors.noiseEnabled
    y=[theta+p.sensors.angleNoiseStd*randn(); ...
       thetaDot+p.sensors.rateNoiseStd*randn()];
else
    y=[theta;thetaDot];
end
end
