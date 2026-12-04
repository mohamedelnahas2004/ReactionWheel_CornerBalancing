function s = initializeSimulationState(p)
s.t=0;
s.theta=p.initial.theta; s.thetaDot=p.initial.thetaDot;
s.phi=p.initial.phi; s.phiDot=p.initial.phiDot;
s.id=p.initial.id; s.iq=p.initial.iq;
s.intD=0; s.intQ=0; s.pidIntegral=0;
s.lastTorqueRef=0; s.lastWheelTorque=0; s.lastMotorTorque=0;
s.vd=0; s.vq=0; s.thetaE=p.motor.polePairs*p.motor.gearRatio*p.initial.phi+p.motor.theta0;
s.currentSaturated=false; s.voltageSaturated=false; s.speedSaturated=false;
s.measurementBuffer=[0 s.theta s.thetaDot];
s.sensorMeasurement=[s.theta;s.thetaDot];
end
