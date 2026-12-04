function [tau,integralNext,info] = pidController(theta,thetaDot,integralState,p,dt)
% PIDCONTROLLER Torque-form PID using e=theta-theta_ref and edot=thetaDot.
e=theta; ed=thetaDot;
uUnsat=p.pid.Kp*e+p.pid.Kd*ed+p.pid.Ki*integralState;
limit=p.motor.Tmax*p.motor.gearRatio*p.motor.gearEfficiency;
tau=max(-limit,min(limit,uUnsat));
integralNext=integralState+dt*(e+p.pid.Kaw*(tau-uUnsat)/max(p.pid.Ki,eps));
info.unsaturatedTorque=uUnsat; info.saturated=abs(tau-uUnsat)>1e-10;
end
