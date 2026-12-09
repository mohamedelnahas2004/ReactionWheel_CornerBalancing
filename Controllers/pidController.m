function [tau, integralNext] = pidController(theta, thetaDot, integralState, p, dt, phiDot)
% PIDCONTROLLER Discrete PID with back-calculation anti-windup and wheel desaturation.
if nargin < 6 || isempty(phiDot), phiDot = 0; end

uUnsat = p.pid.Kp * theta + p.pid.Kd * thetaDot + p.pid.Ki * integralState + p.pid.Kw * phiDot;
tau = max(-p.motor.Tmax, min(p.motor.Tmax, uUnsat));
integralNext = integralState + dt * (theta + p.pid.Kaw * (tau - uUnsat) / max(p.pid.Ki, eps));
end
