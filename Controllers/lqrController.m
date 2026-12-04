function [tau,K] = lqrController(x,p)
% LQRCONTROLLER Linearized upright benchmark. Requires Control System Toolbox.
% State vector is [theta; theta_dot; phi_dot].
[~,A,B]=reactionWheelStateSpace([0;0;0],0,0,p);
if isempty(p.lqr.K)
    if exist('lqr','file')~=2
        error('LQR mode requires Control System Toolbox (lqr).');
    end
    K=lqr(A,B,p.lqr.Q,p.lqr.R);
else
    K=p.lqr.K;
end
tau=-K*x(:); % With the adopted sign convention the computed LQR gain is negative-feedback.
limit=p.motor.Tmax*p.motor.gearRatio*p.motor.gearEfficiency;
tau=max(-limit,min(limit,tau));
end
