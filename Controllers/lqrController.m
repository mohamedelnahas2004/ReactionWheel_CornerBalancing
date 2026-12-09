function [tau, K] = lqrController(x, p)
% LQRCONTROLLER Optimal LQR using Control System Toolbox lqr() (with CARE fallback).
if isempty(p.lqr.K)
    if exist('lqr', 'file') == 2 && license('test', 'Control_Toolbox')
        [~, A, B] = mechanicalPlant([0; 0; 0], 0, 0, p);
        K = lqr(A, B, p.lqr.Q, p.lqr.R);
    else
        K = p.lqr.K_fallback;
    end
else
    K = p.lqr.K;
end

tau = -K * x(:);
tau = max(-p.motor.Tmax, min(p.motor.Tmax, tau));
end
