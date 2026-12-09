function [dx, A, B] = mechanicalPlant(x, tauMotor, tauDisturbance, p)
% MECHANICALPLANT Nonlinear 1D corner-balancer equations and upright linearization.
% State x = [theta; theta_dot; phi_dot], clockwise positive.
% phi is wheel angle relative to body; positive tauMotor spins wheel CW and
% applies counter-clockwise (-tauMotor) reaction torque to the body.

if nargin < 4 || isempty(p), p = dia42Parameters(); end
if nargin < 3 || isempty(tauDisturbance), tauDisturbance = 0; end
if nargin < 2 || isempty(tauMotor), tauMotor = 0; end

x = x(:);
m = p.mechanics;
D = m.J0 - m.Jw;

theta = x(1);
thetaDot = x(2);
phiDot = x(3);

thetaDD = (m.M * m.g * m.l * sin(theta) - tauMotor - m.bTheta * thetaDot + m.bWheel * phiDot + tauDisturbance) / D;
phiDD   = (tauMotor - m.bWheel * phiDot) / m.Jw - thetaDD;
dx = [thetaDot; thetaDD; phiDD];

if nargout > 1
    A = [0, 1, 0; ...
         m.M * m.g * m.l * cos(theta) / D, -m.bTheta / D, m.bWheel / D; ...
        -m.M * m.g * m.l * cos(theta) / D,  m.bTheta / D, -m.bWheel / D - m.bWheel / m.Jw];
    B = [0; -1 / D; 1 / m.Jw + 1 / D];
end
end
