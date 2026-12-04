function [dx,aux] = reactionWheelMechanicalPlant(x,tauMotor,tauDisturbance,p,mode)
% REACTIONWHEELMECHANICALPLANT Nonlinear 1D corner-balancer equations.
% State x = [theta; theta_dot; phi_dot]. Clockwise is positive.
% phi is wheel angle relative to the body/stator; tauMotor is positive
% when it accelerates the rotor in +phi. The body receives the reaction.
if nargin<5 || isempty(mode), mode='nonlinear'; end
x=x(:); assert(numel(x)==3,'x must be [theta; theta_dot; phi_dot].');
if nargin<4 || isempty(p), p=defaultParameters(); end
if nargin<3 || isempty(tauDisturbance), tauDisturbance=0; end
m=p.mechanics;
if strcmpi(mode,'ideal')
    bT=0; bW=0;
elseif strcmpi(mode,'nonlinear')
    if m.useFriction, bT=m.bTheta; bW=m.bWheel; else, bT=0; bW=0; end
else
    error('mode must be ''ideal'' or ''nonlinear''.');
end
D=m.J0-m.Jw;
assert(D>0,'J0-Jw must be positive.');
theta=x(1); thetaDot=x(2); phiDot=x(3);
thetaDD=(m.M*m.g*m.l*sin(theta)-tauMotor-bT*thetaDot+bW*phiDot+tauDisturbance)/D;
phiDD=(tauMotor-bW*phiDot)/m.Jw-thetaDD;
dx=[thetaDot;thetaDD;phiDD];
if nargout>1
    aux.gravityTorque=m.M*m.g*m.l*sin(theta);
    aux.bodyReactionTorque=-tauMotor;
    aux.motorRelativeSpeed=phiDot;
    aux.wheelAbsoluteSpeed=thetaDot+phiDot;
    aux.inertiaMargin=D;
end
end
