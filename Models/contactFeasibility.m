function c = contactFeasibility(theta,thetaDot,thetaDDot,p,mu)
% CONTACTFEASIBILITY Optional fixed-corner contact reaction check.
% The ideal pivot model assumes the corner remains fixed. This function
% estimates required ground reaction forces from COM translational dynamics.
% theta is clockwise from vertical; x is rightward and y upward.
if nargin<5 || isempty(mu), mu=0.6; end
assert(mu>=0,'Friction coefficient mu must be nonnegative.');
m=p.mechanics.M; l=p.mechanics.l; g=p.mechanics.g;
ax=l*(cos(theta)*thetaDDot-sin(theta)*thetaDot^2);
ay=-l*(sin(theta)*thetaDDot+cos(theta)*thetaDot^2);
Rx=m*ax;
Ry=m*(g+ay);
N=Ry; Ft=Rx;
if N>0, utilization=abs(Ft)/(mu*N+eps); else, utilization=Inf; end
c.normalForce=N; c.tangentialForce=Ft; c.frictionCoefficient=mu;
c.frictionUtilization=utilization;
c.normalContactFeasible=N>=0;
c.frictionFeasible=abs(Ft)<=mu*N;
c.contactFeasible=c.normalContactFeasible && c.frictionFeasible;
end
