function [dx,A,B] = reactionWheelStateSpace(x,tauMotor,tauDisturbance,p)
% REACTIONWHEELSTATESPACE Nonlinear state derivative and optional local A,B.
if nargin<4 || isempty(p), p=defaultParameters(); end
if nargin<3 || isempty(tauDisturbance), tauDisturbance=0; end
if nargin<2 || isempty(tauMotor), tauMotor=0; end
dx=reactionWheelMechanicalPlant(x,tauMotor,tauDisturbance,p,'nonlinear');
if nargout>1
    m=p.mechanics; D=m.J0-m.Jw;
    if m.useFriction, bT=m.bTheta; bW=m.bWheel; else, bT=0; bW=0; end
    A=zeros(3); B=zeros(3,1);
    A(1,2)=1;
    A(2,1)=m.M*m.g*m.l*cos(x(1))/D;
    A(2,2)=-bT/D; A(2,3)=bW/D;
    A(3,:)=-A(2,:); A(3,3)=A(3,3)-bW/m.Jw;
    B(2)=-1/D; B(3)=1/m.Jw-B(2);
end
end
