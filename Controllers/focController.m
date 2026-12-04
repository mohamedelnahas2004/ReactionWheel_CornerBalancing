function [vdq,ctrlState,info] = focController(torqueWheelRef,id,iq,omegaWheelRel,phi,p,ctrlState,t,dt)
% FOCCONTROLLER PMSM field-oriented current controller with dq PI, decoupling,
% vector voltage saturation, anti-windup and averaged or switched inverter.
% Electrical rotor angle uses phi relative to stator (NOT theta+phi).
if nargin<8 || isempty(t), t=0; end
if nargin<9 || isempty(dt), dt=p.motor.TsFOC; end
if nargin<7 || isempty(ctrlState), ctrlState=struct('intD',0,'intQ',0); end
m=p.motor; ratio=m.gearRatio; eta=m.gearEfficiency;
Kt=1.5*m.polePairs*m.psiF;
omegaMotor=ratio*omegaWheelRel;
omegaElectrical=m.polePairs*omegaMotor;
thetaElectrical=m.polePairs*(ratio*phi)+m.theta0;
maxWheelTorque=m.Tmax*ratio*eta;
torqueWheelRef=max(-maxWheelTorque,min(maxWheelTorque,torqueWheelRef));
qRef=torqueWheelRef/max(eta*ratio*Kt,eps);
qRef=max(-m.Imax,min(m.Imax,qRef));
% Motor speed constraint: inhibit only torque that accelerates farther into the limit.
speedLimited=false;
if abs(omegaMotor)>=m.omegaMax*p.limits.wheelSpeedWarningFraction && sign(qRef)==sign(omegaMotor) && qRef~=0
    qRef=0; speedLimited=true;
end
idRef=0;
wb=2*pi*m.currentLoopBandwidth;
kpD=m.Ld*wb; kiD=m.Rs*wb;
kpQ=m.Lq*wb; kiQ=m.Rs*wb;
eD=idRef-id; eQ=qRef-iq;
vdUnsat=kpD*eD+ctrlState.intD-omegaElectrical*m.Lq*iq;
vqUnsat=kpQ*eQ+ctrlState.intQ+omegaElectrical*(m.Ld*id+m.psiF);
mag=hypot(vdUnsat,vqUnsat); vmax=min(m.Vmax,m.Vdc/sqrt(3));
if mag>vmax
    scale=vmax/mag; vdCmd=vdUnsat*scale; vqCmd=vqUnsat*scale;
else
    vdCmd=vdUnsat; vqCmd=vqUnsat;
end
% Back-calculation anti-windup in both axes.
kaw=wb;
ctrlState.intD=ctrlState.intD+dt*(kiD*eD+kaw*(vdCmd-vdUnsat));
ctrlState.intQ=ctrlState.intQ+dt*(kiQ*eQ+kaw*(vqCmd-vqUnsat));
if strcmpi(m.inverterMode,'switching')
    vdq=switchingSVPWM(vdCmd,vqCmd,thetaElectrical,t,m);
else
    vdq=[vdCmd;vqCmd];
end
% Applied dq voltage is bounded by the SVPWM linear modulation range.
info.idRef=idRef; info.iqRef=qRef; info.electricalAngle=thetaElectrical;
info.electricalSpeed=omegaElectrical; info.motorRelativeSpeed=omegaMotor;
info.voltageCommand=[vdCmd;vqCmd]; info.voltageMagnitude=hypot(vdq(1),vdq(2));
info.voltageSaturated=mag>vmax+1e-12; info.currentSaturated=abs(qRef)<abs(torqueWheelRef/max(eta*ratio*Kt,eps))-1e-10;
info.speedSaturated=speedLimited; info.torqueLimit=maxWheelTorque;
end

function vdq=switchingSVPWM(vd,vq,thetaE,t,m)
% Two-level switched inverter using centered min-max (SVPWM zero-sequence injection).
% For accurate switching waveforms choose TsFOC <= 1/(20*switchingFrequency).
ca=cos(thetaE); sa=sin(thetaE);
valpha=vd*ca-vq*sa; vbeta=vd*sa+vq*ca;
vabc=[valpha; -0.5*valpha+sqrt(3)/2*vbeta; -0.5*valpha-sqrt(3)/2*vbeta];
v0=-0.5*(max(vabc)+min(vabc));
duty=max(0,min(1,0.5+(vabc+v0)/m.Vdc));
phase=mod(t*m.switchingFrequency,1);
carrier=1-abs(2*phase-1);
sw=double(duty>=carrier);
vPole=(sw-0.5)*m.Vdc;
vPhase=vPole-mean(vPole);
a=2/3*(vPhase(1)-0.5*vPhase(2)-0.5*vPhase(3));
b=2/3*(sqrt(3)/2*(vPhase(2)-vPhase(3)));
vdq=[a*ca+b*sa; -a*sa+b*ca];
end
