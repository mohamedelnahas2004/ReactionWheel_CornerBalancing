function [di,torque,aux] = pmsmDQModel(id,iq,vd,vq,omegaElectrical,p)
% PMSMDQMODEL PMS dq equations using the motor convention in the project brief.
% Ld*did = vd - Rs*id + we*Lq*iq
% Lq*diq = vq - Rs*iq - we*(Ld*id + psiF)
if nargin<6 || isempty(p), p=defaultParameters(); end
m=p.motor;
did=(vd-m.Rs*id+omegaElectrical*m.Lq*iq)/m.Ld;
diq=(vq-m.Rs*iq-omegaElectrical*(m.Ld*id+m.psiF))/m.Lq;
torque=1.5*m.polePairs*(m.psiF*iq+(m.Ld-m.Lq)*id*iq);
di=[did;diq];
if nargout>2
    aux.electricalAngleRate=omegaElectrical;
    aux.currentMagnitude=hypot(id,iq);
    aux.torqueConstant=1.5*m.polePairs*m.psiF;
end
end
