function [id,iq,alpha,beta] = clarkeParkTransforms(ia,ib,ic,thetaE)
% CLARKEPARKTRANSFORMS Clarke (abc->alpha-beta) followed by Park (alpha-beta->dq).
alpha=(2/3)*(ia-0.5*ib-0.5*ic);
beta=(2/3)*(sqrt(3)/2*(ib-ic));
id=alpha*cos(thetaE)+beta*sin(thetaE);
iq=-alpha*sin(thetaE)+beta*cos(thetaE);
end
