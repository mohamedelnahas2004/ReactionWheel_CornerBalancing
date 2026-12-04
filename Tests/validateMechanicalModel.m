function result = validateMechanicalModel()
% VALIDATEMECHANICALMODEL Automated checks of equations and sign convention.
p=defaultParameters(); validateParameters(p); result=struct();
zero=reactionWheelMechanicalPlant([0;0;0],0,0,p,'nonlinear');
result.zeroEquilibrium=norm(zero)<1e-12;
plus=reactionWheelMechanicalPlant([0.05;0;0],0,0,p,'ideal');
minus=reactionWheelMechanicalPlant([-0.05;0;0],0,0,p,'ideal');
result.gravityPositive=plus(2)>0; result.gravityNegative=minus(2)<0;
act=reactionWheelMechanicalPlant([0;0;0],0.2,0,p,'ideal');
result.positiveMotorTorqueBodyReaction=act(2)<0 && act(3)>0;
[~,aux]=reactionWheelMechanicalPlant([0;1;2],0,0,p,'ideal');
result.relativeAbsoluteSpeed=abs(aux.wheelAbsoluteSpeed-3)<eps;
[~,A]=reactionWheelStateSpace([0;0;0],0,0,p);
e=eig(A); result.uprightOpenLoopUnstable=max(real(e))>0;
% Internal bearing friction has opposite generalized effect on the body frame.
p2=p; p2.mechanics.bTheta=0; p2.mechanics.bWheel=0.01;
fr=reactionWheelMechanicalPlant([0;0;1],0,0,p2,'nonlinear');
result.bearingFrictionCoupling=fr(2)>0 && fr(3)<0;
% Disturbance torque is positive clockwise on the body.
dis=reactionWheelMechanicalPlant([0;0;0],0,0.1,p,'ideal');
result.disturbanceSign=dis(2)>0;
allv=struct2cell(result); result.passed=all(cellfun(@(v)islogical(v)&&v,allv));
if ~result.passed, error('Mechanical-model validation failed.'); end
fprintf('Mechanical model: %d checks passed.\n',numel(fieldnames(result))-1);
end
