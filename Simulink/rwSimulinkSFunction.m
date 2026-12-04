function rwSimulinkSFunction(block)
% Level-2 MATLAB S-function wrapper around the shared simulationStep engine.
setup(block);
end

function setup(block)
p=evalin('base','RW_PARAMS');
block.NumDialogPrms=0;
block.NumInputPorts=0;
block.NumOutputPorts=1;
block.SetPreCompPortInfoToDefaults;
block.OutputPort(1).Dimensions=13;
block.OutputPort(1).DatatypeID=0;
block.OutputPort(1).Complexity='Real';
block.OutputPort(1).SamplingMode='Sample';
block.SampleTimes=[p.sim.TsMechanical 0];
block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@DoPostPropSetup);
block.RegBlockMethod('InitializeConditions',@InitializeConditions);
block.RegBlockMethod('Outputs',@Outputs);
block.RegBlockMethod('Update',@Update);
end

function DoPostPropSetup(block)
p=evalin('base','RW_PARAMS');
block.NumDworks=1;
block.Dwork(1).Name='rwState';
block.Dwork(1).Dimensions=13+3*(ceil(p.sensors.delay/p.sim.TsMechanical)+3);
block.Dwork(1).DatatypeID=0;
block.Dwork(1).Complexity='Real';
block.Dwork(1).UsedAsDiscState=true;
end

function InitializeConditions(block)
p=evalin('base','RW_PARAMS');
s=initializeSimulationState(p);
block.Dwork(1).Data=packState(s,p);
end

function Outputs(block)
p=evalin('base','RW_PARAMS');
s=unpackState(block.Dwork(1).Data,block.CurrentTime,p);
[~,tauEM]=pmsmDQModel(s.id,s.iq,0,0,p.motor.polePairs*p.motor.gearRatio*s.phiDot,p);
tauWheel=s.lastWheelTorque;
if evalin('base','RW_CONFIG.useFOC')
    tauWheel=tauEM*p.motor.gearRatio*p.motor.gearEfficiency;
end
omegaMotor=p.motor.gearRatio*s.phiDot;
thetaE=p.motor.polePairs*p.motor.gearRatio*s.phi+p.motor.theta0;
block.OutputPort(1).Data=[s.theta;s.thetaDot;s.phi;s.phiDot; ...
    s.thetaDot+s.phiDot;s.id;s.iq;tauWheel;s.lastTorqueRef;s.vd;s.vq;omegaMotor;thetaE];
end

function Update(block)
p=evalin('base','RW_PARAMS'); cfg=evalin('base','RW_CONFIG');
s=unpackState(block.Dwork(1).Data,block.CurrentTime,p);
% Preserve the delay buffer carried in DWork; simulationStep appends the
% current measurement itself. Overwriting it here would erase the delay.
[s,~]=simulationStep(s,p,cfg);
block.Dwork(1).Data=packState(s,p);
end

function v=packState(s,p)
base=[s.theta;s.thetaDot;s.phi;s.phiDot;s.id;s.iq;s.intD;s.intQ; ...
    s.pidIntegral;s.lastTorqueRef;s.lastWheelTorque;s.vd;s.vq];
bufferN=ceil(p.sensors.delay/p.sim.TsMechanical)+3;
buf=s.measurementBuffer;
if isempty(buf), buf=[s.t s.theta s.thetaDot]; end
if size(buf,1)>bufferN, buf=buf(end-bufferN+1:end,:); end
if size(buf,1)<bufferN, buf=[repmat(buf(1,:),bufferN-size(buf,1),1);buf]; end
v=[base;buf(:)];
end
function s=unpackState(v,t,p)
s=initializeSimulationState(p);
s.theta=v(1); s.thetaDot=v(2); s.phi=v(3); s.phiDot=v(4);
s.id=v(5); s.iq=v(6); s.intD=v(7); s.intQ=v(8); s.pidIntegral=v(9);
s.lastTorqueRef=v(10); s.lastWheelTorque=v(11); s.vd=v(12); s.vq=v(13); s.t=t;
bufferN=ceil(p.sensors.delay/p.sim.TsMechanical)+3;
s.measurementBuffer=reshape(v(14:13+3*bufferN),bufferN,3);
end
