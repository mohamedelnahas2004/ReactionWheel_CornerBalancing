function [s,out] = simulationStep(s,p,cfg)
% SIMULATIONSTEP One supervisory interval, with nested FOC/electrical steps.
% Mechanics use RK4. The dq electrical plant and PI current loop run at TsFOC.
dtM=p.sim.TsMechanical; nSub=round(dtM/p.motor.TsFOC); dt=dtM/nSub;
% Append measurement history for optional pure time delay.
s.measurementBuffer(end+1,:)=[s.t s.theta s.thetaDot];
targetTime=s.t-p.sensors.delay;
idx=find(s.measurementBuffer(:,1)<=targetTime,1,'last');
if isempty(idx), idx=1; end
meas=sensorModel(s.measurementBuffer(idx,2),s.measurementBuffer(idx,3),p);
s.sensorMeasurement=meas;
% Supervisory torque request.
switch lower(strrep(cfg.mode,' ',''))
    case {'openloop','open'}
        tauRef=0;
    case {'manualtorquecontrol','manual','manualtorque'}
        tauRef=cfg.manualTorque;
    case {'fuzzypdcontrol','fuzzy','fuzzypd'}
        if isempty(cfg.fis), cfg.fis=buildMamdaniFIS(p); end
        tauRef=fuzzyPDController(meas(1),meas(2),p,cfg.fis,0,0);
    case {'pidcontrol','pid'}
        [tauRef,s.pidIntegral]=pidController(meas(1),meas(2),s.pidIntegral,p,dtM);
    case {'lqrcontrol','lqr'}
        [tauRef,~]=lqrController([meas(1);meas(2);s.phiDot],p);
    otherwise
        error('Unknown controller mode: %s',cfg.mode);
end
maxWheelTorque=p.motor.Tmax*p.motor.gearRatio*p.motor.gearEfficiency;
tauRef=max(-maxWheelTorque,min(maxWheelTorque,tauRef));
s.lastTorqueRef=tauRef;

% Disturbance is an externally applied clockwise torque on the body.
tauDist=0;
if cfg.disturbanceEnabled && s.t>=cfg.disturbanceStart && s.t<cfg.disturbanceStart+cfg.disturbanceDuration
    tauDist=cfg.disturbanceMagnitude;
end

for k=1:nSub
    if cfg.useFOC
        cstate.intD=s.intD; cstate.intQ=s.intQ;
        % Simulated phase-current sensors -> Clarke -> Park. The electrical
        % plant is integrated in dq, so this reconstruction is an exact
        % coordinate transform (not an independent or invented measurement).
        s.thetaE=p.motor.polePairs*p.motor.gearRatio*s.phi+p.motor.theta0;
        iabc=abcTransforms(s.id,s.iq,s.thetaE);
        [idMeasured,iqMeasured]=clarkeParkTransforms(iabc(1),iabc(2),iabc(3),s.thetaE);
        [vdq,cstate,focInfo]=focController(tauRef,idMeasured,iqMeasured,s.phiDot,s.phi,p,cstate,s.t+(k-1)*dt,dt);
        s.intD=cstate.intD; s.intQ=cstate.intQ;
        [di,tauMotor]=pmsmDQModel(s.id,s.iq,vdq(1),vdq(2), ...
            p.motor.polePairs*p.motor.gearRatio*s.phiDot,p);
        % Forward Euler at the fast electrical sample; TsFOC is user-configurable.
        s.id=s.id+dt*di(1); s.iq=s.iq+dt*di(2);
        % Enforce the physical current-vector magnitude limit after the integration step.
        imag=hypot(s.id,s.iq);
        if imag>p.motor.Imax
            s.id=s.id*p.motor.Imax/imag; s.iq=s.iq*p.motor.Imax/imag;
            s.currentSaturated=true;
        else
            s.currentSaturated=focInfo.currentSaturated;
        end
        [~,tauMotor]=pmsmDQModel(s.id,s.iq,vdq(1),vdq(2), ...
            p.motor.polePairs*p.motor.gearRatio*s.phiDot,p);
        tauWheel=tauMotor*p.motor.gearRatio*p.motor.gearEfficiency;
        s.vd=vdq(1); s.vq=vdq(2); s.voltageSaturated=focInfo.voltageSaturated;
        s.speedSaturated=focInfo.speedSaturated;
        s.thetaE=p.motor.polePairs*p.motor.gearRatio*s.phi+p.motor.theta0;
        s.lastMotorTorque=tauMotor;
    else
        % Explicit ideal-torque comparison mode; not represented as full FOC.
        tauWheel=tauRef;
        motorSpeed=p.motor.gearRatio*s.phiDot;
        if abs(motorSpeed)>=p.motor.omegaMax*p.limits.wheelSpeedWarningFraction && sign(tauWheel)==sign(motorSpeed)
            tauWheel=0; s.speedSaturated=true;
        else
            s.speedSaturated=false;
        end
        tauWheel=max(-maxWheelTorque,min(maxWheelTorque,tauWheel));
        s.lastMotorTorque=tauWheel/max(p.motor.gearRatio*p.motor.gearEfficiency,eps);
        s.vd=0; s.vq=0;
    end
    oldPhiDot=s.phiDot;
    xm=[s.theta;s.thetaDot;s.phiDot];
    f=@(xx) reactionWheelMechanicalPlant(xx,tauWheel,tauDist,p,'nonlinear');
    k1=f(xm); k2=f(xm+0.5*dt*k1); k3=f(xm+0.5*dt*k2); k4=f(xm+dt*k3);
    xn=xm+(dt/6)*(k1+2*k2+2*k3+k4);
    s.theta=xn(1); s.thetaDot=xn(2); s.phiDot=xn(3);
    s.phi=s.phi+0.5*(oldPhiDot+s.phiDot)*dt;
    s.lastWheelTorque=tauWheel;
end
s.t=s.t+dtM;
maxBuffer=ceil(p.sensors.delay/dtM)+3;
if size(s.measurementBuffer,1)>maxBuffer
    s.measurementBuffer=s.measurementBuffer(end-maxBuffer+1:end,:);
end
absSpeed=s.thetaDot+s.phiDot;
info=struct();
info.t=s.t; info.theta=s.theta; info.thetaDeg=rad2deg(s.theta);
info.thetaDot=s.thetaDot; info.phi=s.phi; info.phiDot=s.phiDot;
info.wheelAbsoluteSpeed=absSpeed; info.alphaWheel=s.theta+s.phi;
info.torqueRef=s.lastTorqueRef; info.torqueActual=s.lastWheelTorque;
info.motorTorque=s.lastMotorTorque; info.id=s.id; info.iq=s.iq;
info.currentMagnitude=hypot(s.id,s.iq); info.vd=s.vd; info.vq=s.vq;
info.voltageMagnitude=hypot(s.vd,s.vq); info.thetaE=s.thetaE;
info.wheelMomentum=p.mechanics.Jw*absSpeed;
info.speedSaturated=s.speedSaturated || abs(p.motor.gearRatio*s.phiDot)>=p.motor.omegaMax*p.limits.wheelSpeedWarningFraction;
info.currentSaturated=s.currentSaturated; info.voltageSaturated=s.voltageSaturated;
info.disturbanceTorque=tauDist;
out=info;
end
