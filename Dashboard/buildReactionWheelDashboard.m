function app = buildReactionWheelDashboard(p,cfg)
% BUILDREACTIONWHEELDASHBOARD Interactive MATLAB UI for the integrated simulator.
% Start/Pause/Resume/Stop/Reset/Step operate on the same simulationStep engine
% used by runSimulation.m and the generated Simulink S-function.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(genpath(root));
if nargin<1 || isempty(p), p=defaultParameters(); end
if nargin<2 || isempty(cfg), cfg=defaultSimulationConfig(p); end
validateParameters(p);
if isempty(cfg.fis), cfg.fis=buildMamdaniFIS(p); end

fig=uifigure('Name','Reaction Wheel Corner-Balancing Robot','Position',[70 60 1450 900]);
fig.CloseRequestFcn=@onClose;
tabs=uitabgroup(fig,'Position',[10 10 1430 880]);
simTab=uitab(tabs,'Title','Simulation');
settingsTab=uitab(tabs,'Title','Parameters & Control');
testTab=uitab(tabs,'Title','Validation & Export');

% --- Simulation tab layout ---
rootGrid=uigridlayout(simTab,[4 2]);
rootGrid.RowHeight={42,255,34,'1x'}; rootGrid.ColumnWidth={'1x','1x'};
buttonGrid=uigridlayout(rootGrid,[1 9]); buttonGrid.Layout.Row=1; buttonGrid.Layout.Column=[1 2];
buttonGrid.ColumnWidth=repmat({'1x'},1,9); buttonGrid.Padding=[2 2 2 2];
btnStart=uibutton(buttonGrid,'push','Text','Start','ButtonPushedFcn',@onStart);
btnPause=uibutton(buttonGrid,'push','Text','Pause','ButtonPushedFcn',@onPause);
btnResume=uibutton(buttonGrid,'push','Text','Resume','ButtonPushedFcn',@onResume);
btnStop=uibutton(buttonGrid,'push','Text','Stop','ButtonPushedFcn',@onStop);
btnReset=uibutton(buttonGrid,'push','Text','Reset','ButtonPushedFcn',@onReset);
btnStep=uibutton(buttonGrid,'push','Text','Single Step','ButtonPushedFcn',@onStep);
btnCompare=uibutton(buttonGrid,'push','Text','Compare Fuzzy / PID','ButtonPushedFcn',@onCompare);
btnExport=uibutton(buttonGrid,'push','Text','Export Results','ButtonPushedFcn',@onExport);
btnClearPlots=uibutton(buttonGrid,'push','Text','Clear Plots','ButtonPushedFcn',@onClearPlots);

animPanel=uipanel(rootGrid,'Title','Physical 2D mechanism'); animPanel.Layout.Row=2; animPanel.Layout.Column=1;
animGrid=uigridlayout(animPanel,[1 1]); axRobot=uiaxes(animGrid); axRobot.Layout.Row=1; axRobot.Layout.Column=1;
robot=initializeRobotAxes(axRobot,p);

metricsPanel=uipanel(rootGrid,'Title','Live telemetry and limits'); metricsPanel.Layout.Row=2; metricsPanel.Layout.Column=2;
metricGrid=uigridlayout(metricsPanel,[5 2]); metricGrid.RowHeight={30,30,30,30,30};
metricGrid.ColumnWidth={'1x','1x'};
metricLabels={ 'Body angle: 0 deg','Body rate: 0 rad/s','Wheel relative speed: 0 rad/s', ...
    'Wheel absolute speed: 0 rad/s','Motor torque: 0 N m','Motor current: 0 A', ...
    'Motor voltage: 0 V','Wheel momentum: 0 N m s','Saturation: none','Status: Ready'};
for k=1:10
    h=uialabel(metricGrid,'Text',metricLabels{k},'FontSize',11);
    h.Layout.Row=ceil(k/2); h.Layout.Column=mod(k-1,2)+1;
    telemetryLabels(k)=h; %#ok<AGROW>
end

plotGrid=uigridlayout(rootGrid,[3 2]); plotGrid.Layout.Row=4; plotGrid.Layout.Column=[1 2];
plotGrid.RowHeight={'1x','1x','1x'}; plotGrid.ColumnWidth={'1x','1x'};
axTheta=uiaxes(plotGrid); axTheta.Layout.Row=1; axTheta.Layout.Column=1; title(axTheta,'Body angle'); ylabel(axTheta,'deg'); xlabel(axTheta,'Time (s)'); grid(axTheta,'on');
axBodyRate=uiaxes(plotGrid); axBodyRate.Layout.Row=1; axBodyRate.Layout.Column=2; title(axBodyRate,'Body angular velocity'); ylabel(axBodyRate,'rad/s'); xlabel(axBodyRate,'Time (s)'); grid(axBodyRate,'on');
axWheel=uiaxes(plotGrid); axWheel.Layout.Row=2; axWheel.Layout.Column=1; title(axWheel,'Wheel speeds'); ylabel(axWheel,'rad/s'); xlabel(axWheel,'Time (s)'); grid(axWheel,'on');
axTorque=uiaxes(plotGrid); axTorque.Layout.Row=2; axTorque.Layout.Column=2; title(axTorque,'Torque reference and delivered torque'); ylabel(axTorque,'N m'); xlabel(axTorque,'Time (s)'); grid(axTorque,'on');
axCurrent=uiaxes(plotGrid); axCurrent.Layout.Row=3; axCurrent.Layout.Column=1; title(axCurrent,'PMSM dq currents'); ylabel(axCurrent,'A'); xlabel(axCurrent,'Time (s)'); grid(axCurrent,'on');
axVoltage=uiaxes(plotGrid); axVoltage.Layout.Row=3; axVoltage.Layout.Column=2; title(axVoltage,'PMSM dq voltages'); ylabel(axVoltage,'V'); xlabel(axVoltage,'Time (s)'); grid(axVoltage,'on');
plotControlGrid=uigridlayout(rootGrid,[1 6]); plotControlGrid.Layout.Row=3; plotControlGrid.Layout.Column=[1 2];
plotControlGrid.ColumnWidth=repmat({'1x'},1,6);
plotVisibility=struct();
plotVisibility.theta=uicheckbox(plotControlGrid,'Text','Angle','Value',true,'ValueChangedFcn',@(src,~)setPlotVisible(axTheta,src.Value));
plotVisibility.bodyRate=uicheckbox(plotControlGrid,'Text','Body rate','Value',true,'ValueChangedFcn',@(src,~)setPlotVisible(axBodyRate,src.Value));
plotVisibility.wheel=uicheckbox(plotControlGrid,'Text','Wheel speeds','Value',true,'ValueChangedFcn',@(src,~)setPlotVisible(axWheel,src.Value));
plotVisibility.torque=uicheckbox(plotControlGrid,'Text','Torque','Value',true,'ValueChangedFcn',@(src,~)setPlotVisible(axTorque,src.Value));
plotVisibility.current=uicheckbox(plotControlGrid,'Text','Currents','Value',true,'ValueChangedFcn',@(src,~)setPlotVisible(axCurrent,src.Value));
plotVisibility.voltage=uicheckbox(plotControlGrid,'Text','Voltages','Value',true,'ValueChangedFcn',@(src,~)setPlotVisible(axVoltage,src.Value));
L.theta=plot(axTheta,nan,nan,'LineWidth',1.4); L.bodyRate=plot(axBodyRate,nan,nan,'LineWidth',1.2);
hold(axWheel,'on'); L.phiDot=plot(axWheel,nan,nan,'LineWidth',1.2); L.absSpeed=plot(axWheel,nan,nan,'LineWidth',1.2); legend(axWheel,{'Relative','Absolute'},'Location','best'); hold(axWheel,'off');
hold(axTorque,'on'); L.tauRef=plot(axTorque,nan,nan,'LineWidth',1.2); L.tau=plot(axTorque,nan,nan,'LineWidth',1.2); legend(axTorque,{'Reference','Actual'},'Location','best'); hold(axTorque,'off');
hold(axCurrent,'on'); L.id=plot(axCurrent,nan,nan,'LineWidth',1.1); L.iq=plot(axCurrent,nan,nan,'LineWidth',1.1); legend(axCurrent,{'i_d','i_q'},'Location','best'); hold(axCurrent,'off');
hold(axVoltage,'on'); L.vd=plot(axVoltage,nan,nan,'LineWidth',1.1); L.vq=plot(axVoltage,nan,nan,'LineWidth',1.1); legend(axVoltage,{'v_d','v_q'},'Location','best'); hold(axVoltage,'off');

% --- Settings tab ---
settingsGrid=uigridlayout(settingsTab,[22 4]);
settingsGrid.ColumnWidth={155,'1x',155,'1x'};
settingsGrid.RowHeight=repmat({34},1,22); settingsGrid.Padding=[12 12 12 12];
F=struct();
addlabel(settingsGrid,1,1,'Controller mode');
F.mode=uidropdown(settingsGrid,'Items',{'Open Loop','Manual Torque Control','Fuzzy PD Control','PID Control','LQR Control'},'Value',cfg.mode);
F.mode.Layout.Row=1; F.mode.Layout.Column=2;
addlabel(settingsGrid,1,3,'Use PMSM FOC');
F.useFOC=uicheckbox(settingsGrid,'Text','Enabled','Value',cfg.useFOC); F.useFOC.Layout.Row=1; F.useFOC.Layout.Column=4;
F.duration=addfield(settingsGrid,2,1,2,3,'Duration (s)',cfg.Tstop);
F.speed=addfield(settingsGrid,2,3,4,4,'Playback speed',1);
F.speed.Limits=[0.25 4];
F.theta0=addfield(settingsGrid,3,1,2,3,'Initial body angle (deg)',rad2deg(p.initial.theta));
F.thetaDot0=addfield(settingsGrid,3,3,4,4,'Initial body rate (rad/s)',p.initial.thetaDot);
F.phi0=addfield(settingsGrid,4,1,2,3,'Initial relative wheel angle (deg)',rad2deg(p.initial.phi));
F.phiDot0=addfield(settingsGrid,4,3,4,4,'Initial wheel rate (rad/s)',p.initial.phiDot);
F.M=addfield(settingsGrid,5,1,2,3,'Total mass M (kg)',p.mechanics.M);
F.l=addfield(settingsGrid,5,3,4,4,'COM distance l (m)',p.mechanics.l);
F.J0=addfield(settingsGrid,6,1,2,3,'Locked inertia J0 (kg m^2)',p.mechanics.J0);
F.Jw=addfield(settingsGrid,6,3,4,4,'Wheel inertia Jw (kg m^2)',p.mechanics.Jw);
F.g=addfield(settingsGrid,7,1,2,3,'Gravity g (m/s^2)',p.mechanics.g);
F.bTheta=addfield(settingsGrid,7,3,4,4,'Pivot damping (N m s/rad)',p.mechanics.bTheta);
F.bWheel=addfield(settingsGrid,8,1,2,3,'Wheel damping (N m s/rad)',p.mechanics.bWheel);
F.Rs=addfield(settingsGrid,8,3,4,4,'Stator resistance Rs (ohm)',p.motor.Rs);
F.Ld=addfield(settingsGrid,9,1,2,3,'Ld (H)',p.motor.Ld);
F.Lq=addfield(settingsGrid,9,3,4,4,'Lq (H)',p.motor.Lq);
F.psiF=addfield(settingsGrid,10,1,2,3,'Flux linkage psi_f (Wb)',p.motor.psiF);
F.polePairs=addfield(settingsGrid,10,3,4,4,'Pole pairs',p.motor.polePairs);
F.Vdc=addfield(settingsGrid,11,1,2,3,'DC bus Vdc (V)',p.motor.Vdc);
F.Imax=addfield(settingsGrid,11,3,4,4,'Maximum current (A)',p.motor.Imax);
F.Tmax=addfield(settingsGrid,12,1,2,3,'Motor torque limit (N m)',p.motor.Tmax);
F.omegaMax=addfield(settingsGrid,12,3,4,4,'Motor speed limit (rad/s)',p.motor.omegaMax);
F.Se=addfield(settingsGrid,13,1,2,3,'Fuzzy error scale Se',p.fuzzy.Se);
F.Sd=addfield(settingsGrid,13,3,4,4,'Fuzzy rate scale Sd',p.fuzzy.Sd);
F.Stau=addfield(settingsGrid,14,1,2,3,'Fuzzy torque scale (N m)',p.fuzzy.Stau);
F.manualTorque=addfield(settingsGrid,14,3,4,4,'Manual wheel torque (N m)',cfg.manualTorque);
F.manualTorque.ValueChangedFcn=@onManualTorqueChanged;
F.disturbance=addfield(settingsGrid,15,1,2,3,'Disturbance torque (N m)',p.disturbance.magnitude);
F.disturbanceStart=addfield(settingsGrid,15,3,4,4,'Disturbance start (s)',p.disturbance.startTime);
F.disturbanceDuration=addfield(settingsGrid,16,1,2,3,'Disturbance duration (s)',p.disturbance.duration);
F.sensorDelay=addfield(settingsGrid,16,3,4,4,'Sensor delay (s)',p.sensors.delay);
addlabel(settingsGrid,17,1,'Sensor noise');
F.noise=uicheckbox(settingsGrid,'Text','Enabled','Value',p.sensors.noiseEnabled); F.noise.Layout.Row=17; F.noise.Layout.Column=2;
addlabel(settingsGrid,17,3,'External disturbance');
F.disturbanceEnable=uicheckbox(settingsGrid,'Text','Enabled','Value',cfg.disturbanceEnabled); F.disturbanceEnable.Layout.Row=17; F.disturbanceEnable.Layout.Column=4;
addlabel(settingsGrid,18,1,'Parameter preset');
F.preset=uidropdown(settingsGrid,'Items',{'Default system','Low wheel inertia','High wheel inertia','High friction','Low motor torque','High motor torque','Custom configuration'},'Value','Default system'); F.preset.Layout.Row=18; F.preset.Layout.Column=2;
F.applyPreset=uibutton(settingsGrid,'push','Text','Apply preset','ButtonPushedFcn',@onPreset); F.applyPreset.Layout.Row=18; F.applyPreset.Layout.Column=3;
F.resetFuzzy=uibutton(settingsGrid,'push','Text','Restore fuzzy defaults','ButtonPushedFcn',@onFuzzyDefaults); F.resetFuzzy.Layout.Row=18; F.resetFuzzy.Layout.Column=4;
addlabel(settingsGrid,19,1,'Inverter model');
F.inverterMode=uidropdown(settingsGrid,'Items',{'averaged','switching'},'Value',p.motor.inverterMode);
F.inverterMode.Layout.Row=19; F.inverterMode.Layout.Column=2;
F.TsFOC=addfield(settingsGrid,20,1,2,3,'FOC sample time (s)',p.motor.TsFOC);
F.currentLoopBandwidth=addfield(settingsGrid,20,3,4,4,'Current-loop bandwidth (Hz)',p.motor.currentLoopBandwidth);
F.applySettings=uibutton(settingsGrid,'push','Text','Validate / Apply settings','ButtonPushedFcn',@onApplySettings);
F.mfWidthScale=addfield(settingsGrid,21,1,2,3,'Fuzzy MF width scale',p.fuzzy.mfWidthScale);
F.mfWidthScale.Limits=[0.65 1.50];
F.applySettings.Layout.Row=22; F.applySettings.Layout.Column=[1 2];
F.applyDisturbance=uibutton(settingsGrid,'push','Text','Apply disturbance settings','ButtonPushedFcn',@onApplyDisturbance);
F.applyDisturbance.Layout.Row=22; F.applyDisturbance.Layout.Column=[3 4];

% --- Validation/export tab ---
testGrid=uigridlayout(testTab,[8 2]); testGrid.RowHeight={42,42,42,42,42,42,42,'1x'}; testGrid.ColumnWidth={'1x','1x'};
uibutton(testGrid,'push','Text','Run all automated tests','ButtonPushedFcn',@onTests,'FontSize',14);
uibutton(testGrid,'push','Text','Build ReactionWheel_1D.slx','ButtonPushedFcn',@onBuildSimulink,'FontSize',14);
uibutton(testGrid,'push','Text','Plot fuzzy membership functions','ButtonPushedFcn',@onPlotMF);
uibutton(testGrid,'push','Text','Plot fuzzy control surface','ButtonPushedFcn',@onPlotSurface);
uibutton(testGrid,'push','Text','Show 49-rule table','ButtonPushedFcn',@onShowRules);
uibutton(testGrid,'push','Text','Save current configuration','ButtonPushedFcn',@onSaveConfig);
uibutton(testGrid,'push','Text','Open project README','ButtonPushedFcn',@onReadme);
infoArea=uitextarea(testGrid,'Editable','off','Value',{'Project ready.'; ...
    'All plotted signals are generated by the nonlinear plant and PMSM dq model.'; ...
    'Initial parameter values are illustrative, not measured hardware values.'});
infoArea.Layout.Row=7; infoArea.Layout.Column=[1 2];
btnRobust=uibutton(testGrid,'push','Text','Run 10-experiment robustness suite','ButtonPushedFcn',@onRobustness);
btnRobust.Layout.Row=8; btnRobust.Layout.Column=[1 2];

% State, timer and live history.
simState=initializeSimulationState(p);
history=emptyHistory(); history=appendHistory(history,initialTelemetry(simState,p));
timerObj=timer('ExecutionMode','fixedRate','Period',0.02,'BusyMode','drop','TimerFcn',@onTick);
updatePlots(); updateRobot(robot,simState,p);
app=struct('Figure',fig,'Timer',timerObj,'Parameters',p,'Config',cfg); fig.UserData=app;

    function onApplySettings(~,~)
        try
            readSettings(); validateParameters(p);
            cfg.mode=F.mode.Value; cfg.useFOC=F.useFOC.Value;
            cfg.Tstop=p.sim.Tstop;
            cfg.manualTorque=F.manualTorque.Value;
            cfg.disturbanceEnabled=F.disturbanceEnable.Value;
            cfg.disturbanceMagnitude=p.disturbance.magnitude;
            cfg.disturbanceStart=p.disturbance.startTime;
            cfg.disturbanceDuration=p.disturbance.duration;
            cfg.fis=buildMamdaniFIS(p);
            infoArea.Value={'Settings validated and applied.'; ...
                sprintf('J0-Jw = %.6g kg m^2',p.mechanics.J0-p.mechanics.Jw); ...
                sprintf('SPMSM Kt = %.4f N m/A',motorParameters(p).Kt)};
        catch ME
            uialert(fig,ME.message,'Invalid settings');
        end
    end

    function readSettings()
        p.initial.theta=deg2rad(F.theta0.Value); p.initial.thetaDot=F.thetaDot0.Value;
        p.initial.phi=deg2rad(F.phi0.Value); p.initial.phiDot=F.phiDot0.Value;
        p.mechanics.M=F.M.Value; p.mechanics.l=F.l.Value; p.mechanics.J0=F.J0.Value;
        p.mechanics.Jw=F.Jw.Value; p.mechanics.g=F.g.Value;
        p.mechanics.bTheta=F.bTheta.Value; p.mechanics.bWheel=F.bWheel.Value;
        p.motor.Rs=F.Rs.Value; p.motor.Ld=F.Ld.Value; p.motor.Lq=F.Lq.Value;
        p.motor.psiF=F.psiF.Value; p.motor.polePairs=round(F.polePairs.Value);
        p.motor.Vdc=F.Vdc.Value; p.motor.Vmax=p.motor.Vdc/sqrt(3);
        p.motor.Imax=F.Imax.Value; p.motor.Tmax=F.Tmax.Value; p.motor.omegaMax=F.omegaMax.Value;
        p.motor.inverterMode=F.inverterMode.Value; p.motor.TsFOC=F.TsFOC.Value;
        p.motor.currentLoopBandwidth=F.currentLoopBandwidth.Value;
        p.fuzzy.Se=F.Se.Value; p.fuzzy.Sd=F.Sd.Value; p.fuzzy.Stau=F.Stau.Value;
        p.fuzzy.mfWidthScale=F.mfWidthScale.Value;
        p.sim.Tstop=F.duration.Value; cfg.Tstop=F.duration.Value;
        p.disturbance.magnitude=F.disturbance.Value; p.disturbance.startTime=F.disturbanceStart.Value;
        p.disturbance.duration=F.disturbanceDuration.Value; p.sensors.delay=F.sensorDelay.Value;
        p.sensors.noiseEnabled=F.noise.Value;
    end

    function onManualTorqueChanged(src,~)
        cfg.manualTorque=src.Value;
    end

    function onApplyDisturbance(~,~)
        try
            readSettings(); validateParameters(p);
            cfg.disturbanceEnabled=true; F.disturbanceEnable.Value=true;
            cfg.disturbanceMagnitude=p.disturbance.magnitude;
            cfg.disturbanceStart=p.disturbance.startTime;
            cfg.disturbanceDuration=p.disturbance.duration;
            infoArea.Value={'Disturbance enabled for the next/current simulation.'; ...
                sprintf('Magnitude: %.4g N m',cfg.disturbanceMagnitude); ...
                sprintf('Start: %.4g s | Duration: %.4g s',cfg.disturbanceStart,cfg.disturbanceDuration)};
        catch ME
            uialert(fig,ME.message,'Disturbance settings');
        end
    end

    function onClearPlots(~,~)
        history=emptyHistory();
        current=initialTelemetry(simState,p); current.t=simState.t;
        history=appendHistory(history,current);
        updatePlots();
        infoArea.Value={'Live plots cleared.';'The running simulation state was not reset.'};
    end

    function onStart(~,~)
        try
            readSettings(); validateParameters(p);
            cfg.mode=F.mode.Value; cfg.useFOC=F.useFOC.Value; cfg.Tstop=F.duration.Value;
            cfg.manualTorque=F.manualTorque.Value;
            cfg.disturbanceEnabled=F.disturbanceEnable.Value;
            cfg.disturbanceMagnitude=p.disturbance.magnitude;
            cfg.disturbanceStart=p.disturbance.startTime; cfg.disturbanceDuration=p.disturbance.duration;
            cfg.fis=buildMamdaniFIS(p);
            if p.sensors.noiseEnabled, rng(p.sensors.randomSeed); end
            simState=initializeSimulationState(p); history=emptyHistory();
            history=appendHistory(history,initialTelemetry(simState,p));
            updatePlots(); updateRobot(robot,simState,p); setStatus('Running');
            start(timerObj);
        catch ME
            uialert(fig,ME.message,'Cannot start simulation');
        end
    end

    function onPause(~,~)
        if strcmp(timerObj.Running,'on'), stop(timerObj); setStatus('Paused'); end
    end
    function onResume(~,~)
        if strcmp(timerObj.Running,'off') && simState.t<cfg.Tstop
            start(timerObj); setStatus('Running');
        end
    end
    function onStop(~,~)
        if strcmp(timerObj.Running,'on'), stop(timerObj); end
        setStatus('Stopped');
    end
    function onReset(~,~)
        if strcmp(timerObj.Running,'on'), stop(timerObj); end
        simState=initializeSimulationState(p); history=emptyHistory();
        history=appendHistory(history,initialTelemetry(simState,p));
        updatePlots(); updateRobot(robot,simState,p); setStatus('Reset');
    end
    function onStep(~,~)
        if strcmp(timerObj.Running,'on'), return; end
        if simState.t<cfg.Tstop
            [simState,o]=simulationStep(simState,p,cfg); history=appendHistory(history,o);
            updatePlots(); updateRobot(robot,simState,p);
            if simState.t>=cfg.Tstop, setStatus('Complete'); end
        end
    end
    function onTick(~,~)
        n=max(1,round(20*F.speed.Value));
        for ii=1:n
            if simState.t>=cfg.Tstop, break; end
            [simState,o]=simulationStep(simState,p,cfg);
            history=appendHistory(history,o);
        end
        updatePlots(); updateRobot(robot,simState,p);
        if simState.t>=cfg.Tstop
            stop(timerObj); setStatus('Complete');
            try
                m=computeMetrics(history,p);
                infoArea.Value={sprintf('Simulation complete at %.3f s.',simState.t); ...
                    sprintf('Settling: %s | Rise: %s',metricText(m.SettlingTime,'s'),metricText(m.RiseTime,'s')); ...
                    sprintf('Overshoot: %s | Steady-state abs. error: %.4g deg',metricText(m.Overshoot,'%'),m.SteadyStateError); ...
                    sprintf('Maximum angle: %.3f deg | RMS error: %.3f deg',m.MaximumBodyAngle,rad2deg(m.RMSBodyError)); ...
                    sprintf('IAE %.5g | ISE %.5g | ITAE %.5g',m.IAE,m.ISE,m.ITAE); ...
                    sprintf('Max motor torque %.3f N m | current %.3f A',m.MaximumMotorTorque,m.MaximumMotorCurrent); ...
                    sprintf('Max motor speed %.2f rad/s | control effort %.5g',m.MaximumMotorRelativeSpeed,m.ControlEffort)};
            catch
            end
        end
    end
    function onCompare(~,~)
        try
            readSettings(); validateParameters(p); cfg0=defaultSimulationConfig(p);
            cfg0.useFOC=F.useFOC.Value; cfg0.Tstop=F.duration.Value;
            cfg0.disturbanceEnabled=F.disturbanceEnable.Value;
            cfg0.disturbanceMagnitude=F.disturbance.Value;
            cfg0.disturbanceStart=F.disturbanceStart.Value;
            cfg0.disturbanceDuration=F.disturbanceDuration.Value;
            cfg0.fis=buildMamdaniFIS(p);
            c1=cfg0; c1.mode='Fuzzy PD Control'; r1=runSimulation(p,c1);
            c2=cfg0; c2.mode='PID Control'; r2=runSimulation(p,c2);
            f=figure('Name','Fuzzy PD versus PID','Color','w');
            plot(r1.log.t,rad2deg(r1.log.theta),'LineWidth',1.5); hold on;
            plot(r2.log.t,rad2deg(r2.log.theta),'LineWidth',1.5); yline(0,'k:');
            xlabel('Time (s)'); ylabel('Body angle (deg)'); grid on;
            legend('Mamdani Fuzzy PD','PID','Reference');
            title('Same nonlinear plant, motor, limits and initial conditions');
            assignin('base','RW_FUZZY_PID_COMPARISON',struct('Fuzzy',r1,'PID',r2));
        catch ME
            uialert(fig,ME.message,'Controller comparison failed');
        end
    end
    function onExport(~,~)
        try
            if numel(history.t)<2, error('Run at least one simulation step before exporting.'); end
            result.log=history; result.parameters=p; result.config=cfg;
            if isfield(result.config,'fis'), result.config=rmfield(result.config,'fis'); end
            result.metrics=computeMetrics(history,p);
            outDir=fullfile(root,'Results','exportedData'); if ~exist(outDir,'dir'), mkdir(outDir); end
            stamp=datestr(now,'yyyymmdd_HHMMSS'); matFile=fullfile(outDir,['RW_Result_' stamp '.mat']);
            save(matFile,'result'); writetable(struct2table(history),fullfile(outDir,['RW_Result_' stamp '.csv']));
            metricFile=fullfile(root,'Results','performanceMetrics',['RW_Metrics_' stamp '.txt']);
            writeMetrics(metricFile,result.metrics);
            plotDir=fullfile(root,'Results','plots'); if ~exist(plotDir,'dir'), mkdir(plotDir); end
            exportgraphics(axTheta,fullfile(plotDir,['RW_Angle_' stamp '.png']),'Resolution',160);
            exportgraphics(axBodyRate,fullfile(plotDir,['RW_BodyRate_' stamp '.png']),'Resolution',160);
            exportgraphics(axWheel,fullfile(plotDir,['RW_WheelSpeeds_' stamp '.png']),'Resolution',160);
            exportgraphics(axTorque,fullfile(plotDir,['RW_Torque_' stamp '.png']),'Resolution',160);
            exportgraphics(axCurrent,fullfile(plotDir,['RW_Currents_' stamp '.png']),'Resolution',160);
            exportgraphics(axVoltage,fullfile(plotDir,['RW_Voltages_' stamp '.png']),'Resolution',160);
            uialert(fig,sprintf('Saved MAT/CSV, metrics and six PNG plots.\nData: %s',matFile),'Export complete');
        catch ME
            uialert(fig,ME.message,'Export failed');
        end
    end
    function onTests(~,~)
        try
            summary=runAllTests(); %#ok<NASGU>
            infoArea.Value={'All MATLAB acceptance tests passed.'; ...
                'See command-window output for individual test names.'};
            uialert(fig,'All project validation tests passed.','Validation');
        catch ME
            infoArea.Value={'A validation test failed.';ME.message; ...
                'Do not claim complete validation until the failure is resolved.'};
            uialert(fig,ME.message,'Validation failed');
        end
    end
    function onRobustness(~,~)
        try
            readSettings(); validateParameters(p); c=defaultSimulationConfig(p);
            c.useFOC=F.useFOC.Value; c.Tstop=F.duration.Value;
            c.disturbanceEnabled=F.disturbanceEnable.Value;
            c.disturbanceMagnitude=F.disturbance.Value;
            c.disturbanceStart=F.disturbanceStart.Value;
            c.disturbanceDuration=F.disturbanceDuration.Value;
            c.fis=buildMamdaniFIS(p);
            [suite,allResults]=runRobustnessSuite(p,c); %#ok<NASGU>
            infoArea.Value={'Robustness suite complete.'; ...
                sprintf('%d experiment rows saved.',height(suite)); ...
                'Inspect Results/exportedData for CSV and MAT outputs.'};
            uialert(fig,'The robustness suite ran. Check the saved table for each test outcome.','Robustness lab');
        catch ME
            uialert(fig,ME.message,'Robustness suite failed');
        end
    end
    function onBuildSimulink(~,~)
        try
            readSettings(); cfg.mode=F.mode.Value; cfg.useFOC=F.useFOC.Value;
            cfg.Tstop=F.duration.Value; cfg.manualTorque=F.manualTorque.Value;
            cfg.disturbanceEnabled=F.disturbanceEnable.Value;
            cfg.disturbanceMagnitude=p.disturbance.magnitude;
            cfg.disturbanceStart=p.disturbance.startTime; cfg.disturbanceDuration=p.disturbance.duration;
            cfg.fis=buildMamdaniFIS(p);
            modelPath=buildSimulinkModel(p,cfg);
            uialert(fig,['Created model: ' modelPath],'Simulink model');
        catch ME
            uialert(fig,ME.message,'Simulink build failed');
        end
    end
    function onPlotMF(~,~)
        try
            fis=buildMamdaniFIS(p);
            f=figure('Name','Fuzzy membership functions','Color','w');
            tiledlayout(f,3,1);
            nexttile; plot(fis.inputGrid,fis.inputMF','LineWidth',1.2); grid on; title('Angular error E'); legend(fis.labels,'Location','eastoutside');
            nexttile; plot(fis.inputGrid,fis.inputMF','LineWidth',1.2); grid on; title('Angular rate D');
            nexttile; plot(fis.outputGrid,fis.outputMF','LineWidth',1.2); grid on; title('Torque output U'); xlabel('Normalized universe');
        catch ME, uialert(fig,ME.message,'Fuzzy MF plot'); end
    end
    function onPlotSurface(~,~)
        try
            fis=buildMamdaniFIS(p); f=figure('Name','Mamdani Fuzzy PD control surface','Color','w');
            surf(fis.inputGrid,fis.inputGrid,fis.surface','EdgeColor','none');
            xlabel('E = Se e'); ylabel('D = Sd e-dot'); zlabel('U'); title('Mamdani Fuzzy PD centroid surface'); colorbar; grid on;
        catch ME, uialert(fig,ME.message,'Fuzzy surface'); end
    end
    function onShowRules(~,~)
        [rules,~,labels]=fuzzyRuleBase();
        names={'E NB','E NM','E NS','E ZE','E PS','E PM','E PB'};
        data=cell(7,7);
        for rr=1:7, for cc=1:7, data{rr,cc}=labels{rules(rr,cc)}; end, end
        f=uifigure('Name','49-rule Mamdani rule matrix','Position',[300 250 700 360]);
        uitable(f,'Data',data,'RowName',names,'ColumnName',labels,'Position',[20 20 660 300]);
    end
    function onSaveConfig(~,~)
        try
            readSettings(); validateParameters(p);
            assignin('base','RW_PARAMS',p); assignin('base','RW_CONFIG',cfg);
            save(fullfile(root,'Results','exportedData','last_configuration.mat'),'p','cfg');
            uialert(fig,'Configuration saved to Results/exportedData/last_configuration.mat','Saved');
        catch ME, uialert(fig,ME.message,'Save configuration'); end
    end
    function onReadme(~,~)
        readme=fullfile(root,'README.md');
        if ispc, winopen(readme); else, edit(readme); end
    end
    function onPreset(~,~)
        try
            [p,desc]=loadPreset(F.preset.Value,p); refreshFields();
            infoArea.Value={['Applied preset: ' F.preset.Value];desc; ...
                sprintf('M %.3g kg | l %.4g m | J0 %.4g | Jw %.4g kg m^2',p.mechanics.M,p.mechanics.l,p.mechanics.J0,p.mechanics.Jw); ...
                sprintf('bTheta %.4g | bWheel %.4g N m s/rad',p.mechanics.bTheta,p.mechanics.bWheel); ...
                sprintf('Imax %.3g A | Tmax %.3g N m | omegaMax %.3g rad/s',p.motor.Imax,p.motor.Tmax,p.motor.omegaMax)};
        catch ME, uialert(fig,ME.message,'Preset'); end
    end
    function onFuzzyDefaults(~,~)
        d=defaultParameters(); F.Se.Value=d.fuzzy.Se; F.Sd.Value=d.fuzzy.Sd; F.Stau.Value=d.fuzzy.Stau;
        F.mfWidthScale.Value=d.fuzzy.mfWidthScale; p.fuzzy=d.fuzzy; infoArea.Value={'Fuzzy scaling factors restored to defaults.'};
    end
    function refreshFields()
        F.M.Value=p.mechanics.M; F.l.Value=p.mechanics.l; F.J0.Value=p.mechanics.J0; F.Jw.Value=p.mechanics.Jw;
        F.g.Value=p.mechanics.g; F.bTheta.Value=p.mechanics.bTheta; F.bWheel.Value=p.mechanics.bWheel;
        F.Rs.Value=p.motor.Rs; F.Ld.Value=p.motor.Ld; F.Lq.Value=p.motor.Lq; F.psiF.Value=p.motor.psiF;
        F.polePairs.Value=p.motor.polePairs; F.Vdc.Value=p.motor.Vdc; F.Imax.Value=p.motor.Imax;
        F.Tmax.Value=p.motor.Tmax; F.omegaMax.Value=p.motor.omegaMax;
        F.inverterMode.Value=p.motor.inverterMode; F.TsFOC.Value=p.motor.TsFOC;
        F.currentLoopBandwidth.Value=p.motor.currentLoopBandwidth;
        F.Se.Value=p.fuzzy.Se; F.Sd.Value=p.fuzzy.Sd; F.Stau.Value=p.fuzzy.Stau;
        F.mfWidthScale.Value=p.fuzzy.mfWidthScale;
    end
    function updatePlots()
        tt=history.t;
        set(L.theta,'XData',tt,'YData',rad2deg(history.theta));
        set(L.bodyRate,'XData',tt,'YData',history.thetaDot);
        set(L.phiDot,'XData',tt,'YData',history.phiDot);
        set(L.absSpeed,'XData',tt,'YData',history.wheelAbsoluteSpeed);
        set(L.tauRef,'XData',tt,'YData',history.torqueRef);
        set(L.tau,'XData',tt,'YData',history.torqueActual);
        set(L.id,'XData',tt,'YData',history.id); set(L.iq,'XData',tt,'YData',history.iq);
        set(L.vd,'XData',tt,'YData',history.vd); set(L.vq,'XData',tt,'YData',history.vq);
        if ~isempty(tt)
            xlim(axTheta,[0 max(cfg.Tstop,tt(end))]);
            k=numel(tt);
            telemetryLabels(1).Text=sprintf('Body angle: %.2f deg',rad2deg(history.theta(k)));
            telemetryLabels(2).Text=sprintf('Body rate: %.3f rad/s',history.thetaDot(k));
            telemetryLabels(3).Text=sprintf('Wheel relative speed: %.2f rad/s',history.phiDot(k));
            telemetryLabels(4).Text=sprintf('Wheel absolute speed: %.2f rad/s',history.wheelAbsoluteSpeed(k));
            telemetryLabels(5).Text=sprintf('Motor torque: %.3f N m',history.motorTorque(k));
            telemetryLabels(6).Text=sprintf('Motor current: %.2f A',history.currentMagnitude(k));
            telemetryLabels(7).Text=sprintf('Motor voltage: %.2f V',history.voltageMagnitude(k));
            telemetryLabels(8).Text=sprintf('Wheel momentum: %.3f N m s',history.wheelMomentum(k));
            active={};
            if history.speedSaturated(k), active{end+1}='wheel speed'; end %#ok<AGROW>
            if history.currentSaturated(k), active{end+1}='current'; end %#ok<AGROW>
            if history.voltageSaturated(k), active{end+1}='voltage'; end %#ok<AGROW>
            if isempty(active), satText='none'; else, satText=strjoin(active,', '); end
            telemetryLabels(9).Text=['Saturation: ' satText];
        end
        drawnow limitrate;
    end
    function setPlotVisible(ax,isVisible)
        if isVisible, ax.Visible='on'; else, ax.Visible='off'; end
    end
    function setStatus(txt)
        telemetryLabels(10).Text=['Status: ' txt];
    end
    function onClose(~,~)
        try, if strcmp(timerObj.Running,'on'), stop(timerObj); end; delete(timerObj); catch, end
        delete(fig);
    end
end

function addlabel(grid,r,c,txt)
h=uialabel(grid,'Text',txt); h.Layout.Row=r; h.Layout.Column=c;
end
function h=addfield(grid,r,c1,c2,c3,labelText,value)
addlabel(grid,r,c1,labelText);
h=uieditfield(grid,'numeric','Value',value); h.Layout.Row=r; h.Layout.Column=c2;
end
function h=initializeRobotAxes(ax,p)
cla(ax); hold(ax,'on');
plot(ax,[-0.28 0.62],[0 0],'k-','LineWidth',1.8);
plot(ax,[0 0],[-0.04 0.62],'k--','LineWidth',1.0);
s=p.geometry.sideLength;
v=[0 0; s/sqrt(2) s/sqrt(2); 0 sqrt(2)*s; -s/sqrt(2) s/sqrt(2)];
h.body=patch(ax,v(:,1),v(:,2),[0.78 0.84 0.90],'FaceAlpha',0.45,'LineWidth',2);
ang=linspace(0,2*pi,80); r=0.25*s; c=[0 sqrt(2)*s/2];
h.wheel=line(ax,c(1)+r*cos(ang),c(2)+r*sin(ang),'Color',[0.1 0.25 0.65],'LineWidth',2);
h.spoke=line(ax,[c(1) c(1)],[c(2) c(2)+r],'Color',[0.8 0.1 0.1],'LineWidth',2);
h.motor=plot(ax,c(1),c(2),'ks','MarkerFaceColor',[0.85 0.65 0.1],'MarkerSize',7);
h.com=plot(ax,c(1),c(2),'ro','MarkerFaceColor','r','MarkerSize',5);
h.pivot=plot(ax,0,0,'ko','MarkerFaceColor','k','MarkerSize',7);
h.gravity=quiver(ax,c(1),c(2),0,-0.08,0,'Color',[0.1 0.55 0.1],'LineWidth',1.5,'MaxHeadSize',2);
h.torque=quiver(ax,c(1),c(2),0.08,0,0,'Color',[0.8 0.1 0.1],'LineWidth',1.5,'MaxHeadSize',2);
h.reaction=quiver(ax,c(1),c(2)-0.035,-0.08,0,0,'Color',[0.55 0.1 0.65],'LineWidth',1.5,'MaxHeadSize',2);
h.angle=text(ax,0.18,0.05,'theta = 0 deg','FontSize',10);
h.info=text(ax,-0.25,0.55,'phi = 0 deg','FontSize',9);
axis(ax,'equal'); xlim(ax,[-0.28 0.62]); ylim(ax,[-0.05 0.62]); grid(ax,'on');
xlabel(ax,'x (m)'); ylabel(ax,'y (m)'); title(ax,'Corner pivot, square body, internal wheel and motor');
hold(ax,'off');
end
function updateRobot(h,s,p)
side=p.geometry.sideLength;
v=[0 0; side/sqrt(2) side/sqrt(2); 0 sqrt(2)*side; -side/sqrt(2) side/sqrt(2)];
vg=rotateCW(v,s.theta); set(h.body,'XData',vg(:,1),'YData',vg(:,2));
cLocal=[0 sqrt(2)*side/2]; c=rotateCW(cLocal,s.theta);
r=0.25*side; a=linspace(0,2*pi,80);
set(h.wheel,'XData',c(1)+r*cos(a),'YData',c(2)+r*sin(a));
alphaWheel=s.theta+s.phi;
% alphaWheel is clockwise from the vertical reference.
spokeEnd=c+r*[sin(alphaWheel) cos(alphaWheel)];
set(h.spoke,'XData',[c(1) spokeEnd(1)],'YData',[c(2) spokeEnd(2)]);
set(h.motor,'XData',c(1),'YData',c(2)); set(h.com,'XData',c(1),'YData',c(2));
set(h.gravity,'XData',c(1),'YData',c(2),'UData',0,'VData',-0.08);
torqueDirection=sign(s.lastWheelTorque); if torqueDirection==0, torqueDirection=1; end
set(h.torque,'XData',c(1)+0.04,'YData',c(2),'UData',0.07*torqueDirection,'VData',0);
set(h.reaction,'XData',c(1),'YData',c(2)-0.035,'UData',-0.07*torqueDirection,'VData',0);
set(h.angle,'Position',[0.20 0.04 0],'String',sprintf('theta = %.2f deg',rad2deg(s.theta)));
set(h.info,'Position',[-0.25 0.55 0],'String',sprintf('phi = %.2f deg | tau = %.2f N m',rad2deg(s.phi),s.lastWheelTorque));
drawnow limitrate;
end
function pts=rotateCW(pts,theta)
R=[cos(theta) sin(theta);-sin(theta) cos(theta)]; pts=(R*pts')';
end
function h=emptyHistory()
names={'t','theta','thetaDot','phi','phiDot','wheelAbsoluteSpeed','torqueRef','torqueActual', ...
    'motorTorque','id','iq','currentMagnitude','vd','vq','voltageMagnitude','wheelMomentum', ...
    'speedSaturated','currentSaturated','voltageSaturated','disturbanceTorque'};
for k=1:numel(names), h.(names{k})=[]; end
end
function h=appendHistory(h,o)
n=fieldnames(h); for k=1:numel(n), name=n{k}; h.(name)(end+1,1)=o.(name); end
end
function o=initialTelemetry(s,p)
o=struct('t',0,'theta',s.theta,'thetaDot',s.thetaDot,'phi',s.phi,'phiDot',s.phiDot, ...
    'wheelAbsoluteSpeed',s.thetaDot+s.phiDot,'torqueRef',0,'torqueActual',0,'motorTorque',0, ...
    'id',s.id,'iq',s.iq,'currentMagnitude',hypot(s.id,s.iq),'vd',0,'vq',0,'voltageMagnitude',0, ...
    'wheelMomentum',p.mechanics.Jw*(s.thetaDot+s.phiDot),'speedSaturated',false, ...
    'currentSaturated',false,'voltageSaturated',false,'disturbanceTorque',0);
end
function txt=metricText(x,unit)
if isfinite(x), txt=sprintf('%.4g %s',x,unit); else, txt='not reached / undefined'; end
end
function writeMetrics(path,m)
f=fopen(path,'w'); if f<0, error('Cannot create metrics file.'); end
c=onCleanup(@()fclose(f)); %#ok<NASGU>
n=fieldnames(m);
for k=1:numel(n)
    v=m.(n{k});
    if isstruct(v), continue; end
    if isnumeric(v)&&isscalar(v), fprintf(f,'%s: %.10g\n',n{k},v); else, fprintf(f,'%s: %s\n',n{k},mat2str(v)); end
end
end
