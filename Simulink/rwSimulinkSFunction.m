function rwSimulinkSFunction(block)
% Level-2 MATLAB S-function plant block for Simulink/ReactionWheel_DIA42.slx.
% Input Port 1 (1x1): tauRef (N m) torque command from Simulink controller blocks.
% Output Port 1 (3x1): [estTheta; estThetaDot; estPhiDot] (rad, rad/s, rad/s).
% Output Port 2 (5x1): [thetaDeg; wheelRPM; torque_mNm; current_A; pwmPct].
setup(block);
end

function setup(block)
p = evalin('base', 'RW_PARAMS');
block.NumDialogPrms = 0;

block.NumInputPorts = 1;
block.InputPort(1).Dimensions = 1;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = false;
block.InputPort(1).SamplingMode = 'Sample';

block.NumOutputPorts = 2;
block.OutputPort(1).Dimensions = 3;
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';
block.OutputPort(1).SamplingMode = 'Sample';

block.OutputPort(2).Dimensions = 5;
block.OutputPort(2).DatatypeID = 0;
block.OutputPort(2).Complexity = 'Real';
block.OutputPort(2).SamplingMode = 'Sample';

block.SampleTimes = [p.sim.Ts 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup', @DoPostPropSetup);
block.RegBlockMethod('InitializeConditions', @InitializeConditions);
block.RegBlockMethod('Outputs', @Outputs);
block.RegBlockMethod('Update', @Update);
end

function DoPostPropSetup(block)
block.NumDworks = 1;
block.Dwork(1).Name = 'rwState';
block.Dwork(1).Dimensions = 15;
block.Dwork(1).DatatypeID = 0;
block.Dwork(1).Complexity = 'Real';
block.Dwork(1).UsedAsDiscState = true;
end

function InitializeConditions(block)
p = evalin('base', 'RW_PARAMS');
block.Dwork(1).Data = [p.initial.theta; p.initial.thetaDot; 0; p.initial.phi; p.initial.phiDot; ...
    0; p.initial.theta; p.initial.thetaDot; p.initial.phiDot; 0; 0; 0; 0; 0; 0];
end

function Outputs(block)
v = block.Dwork(1).Data;
% Port 1: Measured states [estTheta; estThetaDot; estPhiDot]
block.OutputPort(1).Data = [v(7); v(8); v(9)];
% Port 2: Telemetry [thetaDeg; wheelRPM; torque_mNm; current_A; pwmPct]
block.OutputPort(2).Data = [rad2deg(v(1)); v(5) * 60 / (2 * pi); 1000 * v(15); v(10); 100 * v(13)];
end

function Update(block)
p = evalin('base', 'RW_PARAMS');
cfg = evalin('base', 'RW_SIM_CFG');
cfg.mode = 'Manual';
cfg.manualTorque = block.InputPort(1).Data(1);

v = block.Dwork(1).Data;
s = struct('t', block.CurrentTime, 'theta', v(1), 'thetaDot', v(2), 'thetaDDot', v(3), ...
    'phi', v(4), 'phiDot', v(5), 'pidIntegral', v(6), ...
    'estTheta', v(7), 'estThetaDot', v(8), 'estPhiDot', v(9), ...
    'drvCurrent', v(10), 'drvDir', v(11), 'drvDeadTimer', v(12), ...
    'pwmDuty', v(13), 'pwmCount', round(v(13)*255), 'voltage', 0, ...
    'lastTorqueRef', v(14), 'lastWheelTorque', v(15), ...
    'currentSaturated', false, 'voltageSaturated', false, 'speedSaturated', false);

[s, ~] = simulateStep(s, p, cfg);
block.Dwork(1).Data = [s.theta; s.thetaDot; s.thetaDDot; s.phi; s.phiDot; s.pidIntegral; ...
    s.estTheta; s.estThetaDot; s.estPhiDot; s.drvCurrent; s.drvDir; s.drvDeadTimer; ...
    s.pwmDuty; s.lastTorqueRef; s.lastWheelTorque];
end
