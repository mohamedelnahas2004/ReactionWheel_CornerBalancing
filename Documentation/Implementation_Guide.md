# MATLAB implementation guide — from first launch to experiments

This guide assumes the project folder has been extracted to a normal writable folder, for example `C:\Users\YourName\Documents\ReactionWheel_CornerBalancing`.

## Step 1 — Check MATLAB and available products

1. Start MATLAB R2023b or newer.
2. Set the Current Folder to `ReactionWheel_CornerBalancing`.
3. Run:

```matlab
addpath(genpath(pwd))
report = checkRequirements();
disp(report.release)
disp(report.availability)
```

The requirements checker reports MATLAB release, product installation and license tests. MATLAB is required. Simulink is required only for the `.slx` build. Fuzzy Logic Toolbox is optional because this project includes a custom Mamdani inference engine and a legacy `.fis` file. Control System Toolbox is optional and only needed for the LQR benchmark. Simscape Electrical is not used by the current dq model.

The authoring container did not have MATLAB or GNU Octave, and did not have access to the MATLAB installation on your PC. Therefore the checks above must be run locally; this package does not claim a MATLAB test pass.

## Step 2 — Extract and add the project folders

Extract the archive without changing the directory names. Then run:

```matlab
cd('C:\Users\YourName\Documents\ReactionWheel_CornerBalancing')
addpath(genpath(pwd))
```

The `genpath` command adds `Parameters`, `Models`, `Controllers`, `Simulation`, `Dashboard`, `Simulink` and `Tests` to the MATLAB path. The `Results` subfolders are created in advance for exports.

## Step 3 — Initialize and edit parameters

Load the documented illustrative defaults:

```matlab
p = initializeParameters();
validateParameters(p)
cfg = defaultSimulationConfig(p);
```

Important defaults include `M=3 kg`, `l=0.141421 m`, `J0=0.08 kg m^2`, `Jw=0.01 kg m^2`, `Vdc=96 V`, `Imax=8 A`, `Tmax=1.8 N m`, `TsMechanical=1 ms` and `TsFOC=0.1 ms`. These are **illustrative values, not measurements**. Before using the model for a real robot, measure mass, center of mass, locked-frame inertia, wheel inertia, winding resistance/inductances, flux linkage, pole pairs, current/voltage/speed limits and friction.

The validator enforces `J0>Jw>0`, positive motor constants and limits, a positive sample-time ratio, and the switching-inverter sampling requirement. The default gear ratio is 1. For an optional gearbox, this project's ratio is motor speed divided by wheel speed; reflected inertia must be included in the identified mechanical inertias.

## Step 4 — Validate the mechanical model first

Run:

```matlab
runAllTests()
openLoop = runOpenLoop(p);
figure
plot(openLoop.log.t, rad2deg(openLoop.log.theta), 'LineWidth', 1.4)
xlabel('Time (s)'); ylabel('Body angle (deg)'); grid on
```

The open-loop case starts from the default 6-degree displacement and uses zero motor torque. The upright equilibrium is an inverted equilibrium: the small-angle linearization has a positive real eigenvalue. Starting exactly at `[theta, thetaDot, phiDot]=[0,0,0]` with zero disturbance should remain at equilibrium in the ideal numerical model.

The exact mechanical model is in `Models/reactionWheelMechanicalPlant.m`. The frictionless equations can be selected with `mode='ideal'`; the nonlinear model includes pivot and relative wheel-bearing damping.

## Step 5 — Build and inspect the Mamdani Fuzzy PD controller

Build the controller and inspect its exported FIS path:

```matlab
fis = buildMamdaniFIS(p);
fis.exportFile
```

The inputs are normalized angular error and angular-rate error. The output is normalized requested motor torque, scaled by `p.fuzzy.Stau`. The seven sets are NB, NM, NS, ZE, PS, PM and PB; there are 49 rules. The exact matrix is in `Controllers/Fuzzy_49_Rule_Matrix.csv`.

From the dashboard's **Validation & Export** tab, choose **Plot fuzzy membership functions**, **Plot fuzzy control surface** and **Show 49-rule table**. To inspect the file in the Fuzzy Logic Designer, open the MATLAB Apps tab, launch Fuzzy Logic Designer, and import `Controllers/Mamdani_Fuzzy_PD.fis`. This app requires Fuzzy Logic Toolbox; the controller itself does not.

Tune `Se`, `Sd`, `Stau` and `mfWidthScale` in the dashboard. `mfWidthScale` changes the support widths of the triangular/trapezoidal sets while keeping the normalized input domain covered. Re-run the baseline tests after changing the rule or membership configuration.

## Step 6 — Understand the PMSM and FOC path

The model's motor functions are:

- `Models/pmsmDQModel.m`: PMSM d/q electrical differential equations and electromagnetic torque.
- `Controllers/focController.m`: torque-to-`iq_ref`, `id_ref=0`, d/q PI loops, decoupling, voltage-vector limiting and anti-windup.
- `Controllers/abcTransforms.m` and `Models/clarkeParkTransforms.m`: inverse/forward current-coordinate transformations.

The dq electrical plant is integrated directly. For its current-sensor path, the model reconstructs three phase currents from the d/q values and transforms them back using Clarke/Park. This is a consistent transform/measurement architecture, but it is not a separate switching phase-current differential model.

The default averaged inverter limits the voltage vector to `Vdc/sqrt(3)`. The optional switching mode uses two-level switching and min-max common-mode injection. For the default 10 kHz carrier, set `TsFOC <= 5e-6 s` for at least 20 samples per carrier period. This mode is much slower and omits detailed switch losses, dead time and thermal effects.

For direct drive, FOC uses `theta_e=p*phi+theta0` and `omega_e=p*phi_dot`. Do not replace these with the absolute wheel angle/speed. The motor-relative speed limit is monitored using `phi_dot` (or `gearRatio*phi_dot` if a gearbox is used). Outward torque is inhibited at the configured 95% warning fraction.

## Step 7 — Generate and run the Simulink model

With Simulink licensed, run:

```matlab
p = initializeParameters();
cfg = defaultSimulationConfig(p);
cfg.mode = 'Fuzzy PD Control';
cfg.useFOC = true;
cfg.fis = buildMamdaniFIS(p);
modelFile = buildSimulinkModel(p,cfg)
sim('ReactionWheel_1D')
```

The builder creates `Simulink/ReactionWheel_1D.slx`. The generated top-level model contains one Level-2 MATLAB S-function (`rwSimulinkSFunction`) connected to a Scope and a To Workspace block. That S-function calls the same `simulationStep` engine as the MATLAB dashboard. This deliberately avoids separate copies of the mechanics, controller and motor equations.

**Important structural limitation:** the generated `.slx` is an integrated wrapper model, not yet a visible block-by-block layout of separate Fuzzy, PI, inverter, PMSM and mechanical subsystems. The conceptual signal path is documented in `Simulink_Architecture.md` and `Control_Architecture.svg`; the internal stages are MATLAB functions called by the S-function.

The S-function output vector order is listed in `Simulink_Architecture.md`. The To Workspace block saves `rw_simulink_out` in Structure With Time format.

## Step 8 — Launch the interactive dashboard

Run either:

```matlab
main
```

or launch directly after preparing `p` and `cfg`:

```matlab
app = buildReactionWheelDashboard(p,cfg);
```

`main` checks MATLAB products, initializes defaults, optionally runs tests and opens the dashboard. The dashboard has Simulation, Parameters & Control, and Validation & Export tabs.

## Step 9 — Run experiments without editing source files

In **Parameters & Control**:

1. Set the body angle/rate and the wheel-relative angle/rate initial conditions.
2. Change `M`, `l`, `J0`, `Jw`, gravity and damping.
3. Change PMSM values and motor current/torque/speed limits.
4. Select Open Loop, Manual Torque, Fuzzy PD, PID or LQR. LQR needs Control System Toolbox.
5. Toggle FOC to compare the full PMSM+FOC path with the explicitly ideal torque-actuator mode.
6. Tune Fuzzy scaling and membership-width controls.
7. Configure disturbance magnitude/start/duration. Use **Apply disturbance settings** to enable the disturbance for the current/following simulation.
8. Enable sensor noise or enter a measurement delay.
9. Apply one of the presets; the information panel displays its applied values.
10. Click **Validate / Apply settings**, then return to Simulation and select Start.

Use Pause, Resume, Stop, Reset and Single Step to control the simulation. The Manual Torque field can be changed while running; its callback updates the torque command used on subsequent steps. Use **Compare Fuzzy / PID** to run both modes with the same plant, initial conditions, actuator limits and disturbance configuration.

The Validation & Export tab runs the source acceptance tests, the robustness suite, Fuzzy plots/rule table and the Simulink model builder.

## Step 10 — Read plots and performance metrics

Body angle is shown in degrees; angular speeds use rad/s; current uses amperes; voltage uses volts; torque uses N m. The wheel plot displays both relative speed `phi_dot` and absolute speed `theta_dot+phi_dot`. Motor-relative speed is the quantity used for the motor speed limit.

The metrics include settling time (2-degree band), 10–90% error-reduction time, opposite-direction overshoot, final-window absolute error, maximum angle, IAE, ISE, ITAE, RMS angle error, motor torque, wheel-shaft torque, current, motor-relative speed, wheel absolute speed and squared-torque control effort. A metric is `NaN` when it is not defined or the response does not settle in the simulated time window.

For a sample-time sensitivity check, duplicate the parameter set, reduce `TsMechanical` and `TsFOC` together while maintaining an integer ratio, and compare the angle, current and torque trajectories. The default integration is RK4 for mechanics and forward Euler for dq current at the faster FOC interval. The optional switching inverter requires a much smaller electrical step.

## Step 11 — Export data, plots and reports

Click **Export Results** after at least one simulation step. The dashboard saves:

- MAT file containing logged signals, parameters, configuration and metrics.
- CSV file containing time-series data.
- Six PNG files for the live axes under `Results/plots`.
- A text performance-metrics report under `Results/performanceMetrics`.

The robustness suite stores a CSV summary and MAT results under `Results/exportedData`. The automated test runner stores a MATLAB test summary under `Results/performanceMetrics` when actually run.

## Useful first checks if something does not run

- Run `addpath(genpath(pwd))` from the project root.
- Run `checkRequirements()` and confirm the requested MATLAB products/licenses.
- Run `validateParameters(p)` to identify inconsistent parameters or sample times.
- Start with averaged inverter mode and FOC enabled.
- Use Fuzzy PD before trying LQR; LQR needs Control System Toolbox.
- If the switching mode fails validation, reduce `TsFOC` to at most `1/(20*switchingFrequency)` and ensure `TsMechanical/TsFOC` is an integer.
- Generate the `.slx` only on a MATLAB installation with Simulink.
