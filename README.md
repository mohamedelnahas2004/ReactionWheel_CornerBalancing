# Reaction Wheel Corner-Balancing Robot

Nonlinear 1D reaction-wheel balancing simulation using MATLAB, Simulink, Mamdani Fuzzy PD, PMSM and Field-Oriented Control.

![MATLAB R2026b](https://img.shields.io/badge/MATLAB-R2026b-orange) ![Simulink](https://img.shields.io/badge/Simulink-model%20included-blue) ![Controller](https://img.shields.io/badge/Controller-Mamdani%20Fuzzy%20PD-green) ![Motor](https://img.shields.io/badge/Motor-SPMSM%20FOC%20%2B%20SVPWM-purple) ![Model](https://img.shields.io/badge/Model-1D-lightgrey)

> An educational and engineering simulation project, not a hardware-certified design.

[![3D digital twin: the balancer rebalancing itself after a push](Documentation/ReactionWheel_3D_DigitalTwin_preview.png)](Documentation/ReactionWheel_3D_DigitalTwin.html)

## Overview

This project models a 1D square-frame reaction-wheel balancer rotating in one vertical plane about a fixed bottom-corner pivot. A reaction wheel is mounted inside the frame and driven by a three-phase Surface Permanent Magnet Synchronous Motor (SPMSM).

The main stabilizing controller is a Type-1 Mamdani Fuzzy PD controller. Its torque request is passed to a PMSM dq electrical model and a Field-Oriented Control (FOC) current controller. The mechanical plant, motor model, controller, dashboard and generated Simulink interface use the same simulation engine.

### Main features

- Nonlinear mechanical model derived using Lagrangian mechanics.
- Fixed corner-pivot, planar 1D square-frame configuration.
- Type-1 Mamdani Fuzzy PD controller with 49 rules.
- PMSM dq electrical model and electromagnetic torque calculation.
- FOC current control with d/q PI loops, decoupling, voltage limiting and anti-windup.
- Averaged inverter model as the default configuration.
- Open-loop, manual torque, Fuzzy PD, PID and optional LQR control modes.
- MATLAB dashboard with parameter configuration, simulation controls, plots and animation.
- Programmatic generation of a Simulink `.slx` model through a MATLAB S-Function.
- Automated mechanical, motor, fuzzy, FOC and closed-loop validation scripts.
- Multi-rate control architecture diagram and an interactive 3D digital twin that runs in any browser.

> **Parameter disclaimer:** all default mechanical and motor parameters are illustrative simulation values. They are not measurements from a fabricated robot or a selected commercial motor. Identify and validate real frame, wheel, motor, inverter and contact parameters before using simulation results for hardware design.

## Table of Contents

1. [System Architecture](#system-architecture)
2. [Interactive 3D Digital Twin](#interactive-3d-digital-twin)
3. [Coordinate System and Sign Conventions](#coordinate-system-and-sign-conventions)
4. [Mathematical Model](#mathematical-model)
5. [PMSM and FOC](#pmsm-and-foc)
6. [Fuzzy PD Controller](#fuzzy-pd-controller)
7. [Requirements and Toolbox Dependencies](#requirements-and-toolbox-dependencies)
8. [Project Structure](#project-structure)
9. [Quick Start](#quick-start)
10. [Simulink Model](#simulink-model)
11. [Dashboard and Experiments](#dashboard-and-experiments)
12. [Illustrative Baseline Parameters](#illustrative-baseline-parameters)
13. [Numerical Integration](#numerical-integration)
14. [Validation Results](#validation-results)
15. [Model Scope and Limitations](#model-scope-and-limitations)
16. [Documentation](#documentation)
17. [License and Trademark Notice](#license-and-trademark-notice)

## System Architecture

The diagram below shows the integrated multi-rate signal flow. The supervisory loop runs at Ts = 1 ms, the current loop and inverter at TsFOC = 100 µs, and the plant is continuous-time (RK4 for the mechanics). Detail A expands the FOC block and Detail B lists the plant equations and numerics.

![Integrated control, FOC and plant signal flow](Documentation/Control_Architecture_Pro.svg)

| Line style | Meaning |
|---|---|
| Solid navy | Control signal |
| Dashed teal | Measurement feedback |
| Thick amber | Power and torque path |

<details>
<summary>Text version of the signal flow</summary>

```text
 Body angle and angular-rate feedback
                 │
                 ▼
       Mamdani Fuzzy PD Controller
                 │
          Torque reference
                 │
                 ▼
       Torque-to-iq reference
                 │
                 ▼
          FOC Current Control
       ┌─────────┴─────────┐
       │ d/q PI controllers│
       │ decoupling        │
       │ voltage limiting  │
       │ anti-windup       │
       └─────────┬─────────┘
                 │ vd, vq
                 ▼
         Averaged Inverter
                 │
                 ▼
             PMSM dq
                 │ electromagnetic torque
                 ▼
       Nonlinear Mechanical Plant
                 │
        ┌────────┴────────┐
        ▼                 ▼
   Square body       Reaction wheel
        │                 │
        └────── feedback ─┘
```

</details>

### Mechanical concept

The square body rotates about its bottom corner. The reaction wheel remains inside the frame and rotates relative to the body. The wheel center moves with the body; its absolute angular position is the sum of body angle and relative wheel angle.

![Reaction-wheel mechanical schematic](Documentation/ReactionWheel_Mechanical_Schematic.svg)

## Interactive 3D Digital Twin

`Documentation/ReactionWheel_3D_DigitalTwin.html` is a self-contained browser page (three.js) that renders the balancer as a 3D scene and runs a live simulation next to it. It balances itself when it opens. You can grab the frame with the mouse, push it, and release it: the controller then rebalances the body.

[![Preview of the 3D digital twin](Documentation/ReactionWheel_3D_DigitalTwin_preview.png)](Documentation/ReactionWheel_3D_DigitalTwin.html)

*Preview rendered from the page itself, with a Kick applied at 1.5 s. Click the image to open the HTML file.*

**How to open it:** download the file and open it in a browser, or serve the `Documentation/` folder with GitHub Pages. To run it straight from the repository, open `https://htmlpreview.github.io/?https://github.com/<user>/<repo>/blob/main/Documentation/ReactionWheel_3D_DigitalTwin.html` after replacing `<user>` and `<repo>`. GitHub does not execute HTML files inside the repository viewer. The page needs internet access to load three.js and a web font from a CDN.

| Feature | Description |
|---|---|
| Modes | Kinematic (sliders), open loop, Fuzzy PD + FOC, PID + FOC |
| Interaction | Grab and push the frame, Kick button, auto-rock, orbit and zoom |
| Live scopes | θ, τ* and τm, φ̇ over a 10 s window |
| Readouts | Settling time (±2° band), maximum torque, maximum wheel speed, ωw,abs, electrical angle θe |
| Overlays | Gravity Mg, +τm on the wheel, −τm reaction on the body, θ arc, vertical reference |
| Signal flow strip | Active controller name shown in the loop chain |

The twin is a visualization aid with its own JavaScript implementation. It is **not** the MATLAB engine:

- The plant uses the same Lagrangian equations as `Models/reactionWheelMechanicalPlant.m`, integrated with RK4 at 1 ms. The open-loop response matches the MATLAB result (6° grows to about 20° in 0.25 s with the default parameters).
- The dq current loop is a first-order equivalent with 500 rad/s bandwidth. It has no explicit PI loops, decoupling or voltage-vector limiting.
- The fuzzy controller uses a 7 × 7 rule map with product AND and weighted-singleton defuzzification, not the centroid method of the MATLAB Mamdani engine.
- Sensor noise, measurement delay and the robustness suite are not included.

Use the MATLAB project for any reported result. The parameters are the same illustrative simulation values.

## Coordinate System and Sign Conventions

The model is planar and one-dimensional. Clockwise rotation is positive. All internal angular quantities are in radians.

| Symbol | Description | Unit |
|---|---|---|
| `theta` | Body angle measured from the vertical | rad |
| `theta_dot` | Body angular velocity | rad/s |
| `phi` | Wheel angle relative to the body and motor stator | rad |
| `phi_dot` | Wheel speed relative to the body and stator | rad/s |
| `alpha_w` | Absolute wheel angle relative to ground | rad |
| `omega_w_abs` | Absolute wheel angular velocity | rad/s |
| `tau_m` | Electromagnetic motor torque | N·m |
| `tau_m_ref` | Requested motor torque | N·m |
| `tau_d` | External disturbance torque on the body | N·m |

The absolute wheel position and velocity are:

$$\alpha_w = \theta + \phi, \qquad \omega_{w,abs} = \dot\theta + \dot\phi$$

For direct drive, the motor rotor is measured relative to the stator:

$$\theta_e = p\,\phi + \theta_0, \qquad \omega_e = p\,\dot\phi$$

FOC must use the relative rotor position and speed. Do not use the absolute wheel angle `theta + phi` as the motor rotor position.

For an optional gearbox, the ratio is defined as G = motor speed / wheel speed:

$$\theta_m = G\phi, \quad \omega_m = G\dot\phi, \quad \theta_e = pG\phi + \theta_0, \quad \omega_e = pG\dot\phi, \quad \tau_{wheel} = G\,\eta_g\,\tau_e$$

where η_g is gearbox efficiency. Gearbox and reflected rotor inertias must be identified and included consistently before using a geared physical system. The default project configuration is direct drive (G = 1).

## Mathematical Model

### Mechanical parameters

| Parameter | Description | Unit |
|---|---|---|
| `M` | Total moving mass | kg |
| `l` | Pivot-to-center-of-mass distance | m |
| `J0` | Total pivot inertia with wheel locked relative to the frame | kg·m² |
| `Jw` | Wheel and rotor inertia about the wheel spin axis | kg·m² |
| `g` | Gravitational acceleration | m/s² |
| `b_theta` | Pivot viscous damping | N·m·s/rad |
| `b_w` | Relative wheel-bearing damping | N·m·s/rad |

The parameter validation requires:

$$J_0 > J_w > 0$$

`J0` includes the frame, stator, wheel mass distribution and all components about the pivot when the wheel is locked relative to the body. `Jw` is subtracted only once in the chosen kinetic-energy partition.

### Lagrangian formulation

The kinetic energy is:

$$T = \tfrac12 (J_0 - J_w)\dot\theta^2 + \tfrac12 J_w(\dot\theta + \dot\phi)^2$$

The gravitational potential energy is:

$$V = M g l \cos\theta$$

The Lagrangian is `L = T - V`, with generalized coordinates `q = [theta, phi]^T` and generalized inertia matrix:

$$M_q = \begin{bmatrix} J_0 & J_w \\ J_w & J_w \end{bmatrix}$$

The motor torque is internal to the complete assembly. With the relative wheel coordinate, its generalized virtual-work terms are:

$$Q_\theta^{motor} = 0, \qquad Q_\phi^{motor} = \tau_m$$

Including pivot damping, wheel-bearing friction and external body disturbance gives:

$$Q_\theta = -b_\theta\dot\theta + \tau_d, \qquad Q_\phi = \tau_m - b_w\dot\phi$$

The resulting nonlinear accelerations are:

$$\ddot\theta = \frac{M g l \sin\theta - \tau_m - b_\theta\dot\theta + b_w\dot\phi + \tau_d}{J_0 - J_w}$$

$$\ddot\phi = \frac{\tau_m - b_w\dot\phi}{J_w} - \ddot\theta$$

The ideal frictionless model is obtained by setting `b_theta = 0`, `b_w = 0` and `tau_d = 0`.

### Mechanical state vector

$$x_m = \begin{bmatrix}\theta & \dot\theta & \dot\phi\end{bmatrix}^T, \qquad \dot x_m = \begin{bmatrix}\dot\theta & \ddot\theta & \ddot\phi\end{bmatrix}^T$$

The nonlinear mechanical equations are implemented in `Models/reactionWheelMechanicalPlant.m`; the state-space representation is in `Models/reactionWheelStateSpace.m`.

## PMSM and FOC

The motor is represented as a three-phase Surface Permanent Magnet Synchronous Motor (SPMSM) using a dq model. The default non-salient parameterization has `Ld = Lq`.

### Electromagnetic torque

$$\tau_e = \tfrac32 p\left[\psi_f i_q + (L_d - L_q) i_d i_q\right]$$

For the default surface-PMSM assumption (`Ld = Lq`):

$$\tau_e = \tfrac32 p\,\psi_f\, i_q$$

### dq electrical dynamics

$$L_d\frac{di_d}{dt} = v_d - R_s i_d + \omega_e L_q i_q$$

$$L_q\frac{di_q}{dt} = v_q - R_s i_q - \omega_e\left(L_d i_d + \psi_f\right)$$

The initial control strategy uses `id_ref = 0`. The Fuzzy PD torque request is converted to a q-axis current reference, subject to current and torque limits.

### FOC functions

The implemented FOC logic includes:

- Clarke and Park coordinate transformations.
- d-axis and q-axis PI current controllers.
- d/q decoupling compensation.
- Inverse Park transformation.
- Voltage-vector saturation.
- PI anti-windup.
- Current, torque and motor-relative speed limits.
- Rotor position and speed feedback relative to the stator.

The dq plant is solved directly in rotating coordinates. Reconstructed phase currents are transformed through Clarke/Park as a feedback-architecture check; these transforms are coordinate conversions, not a separate phase-domain motor plant. Detail A of the architecture diagram shows this chain block by block.

### Inverter representation

Default: averaged inverter. Its linear SVPWM voltage-vector limit is:

$$V_{max} = \frac{V_{dc}}{\sqrt3}$$

An optional two-level switching path using min-max common-mode injection is described in the implementation. It is not a semiconductor device model and does not include switching losses, dead time, parasitic capacitances, reverse recovery or thermal behavior. Switching-level operation requires a sufficiently small FOC sample time; for at least 20 samples per carrier period:

$$T_{s,FOC} \le \frac{1}{20 f_{sw}}$$

The averaged dq model is the recommended configuration for system-level controller development.

## Fuzzy PD Controller

The main stabilizing controller is a Type-1 Mamdani Fuzzy PD controller. The input errors are:

$$e_\theta = \theta - \theta_{ref}, \qquad e_{\dot\theta} = \dot\theta - \dot\theta_{ref}$$

For a constant upright reference, `theta_ref = 0` and `theta_dot_ref = 0`. The normalized inputs are clipped to [-1, 1]:

$$E = \min\left(1, \max\left(-1, S_e e_\theta\right)\right), \qquad D = \min\left(1, \max\left(-1, S_d e_{\dot\theta}\right)\right)$$

The normalized Fuzzy output is scaled into a torque request:

$$\tau_{m,ref} = S_\tau\, U$$

### Membership functions and rule base

Seven linguistic labels are used for each input and the output: NB (Negative Big), NM (Negative Medium), NS (Negative Small), ZE (Zero), PS (Positive Small), PM (Positive Medium), PB (Positive Big).

The controller contains 49 rules (7 × 7). Internal membership functions are triangular, while boundary membership functions are trapezoidal.

| Inference setting | Method |
|---|---|
| FIS type | Mamdani |
| AND | Minimum |
| OR | Maximum |
| Implication | Minimum |
| Aggregation | Maximum |
| Defuzzification | Centroid |

The explicit rule matrix is provided in `Controllers/Fuzzy_49_Rule_Matrix.csv`; the FIS file is `Controllers/Mamdani_Fuzzy_PD.fis`. The custom MATLAB Mamdani engine is provided as a fallback when Fuzzy Logic Toolbox is unavailable.

## Requirements and Toolbox Dependencies

Recommended MATLAB release: R2023b or newer. The project was exercised in the reported local environment using MATLAB R2026b Update 2 (MATLAB Online).

| Product | Required? | Purpose / fallback |
|---|---|---|
| MATLAB | Yes | Numerical simulation, dashboard, plotting and tests |
| Simulink | Optional for MATLAB-only runs; required for `.slx` generation and execution | Programmatic model generation via `buildSimulinkModel` |
| Fuzzy Logic Toolbox | Optional | Native FIS/Designer integration; custom Mamdani implementation is supplied |
| Control System Toolbox | Optional | Required for the LQR benchmark; other listed modes do not depend on it |
| Simscape | Optional | Not used by the supplied mechanical and dq models |
| Simscape Electrical | Optional | Not required by the averaged dq inverter implementation |

### Reported MATLAB environment

| Product | Installed | License available |
|---|---|---|
| MATLAB R2026b Update 2 | Yes | Yes |
| Simulink | Yes | Yes |
| Fuzzy Logic Toolbox | No | No |
| Control System Toolbox | Yes | Yes |
| Simscape | No | No |
| Simscape Electrical | No | No |

To inspect another MATLAB installation:

```matlab
cd('path_to/ReactionWheel_CornerBalancing')
addpath(genpath(pwd))
report = checkRequirements();
disp(report.release)
disp(report.availability)
```

## Project Structure

```text
ReactionWheel_CornerBalancing/
│
├── main.m
├── checkRequirements.m
├── README.md
│
├── Parameters/
│   ├── defaultParameters.m
│   ├── initializeParameters.m
│   ├── motorParameters.m
│   ├── loadPreset.m
│   └── validateParameters.m
│
├── Models/
│   ├── reactionWheelMechanicalPlant.m
│   ├── reactionWheelStateSpace.m
│   ├── pmsmDQModel.m
│   ├── sensorModel.m
│   ├── clarkeParkTransforms.m
│   └── contactFeasibility.m
│
├── Controllers/
│   ├── fuzzyRuleBase.m
│   ├── buildMamdaniFIS.m
│   ├── fuzzyPDController.m
│   ├── Mamdani_Fuzzy_PD.fis
│   ├── Fuzzy_49_Rule_Matrix.csv
│   ├── pidController.m
│   ├── lqrController.m
│   ├── focController.m
│   └── abcTransforms.m
│
├── Simulation/
│   ├── defaultSimulationConfig.m
│   ├── initializeSimulationState.m
│   ├── simulationStep.m
│   ├── runSimulation.m
│   ├── runOpenLoop.m
│   ├── runClosedLoop.m
│   ├── runDisturbanceTest.m
│   ├── runRobustnessSuite.m
│   └── computeMetrics.m
│
├── Dashboard/
│   └── buildReactionWheelDashboard.m
│
├── Simulink/
│   ├── buildSimulinkModel.m
│   ├── rwSimulinkSFunction.m
│   └── ReactionWheel_1D.slx  (generated by MATLAB/Simulink)
│
├── Tests/
│   ├── validateMechanicalModel.m
│   ├── validateMotorModel.m
│   ├── validateFuzzyController.m
│   ├── validateFOC.m
│   ├── validateClosedLoop.m
│   └── runAllTests.m
│
├── Results/
│   ├── plots/
│   ├── exportedData/
│   └── performanceMetrics/
│
└── Documentation/
    ├── Mathematical_Model.md
    ├── Simulink_Architecture.md
    ├── Implementation_Guide.md
    ├── ReactionWheel_Mechanical_Schematic.svg
    ├── Control_Architecture.svg
    ├── Control_Architecture_Pro.svg
    ├── ReactionWheel_3D_DigitalTwin.html
    └── ReactionWheel_3D_DigitalTwin_preview.png
```

## Quick Start

Run the commands from the project root in MATLAB. In MATLAB Online, upload the folder to MATLAB Drive first, then:

```matlab
cd('/MATLAB Drive/ReactionWheel_CornerBalancing')
```

### 1. Add the project to the MATLAB path

```matlab
addpath(genpath(pwd))
```

### 2. Initialize and validate parameters

```matlab
p = initializeParameters();
validateParameters(p)
```

### 3. Run automated tests

```matlab
runAllTests()
```

### 4. Run the open-loop mechanical response

```matlab
openLoop = runOpenLoop(p);

figure;
plot(openLoop.log.t, rad2deg(openLoop.log.theta), 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Body angle (deg)');
grid on;
title('Open-Loop Body Angle');
```

### 5. Run Fuzzy PD with PMSM FOC

```matlab
cfg = defaultSimulationConfig(p);
cfg.mode = 'Fuzzy PD Control';
cfg.useFOC = true;
cfg.fis = buildMamdaniFIS(p);

fuzzyResult = runSimulation(p, cfg);

figure;
plot(fuzzyResult.log.t, rad2deg(fuzzyResult.log.theta), 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('Body angle (deg)');
grid on;
title('Fuzzy PD + PMSM FOC');

fuzzyResult.metrics
```

If `buildMamdaniFIS` raises an error because Fuzzy Logic Toolbox is not installed, remove that line. The custom Mamdani engine runs without it.

### 6. Launch the dashboard

```matlab
main
```

Alternatively, initialize parameters and configuration explicitly, then launch:

```matlab
p = initializeParameters();
cfg = defaultSimulationConfig(p);
cfg.mode = 'Fuzzy PD Control';
cfg.useFOC = true;
cfg.fis = buildMamdaniFIS(p);
buildReactionWheelDashboard(p, cfg)
```

### 7. Open the 3D digital twin

Open `Documentation/ReactionWheel_3D_DigitalTwin.html` in a browser. See [Interactive 3D Digital Twin](#interactive-3d-digital-twin).

## Simulink Model

The Simulink model is generated programmatically. From the project root, run:

```matlab
p = initializeParameters();
cfg = defaultSimulationConfig(p);
cfg.mode = 'Fuzzy PD Control';
cfg.useFOC = true;
cfg.fis = buildMamdaniFIS(p);

modelFile = buildSimulinkModel(p, cfg)
```

The builder creates `Simulink/ReactionWheel_1D.slx`. Open the generated model with:

```matlab
open_system('Simulink/ReactionWheel_1D.slx')
```

Run the model and retrieve the logged output:

```matlab
simOut = sim('ReactionWheel_1D', 'ReturnWorkspaceOutputs', 'on');
loggedData = simOut.rw_simulink_out;
time = simOut.tout;
```

### Important Simulink architecture note

The current `.slx` is a compact S-Function-based integration model, not yet a detailed block-by-block schematic of every control and motor equation. It contains:

- `ReactionWheelPlant_Controller_FOC`: a MATLAB Level-2 S-Function that executes the shared simulation engine.
- `AllSignalsScope`: displays the output signal vector.
- `LogToWorkspace`: logs the signal vector to the simulation output.

The internal Fuzzy controller, FOC, PMSM dq model and mechanical plant are implemented in MATLAB functions called by the S-Function. They are not currently represented as separate visible Simulink subsystems. The block-level structure is documented in the [architecture diagram](Documentation/Control_Architecture_Pro.svg). The model output vector contains 13 signals; see `Documentation/Simulink_Architecture.md` for the signal order and interpretation.

## Dashboard and Experiments

The MATLAB dashboard provides controls for:

- Start, pause, resume, stop, reset and single-step operation.
- Simulation duration and initial conditions.
- Mechanical, motor and actuator parameters.
- Controller selection: Open Loop, Manual Torque, Fuzzy PD, PID and LQR.
- FOC enable/disable selection where applicable.
- Fuzzy scaling and membership-width tuning.
- External body disturbance, sensor noise and measurement delay.
- Parameter presets and custom configurations.
- Live physical animation and response plots.
- Fuzzy/PID comparison, performance metrics and result export.

The animation uses the calculated body and wheel states. The wheel spoke angle follows `alpha_w = theta + phi`; relative motor speed and absolute wheel speed are reported separately.

### Suggested experiment sequence

1. Run the default Fuzzy PD + FOC case.
2. Change the initial body angle and compare settling behavior.
3. Apply an external disturbance torque.
4. Increase pivot or wheel-bearing friction.
5. Reduce the motor current and torque limits.
6. Reduce the motor-relative speed limit to observe wheel saturation.
7. Compare Fuzzy PD and PID using identical initial conditions and actuator constraints.

Use **Validate / Apply settings** before starting a dashboard experiment when that control is available. Exported result files are saved under `Results/`.

## Illustrative Baseline Parameters

The following values are the default illustrative simulation set. They are not measured hardware data.

| Parameter | Default | Unit | Status |
|---|---:|---|---|
| Total moving mass `M` | 3.00 | kg | Illustrative |
| COM distance `l` | 0.141421 | m | Illustrative |
| Locked-wheel pivot inertia `J0` | 0.0800 | kg·m² | Illustrative |
| Wheel + rotor inertia `Jw` | 0.0100 | kg·m² | Illustrative |
| Inertia margin `J0 - Jw` | 0.0700 | kg·m² | Derived |
| Pivot damping `bTheta` | 0.025 | N·m·s/rad | Illustrative |
| Wheel bearing damping `bWheel` | 0.00005 | N·m·s/rad | Illustrative |
| PMSM resistance `Rs` | 0.35 | Ω | Illustrative |
| `Ld`, `Lq` | 0.0008, 0.0008 | H | Illustrative SPMSM |
| Flux linkage `psiF` | 0.025 | Wb | Illustrative |
| Pole pairs | 7 | — | Illustrative |
| DC bus voltage `Vdc` | 96 | V | Illustrative |
| Maximum current | 8 | A | Illustrative |
| Maximum motor torque | 1.8 | N·m | Illustrative |
| Motor-relative speed limit | 300 | rad/s | Illustrative |
| FOC sample time | 0.0001 | s | Illustrative |
| Mechanical sample time | 0.001 | s | Illustrative |
| Initial body angle | 6 | deg | Example initial condition |

## Numerical Integration

The default numerical configuration uses:

- Fixed-step fourth-order Runge-Kutta (RK4) for the mechanical states.
- A faster discrete update for PMSM dq current dynamics and FOC PI loops.
- Forward-Euler integration for the electrical dq current states.
- Separate mechanical and electrical sample times.

| Subsystem | Sample time |
|---|---|
| Mechanical / supervisory | 1 ms |
| FOC / electrical | 0.1 ms |

The electrical model therefore receives multiple updates during one mechanical interval. The switching inverter option requires a smaller electrical step and increases computational cost.

## Validation Results

The following results were reported from execution in MATLAB R2026b Update 2 using the illustrative default parameter set. These are simulation results, not hardware measurements.

### Automated checks

| Test suite | Checks passed | Result |
|---|---:|---|
| Mechanical model | 8 / 8 | PASS |
| PMSM model | 4 / 4 | PASS |
| Mamdani Fuzzy PD | 7 / 7 (49 rules) | PASS |
| FOC | 5 / 5 | PASS |
| Closed-loop baseline | 6 / 6 | PASS |

### Closed-loop baseline result

| Metric | Reported value |
|---|---:|
| Initial body angle | 6 deg |
| Final body angle | 0.03578 deg |
| Maximum body angle | 6.0000 deg |
| Settling time (2-degree band) | 1.9700 s |
| Maximum motor current | 3.4411 A |
| Current limit | 8 A |
| Final response within 2-degree band | Yes |

The reported closed-loop checks confirmed finite response, operation within the documented body-angle limit, reduced body error, settling within the two-degree band, and current/voltage limits respected for this baseline case.

### Open-loop reference

With the default parameters, the open-loop body angle grows from 6° to about 20.5° in 0.25 s, and the absolute wheel speed stays near zero because no motor torque is applied. This agrees with the unstable pole of the linearized model.

### Simulink execution

The generated `ReactionWheel_1D.slx` was opened and simulated in the reported MATLAB environment. The returned `Simulink.SimulationOutput` contained `rw_simulink_out` and `tout` with 8,001 logged time samples for the 8-second run; the reported `ErrorMessage` was empty.

Passing the baseline tests does not establish stability for every initial condition, disturbance, parameter variation or hardware configuration. Run the robustness suite for additional simulated operating cases.

### Robustness suite

Run the ten-case robustness suite from MATLAB:

```matlab
[summary, results] = runRobustnessSuite(p, cfg);
disp(summary)
```

The suite covers initial body-angle variation, initial angular-velocity variation, external body disturbance, mass variation, inertia variation, friction variation, sensor noise, current and voltage saturation, reaction-wheel speed saturation, and a Fuzzy PD versus PID comparison.

A result marked as not settled within the test window is an observed test outcome, not a claim that the system is inherently unstable under all conditions.

## Model Scope and Limitations

The primary mechanical model assumes one ideal fixed corner pivot and planar 1D motion. It does not implement a rolling ground wheel, cart-pole dynamics, 3D Cubli dynamics, compliant contact or impact dynamics.

`Models/contactFeasibility.m` estimates the normal and tangential ground reactions using the center-of-mass translational acceleration. It checks:

$$N \ge 0, \qquad |F_t| \le \mu N$$

This is a contact-feasibility indicator, not a contact-impact simulation. It does not model pivot lift-off transitions, corner slip dynamics or compliant ground deformation.

A wheel-desaturation strategy is not enabled by default. A single reaction wheel has finite angular-momentum capacity and cannot indefinitely compensate a persistent external torque bias. A physical desaturation maneuver requires an explicitly modeled external torque path.

Other limitations:

- Default parameters are illustrative, not identified hardware parameters.
- The default inverter is averaged; detailed semiconductor behavior is outside the model scope.
- The current Simulink diagram is S-Function-based rather than a fully expanded block-level FOC schematic.
- The 3D digital twin is a browser visualization with a simplified current loop and defuzzification, not the MATLAB engine.
- Hardware performance, safety and contact behavior have not been validated experimentally.

## Documentation

Additional project documentation is available in `Documentation/`:

- [Mathematical Model and Sign Conventions](Documentation/Mathematical_Model.md)
- [Simulink Architecture](Documentation/Simulink_Architecture.md)
- [Implementation Guide](Documentation/Implementation_Guide.md)
- [Mechanical Schematic](Documentation/ReactionWheel_Mechanical_Schematic.svg)
- [Control Architecture, multi-rate block diagram](Documentation/Control_Architecture_Pro.svg)
- [Interactive 3D Digital Twin](Documentation/ReactionWheel_3D_DigitalTwin.html)

## License and Trademark Notice

Add a project license before redistributing this repository. Until a license is included, all rights remain with the project author by default.

MATLAB and Simulink are registered trademarks of The MathWorks, Inc. This is an independent educational/engineering project and is not affiliated with, sponsored by or endorsed by MathWorks. See the MathWorks trademark information for details.

