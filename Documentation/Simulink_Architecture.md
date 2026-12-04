# Simulink architecture and signal flow

The model builder creates `Simulink/ReactionWheel_1D.slx` in MATLAB. The generated top-level model uses one Level-2 MATLAB S-function as the integrated executable subsystem, plus Scope and To Workspace sinks. The S-function calls the same `simulationStep` function as the dashboard; consequently the model does not duplicate the nonlinear plant or use a separate animation-only trajectory. The diagram below decomposes the internal signal flow conceptually; these internal stages are not yet separate visible Simulink library subsystems in the generated model.

```mermaid
flowchart TD
    A[Initial conditions / physical parameters] --> B[Controller selector]
    B --> C[Fuzzy PD / PID / LQR / Manual / Open Loop]
    C --> D[Wheel torque reference]
    D --> E[FOC q-current reference]
    E --> F[d/q PI + decoupling + anti-windup]
    F --> G[SVPWM averaged or switching inverter]
    G --> H[PMSM dq electrical model]
    H --> I[Electromagnetic torque]
    I --> J[Gear ratio and efficiency]
    J --> K[Nonlinear reaction-wheel mechanics]
    K --> L[theta, theta_dot, phi, phi_dot]
    L --> M[Sensor model / feedback]
    M --> B
    L --> N[Telemetry, plots, animation and metrics]
```

The generated Simulink S-function output vector is:

1. `theta` (rad)
2. `theta_dot` (rad/s)
3. `phi` (rad)
4. `phi_dot` (rad/s)
5. `omega_w_abs` (rad/s)
6. `id` (A)
7. `iq` (A)
8. wheel-shaft torque (N m)
9. torque reference (N m)
10. `vd` (V)
11. `vq` (V)
12. motor relative speed (rad/s)
13. electrical rotor angle (rad)

The Scope receives the vector; a To Workspace block logs it as `rw_simulink_out`. This wrapper-first implementation is intended as a reproducible integrated reference model; a block-by-block visual decomposition can be built later without changing the shared MATLAB plant/controller functions. Run `buildSimulinkModel(p,cfg)` after adding the project folder and subfolders to the MATLAB path. The S-function requires Simulink. No Simscape Electrical library blocks are required by this implementation.
