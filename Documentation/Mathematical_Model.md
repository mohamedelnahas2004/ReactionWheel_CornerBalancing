# Mathematical Model and Sign Conventions

This section defines the coordinate system, sign conventions, mechanical equations, PMSM model, FOC architecture, and contact assumptions used throughout the Reaction Wheel Corner-Balancing Robot simulation.

All calculations use SI units, with angular quantities expressed in radians.

## 1. Coordinate System and Sign Conventions

The system is modeled as a one-dimensional reaction-wheel inverted pendulum rotating in a single vertical plane about an ideal fixed corner pivot.

**Clockwise rotation is defined as positive.**

The following variables are used:

| Variable | Description | Unit |
|---|---|---|
| `theta` | Body angle measured from the vertical reference | rad |
| `theta_dot` | Body angular velocity | rad/s |
| `phi` | Reaction wheel angle relative to the body and motor stator | rad |
| `phi_dot` | Reaction wheel angular velocity relative to the body | rad/s |
| `alpha_w` | Absolute reaction wheel angle relative to the ground | rad |
| `omega_w_abs` | Absolute reaction wheel angular velocity | rad/s |
| `tau_m` | Electromagnetic motor torque | N m |
| `tau_m_ref` | Desired motor torque reference | N m |
| `tau_d` | External disturbance torque applied to the body | N m |

### 1.1 Absolute Wheel Position and Velocity

Because the reaction wheel rotates relative to the body:

$$
\alpha_w = \theta + \phi
$$

Its absolute angular velocity is:

$$
\omega_{w,abs} = \dot{\theta}+\dot{\phi}
$$

The motor-relative speed and absolute wheel speed must remain separate throughout the simulation.

### 1.2 Motor Rotor Position

For the initial direct-drive configuration:

$$
\theta_m = \phi
$$

The electrical rotor position and speed are:

$$
\boxed{\theta_e = p\phi+\theta_0}
$$

$$
\boxed{\omega_e=p\dot{\phi}}
$$

where:

- `p` is the number of motor pole pairs.
- `theta0` is the initial electrical rotor offset.

**Important:** FOC must use the rotor position relative to the stator. The absolute wheel angle, `theta + phi`, must never be used as the motor electrical rotor position.

### 1.3 Optional Gearbox Configuration

The gearbox ratio is defined as:

$$
G=\frac{\omega_m}{\omega_w}
$$

For a non-unity gear ratio:

$$
\omega_m=G\dot{\phi}
$$

$$
\theta_m=G\phi
$$

Therefore:

$$
\boxed{\theta_e=pG\phi+\theta_0}
$$

$$
\boxed{\omega_e=pG\dot{\phi}}
$$

The wheel-side torque is:

$$
\boxed{\tau_{wheel}=G\eta_g\tau_e}
$$

where `eta_g` is the gearbox efficiency and `tau_e` is the electromagnetic motor torque.

The motor torque reference must be converted into the corresponding motor-side torque reference when a gearbox is used.

For a real geared system, the rotor and gearbox inertias must be reflected to the appropriate mechanical coordinate and included in the identified inertia parameters. The direct-drive configuration uses `G = 1` and `eta_g = 1`.

---

## 2. Nonlinear Mechanical Model

The mechanical model is derived using Lagrangian mechanics with generalized coordinates:

$$
q=\begin{bmatrix}\theta\\\phi\end{bmatrix}
$$

The physical parameters are:

| Parameter | Description | Unit |
|---|---|---|
| `M` | Total moving mass | kg |
| `l` | Pivot-to-center-of-mass distance | m |
| `J0` | Total moment of inertia around the pivot with the wheel locked relative to the body | kg m^2 |
| `Jw` | Reaction wheel and rotor inertia about the wheel spin axis | kg m^2 |
| `g` | Gravitational acceleration | m/s^2 |
| `b_theta` | Pivot viscous damping coefficient | N m s/rad |
| `b_w` | Relative wheel bearing friction coefficient | N m s/rad |

The inertia parameters must satisfy:

$$
J_0>J_w>0
$$

This ensures a positive inertia contribution for the remaining body assembly.

### 2.1 Kinetic Energy

The total kinetic energy is:

$$
T=\frac{1}{2}(J_0-J_w)\dot{\theta}^{\,2}+\frac{1}{2}J_w(\dot{\theta}+\dot{\phi})^2
$$

The first term represents the body and components excluding the wheel's relative spin inertia.

The second term represents the reaction wheel's absolute rotational kinetic energy.

This formulation avoids double-counting the wheel inertia.

### 2.2 Gravitational Potential Energy

The gravitational potential energy is:

$$
V=Mgl\cos\theta
$$

The Lagrangian is:

$$
L=T-V
$$

### 2.3 Generalized Inertia Matrix

Expanding the kinetic energy gives the generalized inertia matrix:

$$
\boxed{\mathbf{M}_q=\begin{bmatrix}J_0 & J_w\\J_w & J_w\end{bmatrix}}
$$

### 2.4 Euler-Lagrange Equations

Applying the Euler-Lagrange equations gives:

$$
J_0\ddot{\theta}+J_w\ddot{\phi}-Mgl\sin\theta=Q_\theta
$$

$$
J_w(\ddot{\theta}+\ddot{\phi})=Q_\phi
$$

The motor torque is internal to the complete mechanical assembly.

For the relative wheel coordinate, its generalized virtual-work contributions are:

$$
Q_\theta^{motor}=0
$$

$$
Q_\phi^{motor}=\tau_m
$$

The motor torque must not be applied again as an additional equal-and-opposite generalized force. Doing so would double-count the internal motor torque.

### 2.5 Friction and External Disturbance

Pivot viscous friction and external disturbance torque act on the body.

Relative wheel bearing friction acts on the relative wheel coordinate.

The generalized forces are:

$$
Q_\theta=-b_\theta\dot{\theta}+\tau_d
$$

$$
Q_\phi=\tau_m-b_w\dot{\phi}
$$

Substituting these terms into the Euler-Lagrange equations and solving for the accelerations gives the nonlinear mechanical model.

### 2.6 Final Nonlinear Equations

The body angular acceleration is:

$$
\boxed{\ddot{\theta}=\frac{Mgl\sin\theta-\tau_m-b_\theta\dot{\theta}+b_w\dot{\phi}+\tau_d}{J_0-J_w}}
$$

The relative wheel angular acceleration is:

$$
\boxed{\ddot{\phi}=\frac{\tau_m-b_w\dot{\phi}}{J_w}-\ddot{\theta}}
$$

These are the equations used by the mechanical simulation for the direct-drive configuration.

### 2.7 Ideal Frictionless Model

The ideal model is obtained by setting:

$$
b_\theta=0,\qquad b_w=0,\qquad \tau_d=0
$$

Therefore:

$$
\ddot{\theta}=\frac{Mgl\sin\theta-\tau_m}{J_0-J_w}
$$

$$
\ddot{\phi}=\frac{\tau_m}{J_w}-\ddot{\theta}
$$

The upright equilibrium is open-loop unstable under the selected physical configuration.

---

## 3. Nonlinear State-Space Model

The mechanical state vector is defined as:

$$
x_m=\begin{bmatrix}\theta\\\dot{\theta}\\\dot{\phi}\end{bmatrix}
$$

The state derivatives are:

$$
\dot{x}_m=\begin{bmatrix}\dot{\theta}\\\ddot{\theta}\\\ddot{\phi}\end{bmatrix}
$$

The corresponding equations are implemented in:

- `Models/reactionWheelMechanicalPlant.m`
- `Models/reactionWheelStateSpace.m`

When the PMSM model is enabled, the simulation additionally propagates:

- Relative wheel position `phi`.
- d-axis current `id`.
- q-axis current `iq`.
- d-axis PI integrator state.
- q-axis PI integrator state.

The relative rotor position is integrated from the motor-relative angular velocity.

The electrical current states are updated using the PMSM dq equations.

---

## 4. PMSM Electrical Model and Field-Oriented Control

The primary motor configuration is a three-phase Surface Permanent Magnet Synchronous Motor (SPMSM).

The PMSM is initially modeled using its rotating reference frame (dq model).

### 4.1 Electromagnetic Torque

The electromagnetic torque is:

$$
\boxed{\tau_e=\frac{3}{2}p\left[\psi_f i_q+(L_d-L_q)i_di_q\right]}
$$

where:

- `psi_f` is the permanent magnet flux linkage.
- `id` is the direct-axis current.
- `iq` is the quadrature-axis current.
- `Ld` and `Lq` are the d-axis and q-axis inductances.

For the initial non-salient SPMSM configuration:

$$
L_d=L_q
$$

Therefore:

$$
\boxed{\tau_e=\frac{3}{2}p\psi_f i_q}
$$

The q-axis current primarily controls the motor torque under this operating strategy.

### 4.2 dq Electrical Dynamics

The d-axis electrical equation is:

$$
L_d\frac{di_d}{dt}=v_d-R_s i_d+\omega_eL_qi_q
$$

The q-axis electrical equation is:

$$
L_q\frac{di_q}{dt}=v_q-R_s i_q-\omega_e(L_di_d+\psi_f)
$$

The electrical speed is based on the motor rotor speed relative to the stator.

For direct drive:

$$
\omega_e=p\dot{\phi}
$$

### 4.3 FOC Architecture

The Field-Oriented Control architecture includes:

1. Three-phase current measurement or reconstruction.
2. Clarke transformation.
3. Park transformation.
4. d-axis PI current controller.
5. q-axis PI current controller.
6. d/q decoupling compensation.
7. Voltage vector saturation.
8. PI anti-windup.
9. Inverse Park transformation.
10. Space Vector Pulse Width Modulation (SVPWM).
11. Inverter voltage generation.
12. PMSM electrical dynamics.
13. Rotor position and speed feedback.

The initial SPMSM control strategy uses:

$$
i_{d,ref}=0
$$

The fuzzy torque reference is converted into a q-axis current reference.

For direct drive:

$$
i_{q,ref}=\frac{\tau_{m,ref}}{\frac{3}{2}p\psi_f}
$$

This reference is limited by the permitted current and torque limits.

### 4.4 Inverter Models

Two inverter representations are considered.

**A. Averaged inverter model**

The averaged inverter is the default configuration.

Its SVPWM linear modulation vector limit is:

$$
V_{max}=\frac{V_{dc}}{\sqrt{3}}
$$

This model is intended for efficient system-level simulation and controller evaluation.

**B. Switching-level inverter model**

The optional switching configuration uses a two-level inverter with min-max common-mode injection, providing an SVPWM-equivalent zero-sequence voltage implementation.

The switching model is not intended to represent detailed semiconductor thermal behavior, dead time, reverse recovery, or device parasitics.

For sufficient switching-carrier resolution, use:

$$
T_{s,FOC}\leq\frac{1}{20f_{sw}}
$$

The FOC sampling time must be selected according to the chosen inverter model and switching frequency.

### 4.5 Electrical Model Limitations

The PMSM plant is solved directly in dq coordinates.

Three-phase currents are reconstructed from the dq currents and passed through Clarke and Park transformations as part of the feedback architecture verification.

These transformations perform coordinate conversion. They do not represent an independent three-phase electrical plant.

---

## 5. Mamdani Fuzzy PD Controller

The primary stabilizing controller is a Type-1 Mamdani Fuzzy PD controller.

Its inputs are the body angular error and angular velocity error.

### 5.1 Controller Inputs

The angular error is:

$$
e_\theta=\theta-\theta_{ref}
$$

The angular velocity error is:

$$
e_{\dot{\theta}}=\dot{\theta}-\dot{\theta}_{ref}
$$

For the constant upright reference:

$$
\theta_{ref}=0,\qquad \dot{\theta}_{ref}=0
$$

The normalized inputs are:

$$
E=\min\left(1,\max\left(-1,S_e e_\theta\right)\right)
$$

$$
D=\min\left(1,\max\left(-1,S_d e_{\dot{\theta}}\right)\right)
$$

### 5.2 Controller Output

The normalized fuzzy output is converted into a motor torque reference:

$$
\boxed{\tau_{m,ref}=S_\tau U}
$$

The final reference is limited by the configured actuator and wheel torque constraints.

The positive torque convention is consistent with the mechanical equations: positive motor torque accelerates the wheel in the positive direction and generates an opposing reaction effect on the body.

### 5.3 Membership Functions

The controller uses seven linguistic variables:

- NB: Negative Big
- NM: Negative Medium
- NS: Negative Small
- ZE: Zero
- PS: Positive Small
- PM: Positive Medium
- PB: Positive Big

Each input has seven membership functions, and the output has seven membership functions.

The internal membership sets are triangular, while the boundary sets are trapezoidal.

The dashboard exposes the membership support adjustment parameter `mfWidthScale`, with an editable range of 0.65 to 1.50.

### 5.4 Rule Base

The complete rule base contains:

$$
7\times7=49\text{ rules}
$$

The rule matrix is available in:

- `Controllers/Fuzzy_49_Rule_Matrix.csv`
- `Controllers/Mamdani_Fuzzy_PD.fis`

### 5.5 Fuzzy Inference Configuration

| Setting | Configuration |
|---|---|
| FIS Type | Mamdani |
| AND | Minimum |
| OR | Maximum |
| Implication | Minimum |
| Aggregation | Maximum |
| Defuzzification | Centroid |

A custom MATLAB Mamdani inference implementation is provided so that the controller can operate without the Fuzzy Logic Toolbox.

---

## 6. Contact Feasibility and Modeling Assumptions

The primary mechanical model assumes an ideal fixed corner pivot.

The pivot is treated as a fixed support point, and the main mechanical equations do not include compliant contact, impact dynamics, or corner deformation.

An optional contact-feasibility check is implemented in:

`Models/contactFeasibility.m`

The function estimates the ground reaction forces required to constrain the pivot using the center-of-mass translational acceleration.

It evaluates the following conditions.

**Normal-force feasibility**

The estimated normal reaction force must remain physically admissible.

**Ground friction feasibility**

The tangential reaction force must satisfy the Coulomb friction-cone condition:

$$
\boxed{|F_t|\leq\mu N}
$$

where:

- `Ft` is the tangential contact force.
- `N` is the normal contact force.
- `mu` is the ground friction coefficient.

This check is a contact-feasibility indicator only. It is not a compliant-contact model or a complete impact simulation.

---

## 7. Implementation References

The main model components are organized as follows:

| Component | MATLAB implementation |
|---|---|
| Physical parameters | `Parameters/` |
| Nonlinear mechanical plant | `Models/reactionWheelMechanicalPlant.m` |
| Mechanical state-space model | `Models/reactionWheelStateSpace.m` |
| PMSM dq model | `Models/pmsmDQModel.m` |
| Sensor model | `Models/sensorModel.m` |
| Mamdani FIS construction | `Controllers/buildMamdaniFIS.m` |
| Fuzzy PD controller | `Controllers/fuzzyPDController.m` |
| FOC controller | `Controllers/focController.m` |
| PID controller | `Controllers/pidController.m` |
| LQR controller | `Controllers/lqrController.m` |
| Simulation engine | `Simulation/runSimulation.m` |
| Simulink model | `Simulink/ReactionWheel_1D.slx` |
| Automated tests | `Tests/` |

All default physical and electrical parameter values are illustrative simulation parameters, not measured hardware specifications.

Actual hardware implementation requires experimental parameter identification, actuator verification, and contact-condition validation.

