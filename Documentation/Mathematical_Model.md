# Mathematical model and sign conventions

## 1. Coordinates

Clockwise body rotation is positive. `theta` is the body angle from the vertical reference; `phi` is wheel rotation relative to the body and motor stator. Thus:

- Absolute wheel angle: `alpha_w = theta + phi`.
- Absolute wheel speed: `omega_w_abs = theta_dot + phi_dot`.
- Motor mechanical rotor speed (direct drive): `omega_m = phi_dot`.
- Electrical rotor angle: `theta_e = p*phi + theta0`.
- Electrical speed: `omega_e = p*phi_dot`.

The electrical rotor angle must never use `theta+phi`. For a non-unity gearbox, `gearRatio` is defined as motor speed divided by wheel speed: motor speed is `gearRatio*phi_dot`, and wheel torque is `gearRatio*efficiency*motorTorque`. Reflected rotor/gear inertia must also be identified and included in `J0/Jw` before using a real gearbox.

## 2. Lagrangian derivation

The kinetic energy is

\[
T=\frac12(J_0-J_w)\dot\theta^2+\frac12J_w(\dot\theta+\dot\phi)^2
\]

and potential energy is

\[
V=Mgl\cos\theta, \qquad L=T-V.
\]

The generalized-coordinate inertia matrix is

\[
\mathbf M_q=\begin{bmatrix}J_0&J_w\\J_w&J_w\end{bmatrix}.
\]

The Euler-Lagrange equations are

\[
J_0\ddot\theta+J_w\ddot\phi-Mgl\sin\theta=Q_\theta,
\]

\[
J_w(\ddot\theta+\ddot\phi)=Q_\phi.
\]

The motor torque is internal. With the relative wheel coordinate, the correct generalized virtual-work terms are `Q_theta=0` and `Q_phi=tau_m`. The pivot damping and external disturbance are applied to the body; relative wheel-bearing friction is applied to the relative coordinate:

\[
Q_\theta=-b_\theta\dot\theta+\tau_d,
\qquad Q_\phi=\tau_m-b_w\dot\phi.
\]

Solving the two equations gives

\[
\ddot\theta=\frac{Mgl\sin\theta-\tau_m-b_\theta\dot\theta+b_w\dot\phi+\tau_d}{J_0-J_w},
\]

\[
\ddot\phi=\frac{\tau_m-b_w\dot\phi}{J_w}-\ddot\theta.
\]

The ideal model is obtained by setting both damping coefficients to zero. The project checks `J0>Jw>0`; this is necessary for the stated inertia partition.

## 3. State-space implementation

The mechanical state is

\[
x=[\theta,\dot\theta,\dot\phi]^T,
\qquad \dot x=[\dot\theta,\ddot\theta,\ddot\phi]^T.
\]

When the PMSM model is enabled, `phi`, `id`, and `iq` are also propagated, along with the two PI integrator states. `Models/reactionWheelMechanicalPlant.m` implements the nonlinear mechanical derivatives; `Models/pmsmDQModel.m` implements the PMSM dq equations.

## 4. PMSM and FOC

The torque equation is

\[
\tau_e=\frac32p[\psi_f i_q+(L_d-L_q)i_di_q].
\]

The dq voltage model is

\[
L_d\dot i_d=v_d-R_si_d+\omega_eL_qi_q,
\]

\[
L_q\dot i_q=v_q-R_si_q-\omega_e(L_di_d+\psi_f).
\]

The initial strategy is surface-PMSM `id_ref=0`. The FOC includes q-current reference conversion, d/q PI loops, decoupling, vector voltage saturation, PI back-calculation anti-windup and current/speed limits. Simulated phase currents are reconstructed from dq values, then passed through Clarke and Park transforms as a sensor/feedback architecture check. Because the plant is solved directly in dq coordinates, these transforms are an exact coordinate conversion rather than independent phase-current dynamics.

The averaged inverter defaults to the SVPWM linear modulation vector bound `Vdc/sqrt(3)`. The optional switching mode creates a two-level switched voltage with min-max common-mode injection (SVPWM-equivalent zero-sequence injection). It is not a semiconductor thermal, dead-time, reverse-recovery or parasitic model. For useful carrier resolution, use `TsFOC <= 1/(20*switchingFrequency)`.

## 5. Fuzzy PD controller

Inputs are `E=clip(Se*(theta-theta_ref),-1,1)` and `D=clip(Sd*(theta_dot-theta_ref_dot),-1,1)`. Output is `tau_ref=Stau*U`, saturated by the motor/wheel torque limit. Each input and output uses NB, NM, NS, ZE, PS, PM and PB. The internal sets are triangular and the boundary sets trapezoidal. The dashboard exposes `mfWidthScale` (0.65–1.50) to widen or narrow membership supports while keeping the normalized universe covered. The complete 49-rule matrix is in `Controllers/Fuzzy_49_Rule_Matrix.csv`; the importable FIS is `Controllers/Mamdani_Fuzzy_PD.fis`.

Inference: Mamdani; AND=min; OR=max; implication=min; aggregation=max; defuzzification=centroid. The MATLAB fallback evaluates the same Mamdani surface without requiring Fuzzy Logic Toolbox.

## 6. Contact feasibility

The main model assumes an ideal fixed corner pivot. `Models/contactFeasibility.m` estimates the reaction force required to constrain the pivot using center-of-mass translational acceleration. It reports normal-force feasibility and the friction-cone condition `abs(Ft) <= mu*N`. This is a feasibility indicator, not a compliant-contact or impact model.
