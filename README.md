# Reaction Wheel Corner-Balancing Robot (DIA42B10W21A + MATLAB Fuzzy Toolbox)

A clean, streamlined MATLAB/Simulink study project built specifically for your real hardware:
- **Frame:** 120 × 120 mm hollow square (60 g) on a fixed corner bearing pivot with **±32° V-shaped end-stop rails**
- **Wheel:** 105 mm diameter, 3-spoke, 160 g ($I_w = 2.0\text{–}3.5 \times 10^{-4}\text{ kg}\cdot\text{m}^2$)
- **Motor:** MinebeaMitsumi **DIA42B10W21A** (150 g, 24 V offboard supply, 8-pin built-in driver, ~3900 RPM, ~100 mN·m peak)
- **Control & Sensors:** **Arduino Uno** (200 Hz loop, 8-bit PWM, offboard on baseplate) + **HW-290 (MPU-6050)** complementary filter + motor FG/encoder speed
- **Controllers:** **PID**, **Native MATLAB Fuzzy Logic Toolbox** (`mamfis` + `evalfis` + `.fis`), and **LQR**

---

## 1. Study Guide: File-by-File Map (Only 15 `.m` Files + 1 `.fis` File)

Read the project in this order to understand every piece quickly:

| Order | File | What It Does |
|---:|---|---|
| **1** | [`Parameters/dia42Parameters.m`](Parameters/dia42Parameters.m) | All physical masses, $J_0$, $J_w$, DIA42 electrical constants, HW-290 noise/filter, V-stop angle, and tuned PID / Fuzzy / LQR gains |
| **2** | [`Models/mechanicalPlant.m`](Models/mechanicalPlant.m) | Nonlinear 1D corner-balancer differential equations + upright state-space matrices $(A, B)$ |
| **3** | [`Models/dia42MotorDriver.m`](Models/dia42MotorDriver.m) | 24 V DIA42 built-in driver: back-EMF feedforward, 8-bit PWM (0–255), CW/CCW 1.5 ms blanking, 10% deadband, active `BRAKE` safety shutoff, RL current + 3 A OCP |
| **4** | [`Models/hw290Estimator.m`](Models/hw290Estimator.m) | 200 Hz MPU-6050 accelerometer + gyro bias/noise + complementary filter ($\alpha = 0.98$) + quantized encoder speed |
| **5** | [`Controllers/DIA42_Fuzzy_PD.fis`](Controllers/DIA42_Fuzzy_PD.fis) | Native MATLAB Fuzzy Logic Toolbox file (2 inputs, 1 output, 5 MFs `NB..PB`, 25 rules) |
| **6** | [`Controllers/createFuzzyFIS.m`](Controllers/createFuzzyFIS.m) | Programmatically creates `DIA42_Fuzzy_PD.fis` using `mamfis`, `addInput`, `addMF`, `addRule`, `writeFIS` |
| **7** | [`Controllers/fuzzyController.m`](Controllers/fuzzyController.m) | Calls native `evalfis(fis, [E, D])` + scales torque & wheel desaturation `Kw*phiDot` |
| **8** | [`Controllers/pidController.m`](Controllers/pidController.m) | Discrete PID + back-calculation anti-windup + wheel desaturation `Kw*phiDot` |
| **9** | [`Controllers/lqrController.m`](Controllers/lqrController.m) | Optimal LQR using Control System Toolbox `lqr(A,B,Q,R)` (with verified CARE fallback) |
| **10** | [`Simulation/simulateStep.m`](Simulation/simulateStep.m) | Single 200 Hz Arduino tick + 10 RK4/driver sub-steps + ±32° V-stop rail contact |
| **11** | [`Simulation/simulateRobot.m`](Simulation/simulateRobot.m) | Runs a full simulation and computes settling time, overshoot, RMS error, max RPM, torque, current |
| **12** | [`Simulation/compareControllers.m`](Simulation/compareControllers.m) | Benchmarks PID vs. Native Fuzzy Toolbox vs. LQR across 4 scenarios and saves 5 PNG plots |
| **13** | [`Simulation/buildDashboard.m`](Simulation/buildDashboard.m) | Interactive 2D rig animation (with V-stops & 3-spoke wheel), live knobs, and Fuzzy Designer launcher |
| **14** | [`Simulink/rwSimulinkSFunction.m`](Simulink/rwSimulinkSFunction.m) & [`Simulink/buildSimulinkModel.m`](Simulink/buildSimulinkModel.m) | Generates `Simulink/ReactionWheel_DIA42.slx` with visual PID, native `Fuzzy Logic Controller`, and LQR blocks |
| **15** | [`Tests/runVerification.m`](Tests/runVerification.m) | Automated sanity checks for plant signs, DIA42 driver, native `readfis`/`evalfis`, V-stops, and all 3 controllers |

**Top-level 1-click scripts:**
- `runComparison` — Runs PID vs. Fuzzy vs. LQR and generates all 5 graphs in `Results/plots/`
- `openFuzzyDesigner` — Opens `Controllers/DIA42_Fuzzy_PD.fis` in MATLAB's **Fuzzy Logic Designer** app
- `openDashboard` — Launches the interactive 2D simulator
- `openSimulink` — Builds and opens the visual Simulink model `Simulink/ReactionWheel_DIA42.slx`

---

## 2. How to Use MATLAB Fuzzy Logic Toolbox in This Project

Your project uses MATLAB's built-in **Fuzzy Logic Toolbox** directly (no custom fuzzy math):

### A. Open & Edit the Controller Visually (`fuzzyLogicDesigner`)
1. In MATLAB Command Window, run:
   ```matlab
   openFuzzyDesigner
   ```
2. Inside the **Fuzzy Logic Designer** app:
   - Click **Error**, **ErrorRate**, or **Torque** to inspect or reshape the 5 membership functions (`NB`, `NS`, `ZE`, `PS`, `PB`).
   - Open **Rule Editor** to view or modify the **25 rules** (for example, adjusting derivative braking or changing rule weights).
   - Open **Control Surface** or **Rule Inference** to see live 3D surface changes as you edit.
3. Save your edits back to the project:
   - Click **Export → Export Fuzzy Inference System to File** and overwrite `Controllers/DIA42_Fuzzy_PD.fis`.
4. Test your updated `.fis` immediately:
   - Run `runComparison` to re-plot PID vs. your edited Fuzzy vs. LQR, **or** click **Reload .fis** inside `openDashboard`.

### B. Tune Input/Output Scaling Outside the `.fis`
Because `DIA42_Fuzzy_PD.fis` uses normalized `[-1, 1]` universes:
- `p.fuzzy.Se = 14.0` maps ±4.1° tilt error to `±1`
- `p.fuzzy.Sd = 1.0` maps ±57°/s body rate to `±1`
- `p.fuzzy.Stau = 0.200` scales normalized output to N·m (clamped at ±0.100 N·m motor limit)
- `p.fuzzy.Kw = 0.0020` gently pulls wheel speed back to 0 RPM

### C. Use in Simulink's Built-In Fuzzy Logic Controller Block
If you want to wire MATLAB's built-in Simulink **Fuzzy Logic Controller** block (`fuzblock/Fuzzy Logic Controller`) into your own `.slx` diagram:
1. Load the FIS into the MATLAB workspace: `fis = readfis('Controllers/DIA42_Fuzzy_PD.fis');`
2. Set the block's **FIS name** parameter to `fis`.
3. Feed `[Se * theta; Sd * thetaDot]` into the block's input mux, multiply its output by `Stau`, and add `Kw * phiDot`.

---

## 3. DIA42B10W21A 8-Pin Hardware Wiring Summary

| Pin | Signal | Arduino / Power Connection |
|---:|---|---|
| **1** | `VM (24V)` | Offboard 24 VDC supply (+) |
| **2** | `GND` | Common GND (24 V supply + Arduino GND) |
| **3** | `BRAKE` | Digital pin (e.g. `D7`) — **keep OFF during balancing**; assert only if `|theta| > 32 deg` |
| **4** | `PWM` | PWM pin (`D9` or `D10`), `analogWrite` 0–255 (10%–100% usable duty) |
| **5** | `CW/CCW` | Digital pin (`D8`) for direction |
| **6** | `Vcc (5V)` | Regulated 5 VDC from Arduino / 5 V rail |
| **7–8** | `ENC B / ENC A (FG)` | Interrupt pin `D2` / `D3` for wheel speed $\hat{\dot\phi}$ |

- **HW-290 (MPU-6050):** `VIN -> 5V`, `GND -> GND`, `SDA -> A4`, `SCL -> A5` (400 kHz I2C, complementary filter $\alpha = 0.98$ at $T_s = 5\text{ ms}$).

---

## 4. Quick Start in MATLAB

```matlab
runVerification   % Verify equations, DIA42 driver, native .fis, V-stops & all 3 controllers
runComparison     % Plot & export all 5 PID vs. Fuzzy vs. LQR comparison graphs
openFuzzyDesigner % Inspect/tune DIA42_Fuzzy_PD.fis visually in Fuzzy Logic Toolbox
openDashboard     % Run interactive 2D test-stand simulator
openSimulink      % Build & open Simulink/ReactionWheel_DIA42.slx
```
