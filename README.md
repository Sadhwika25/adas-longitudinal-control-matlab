# ADAS Longitudinal Vehicle Control & Collision Avoidance Simulation (MATLAB & Simulink)

![MATLAB](https://img.shields.io/badge/MATLAB-R2020b%2B-blue.svg)
![Simulink](https://img.shields.io/badge/Simulink-Stateflow-orange.svg)
![Domain](https://img.shields.io/badge/Domain-Automotive%20%7C%20ADAS%20%7C%20Control%20Systems-green.svg)
![License](https://img.shields.io/badge/License-MIT-brightgreen.svg)

A closed-loop, discrete-time **1D Longitudinal Vehicle Dynamics & ADAS Simulation** implemented in **MATLAB** and **Simulink/Stateflow**. The system integrates **Adaptive Cruise Control (ACC)** and **Autonomous Emergency Braking (AEB)** with strict priority state-machine switching, dynamic headway policies (ISO 15622), and Time-to-Collision (TTC) risk assessment across 6 dynamic traffic scenarios.

---

## 📌 Features & Highlights

- **Closed-Loop Discrete Kinematics:** Explicit position ($x = x_0 + v_0 t + \frac{1}{2}a t^2$) and velocity numerical integration with non-reversal constraints.
- **Hierarchical 3-State ADAS State Machine:**
  - `State 1: Free Cruise` — Proportional speed tracking ($v \to v_{\text{target}}$).
  - `State 2: Safe-Gap Following` — Proportional-Derivative (PD) distance error and relative velocity damping.
  - `State 3: Autonomous Emergency Braking (AEB)` — Safety-critical override commanding maximum deceleration ($-7.0\text{ m/s}^2$).
- **Dynamic Headway Formulation:** ISO 15622 constant time-gap policy ($d_{\text{safe}} = d_0 + T_h \cdot v$).
- **Simulink & Stateflow Integration:** Includes an automated builder script (`build_acc_simulink_model.m`) to generate and simulate the complete `.slx` block diagram and Stateflow chart.
- **Actuator Realism:** Physical saturation bounds ($-7.0\text{ to }+2.5\text{ m/s}^2$) and slew-rate limiting (jerk constraint $\le 8.0\text{ m/s}^3$).
- **Multi-Scenario Validation:** Tested against 6 distinct traffic profiles with automated performance metric extraction and **0% collision rate**.

---

## 🏗️ System Architecture

```
                      TRAFFIC SCENARIO
                             │
                  Lead Vehicle Kinematics
                  (x_lead, v_lead, a_lead)
                             │
                             ▼
             ┌───────────────────────────────┐
             │      Relative Kinematics      │
             │  distance  = x_lead - x_ego   │
             │  rel_speed = v_ego - v_lead   │
             │  TTC       = dist / rel_speed │
             │  d_safe    = d0 + Th * v_ego  │
             └───────────────┬───────────────┘
                             │
                             ▼
             ┌───────────────────────────────┐
             │    Stateflow State Machine    │
             │                               │
             │  Priority 1: TTC < 1.5s       │
             │              ──► STATE 3: AEB │
             │  Priority 2: dist < d_safe    │
             │              ──► STATE 2: ACC │
             │  Priority 3: dist >= d_safe   │
             │              ──► STATE 1: CC  │
             └───────────────┬───────────────┘
                             │
                             ▼
             ┌───────────────────────────────┐
             │   Actuator & Jerk Limiting    │
             │  -7.0 <= a_cmd <= +2.5 m/s^2  │
             │  |da/dt| <= 8.0 m/s^3         │
             └───────────────┬───────────────┘
                             │
                             ▼
             ┌───────────────────────────────┐
             │     Ego Vehicle Dynamics      │
             │  x(k+1) = x + v*dt + 0.5*a*dt^2
             │  v(k+1) = max(0, v + a*dt)    │
             └───────────────┬───────────────┘
                             │
                             ▼
                     (Feedback Loop)
```

---

## 🚦 Traffic Scenarios Evaluated

1. **Scenario 1 — Free Cruising:** Open road, ego vehicle accelerates smoothly to set speed ($80\text{ km/h}$).
2. **Scenario 2 — Normal Safe Following:** Slower lead car ($43\text{ km/h}$); ego transitions to Following mode and maintains steady safe gap ($d \approx 31.6\text{ m}$).
3. **Scenario 3 — Moderate Lead Braking:** Lead decelerates at $-3.0\text{ m/s}^2$; ACC handles deceleration smoothly without triggering AEB.
4. **Scenario 4 — Sudden Hard Lead Braking:** Lead hard-brakes at $-5.0\text{ m/s}^2$; TTC drops below $1.5\text{ s}$, triggering AEB and stopping with a safe distance margin.
5. **Scenario 5 — Lead Brakes to Complete Stop:** Lead vehicle stops ($v = 0$); ego executes full emergency stop with zero collision and zero roll-back.
6. **Scenario 6 — Lead Accelerates Away:** Lead car speeds up; ego transitions back from Following to Free Cruise.

---

## 📊 Telemetry Output

Running `adas_longitudinal_sim.m` produces a 5-panel telemetry figure for every scenario:
1. **Vehicle Speeds (km/h):** Ego speed vs. Lead speed vs. Set-speed.
2. **Separation Distance (m):** Actual distance vs. $d_{\text{safe}}$ vs. AEB critical threshold ($12\text{ m}$).
3. **Time-to-Collision (TTC):** Real-time TTC with Warning ($3.0\text{ s}$) and Critical ($1.5\text{ s}$) safety bounds.
4. **Acceleration ($\text{m/s}^2$):** Ego acceleration profile demonstrating jerk-limited transients.
5. **ADAS Control State:** Visual history of state transitions (`1: Free Cruise`, `2: Following`, `3: AEB`).

---

## 🚀 How to Run in MATLAB

1. Clone this repository in MATLAB (or MATLAB Online):
   ```matlab
   !git clone https://github.com/Sadhwika25/adas-longitudinal-control-matlab.git
   cd adas-longitudinal-control-matlab
   ```
2. Run the main simulation script:
   ```matlab
   adas_longitudinal_sim
   ```
3. To generate the **Simulink & Stateflow Model (`.slx`)**:
   ```matlab
   build_acc_simulink_model
   ```

---

## 📄 License
This project is open-source under the [MIT License](LICENSE).
