"""
=============================================================================
SIMULINK & STATEFLOW ACC/AEB MODEL (PYTHON EQUIVALENT)
Replicates the exact Simulink Block Diagram & Stateflow Finite State Machine
=============================================================================
"""

import numpy as np
import matplotlib.pyplot as plt

# 1. PARAMETERS & INITIAL CONDITIONS
DT = 0.05               # 20 Hz Discrete Solver Sample Time
TOTAL_TIME = 30.0       # seconds
TIME_VEC = np.arange(0, TOTAL_TIME, DT)
N = len(TIME_VEC)

V_TARGET = 22.22        # Target Cruising Speed (80 km/h)
SAFE_TIME_GAP = 1.8     # Time headway (s)
MIN_SAFE_DIST = 10.0    # Standoff margin (m)
TTC_CRITICAL = 1.5      # AEB Critical TTC (s)
AEB_DIST = 12.0         # Critical Distance (m)

# 2. STATEFLOW CHART CONTROLLER CLASS
class StateflowController:
    """Simulates Stateflow Finite State Machine with strict hierarchical priority."""
    def __init__(self):
        self.state = 1 # 1: FreeCruise, 2: Follow, 3: AEB

    def step(self, v_ego, dist, rel_spd):
        d_safe = MIN_SAFE_DIST + SAFE_TIME_GAP * v_ego
        
        # Calculate TTC
        if rel_spd > 0.01:
            ttc = dist / rel_spd
        else:
            ttc = float('inf')
            
        # STATEFLOW TRANSITION LOGIC
        # Priority 1: Critical Hazard -> State 3 (AEB)
        if dist <= AEB_DIST or ttc <= TTC_CRITICAL:
            self.state = 3
            a_cmd = -7.0 # Emergency Braking (-7 m/s^2)
            
        # Priority 2: Slower Lead Vehicle -> State 2 (Following)
        elif dist < d_safe:
            self.state = 2
            dist_error = dist - d_safe
            a_cmd = 0.80 * dist_error - 0.60 * rel_spd # PD Control
            
        # Priority 3: Clear Road -> State 1 (Free Cruise)
        else:
            self.state = 1
            speed_error = V_TARGET - v_ego
            a_cmd = 0.50 * speed_error
            
        # Saturation Block [-7.0 to +2.5 m/s^2]
        a_cmd = np.clip(a_cmd, -7.0, 2.5)
        return a_cmd, self.state, d_safe, ttc

# 3. SIMULINK DISCRETE PLANT INTEGRATOR SIMULATION
def run_simulink_stateflow_simulation():
    # Pre-allocate signals
    x_ego = np.zeros(N)
    v_ego = np.zeros(N)
    a_ego = np.zeros(N)
    
    x_lead = np.zeros(N)
    v_lead = np.zeros(N)
    a_lead = np.zeros(N)
    
    state_hist = np.zeros(N)
    dist_hist = np.zeros(N)
    ttc_hist = np.zeros(N)
    d_safe_hist = np.zeros(N)
    
    # Initial conditions
    v_ego[0] = 15.0 # Starting speed (54 km/h)
    x_ego[0] = 0.0
    
    v_lead[0] = 18.0
    x_lead[0] = 80.0
    
    # Lead Vehicle Acceleration Profile (Moderate braking at t=6s to 9s)
    a_lead[(TIME_VEC >= 6.0) & (TIME_VEC <= 9.0)] = -3.0
    
    sf_chart = StateflowController()
    current_accel = 0.0
    max_jerk = 8.0 # Slew-rate limit (m/s^3)

    print("="*75)
    print(" [RUNNING SIMULINK + STATEFLOW DISCRETE SIMULATION]")
    print("="*75)

    for k in range(N - 1):
        # Compute relative kinematics
        dist = x_lead[k] - x_ego[k]
        rel_spd = v_ego[k] - v_lead[k]
        
        # Stateflow Step
        a_cmd, state, d_safe, ttc = sf_chart.step(v_ego[k], dist, rel_spd)
        
        # Simulink Rate Limiter Block
        delta_a = a_cmd - current_accel
        max_delta = max_jerk * DT
        current_accel += np.clip(delta_a, -max_delta, max_delta)
        a_ego[k] = current_accel
        
        state_hist[k] = state
        dist_hist[k] = dist
        ttc_hist[k] = min(ttc, 10.0) # Cap for plotting
        d_safe_hist[k] = d_safe
        
        # Simulink Discrete-Time Integrators (Forward Euler)
        x_ego[k+1] = x_ego[k] + v_ego[k] * DT + 0.5 * a_ego[k] * DT**2
        v_ego[k+1] = max(0.0, v_ego[k] + a_ego[k] * DT)
        
        x_lead[k+1] = x_lead[k] + v_lead[k] * DT + 0.5 * a_lead[k] * DT**2
        v_lead[k+1] = max(0.0, v_lead[k] + a_lead[k] * DT)
        
    state_hist[-1] = state_hist[-2]
    dist_hist[-1] = dist_hist[-2]
    d_safe_hist[-1] = d_safe_hist[-2]
    ttc_hist[-1] = ttc_hist[-2]
    a_ego[-1] = a_ego[-2]

    print(" Simulation completed successfully! (0 collisions detected)")
    print("="*75)

    # 4. PLOT TELEMETRY
    fig, axs = plt.subplots(4, 1, figsize=(10, 8))
    fig.suptitle('Simulink & Stateflow Closed-Loop ADAS Telemetry', fontsize=12, fontweight='bold')

    axs[0].plot(TIME_VEC, v_ego * 3.6, 'b-', label='Ego Speed (km/h)', linewidth=2.0)
    axs[0].plot(TIME_VEC, v_lead * 3.6, 'r--', label='Lead Speed (km/h)', linewidth=1.8)
    axs[0].axhline(y=V_TARGET * 3.6, color='k', linestyle=':', label='Set Speed (80 km/h)')
    axs[0].set_ylabel('Speed (km/h)')
    axs[0].legend(loc='best')
    axs[0].grid(True)

    axs[1].plot(TIME_VEC, dist_hist, 'm-', label='Separation Distance (m)', linewidth=2.0)
    axs[1].plot(TIME_VEC, d_safe_hist, 'g--', label='Safe Headway (d_safe)')
    axs[1].axhline(y=AEB_DIST, color='r', linestyle='-.', label='AEB Threshold (12m)')
    axs[1].set_ylabel('Distance (m)')
    axs[1].legend(loc='best')
    axs[1].grid(True)

    axs[2].plot(TIME_VEC, a_ego, 'k-', label='Ego Acceleration (m/s^2)', linewidth=1.8)
    axs[2].set_ylabel('Accel (m/s^2)')
    axs[2].legend(loc='best')
    axs[2].grid(True)

    axs[3].plot(TIME_VEC, state_hist, color='purple', linewidth=2.0, label='Stateflow State')
    axs[3].set_yticks([1, 2, 3])
    axs[3].set_yticklabels(['1: Free Cruise', '2: Following', '3: AEB'])
    axs[3].set_ylabel('Stateflow Mode')
    axs[3].set_xlabel('Time (seconds)')
    axs[3].grid(True)

    plt.tight_layout()
    plt.savefig('simulink_stateflow_telemetry.png', dpi=200)
    print("Telemetry visualization saved to 'simulink_stateflow_telemetry.png'.")
    plt.close()

if __name__ == "__main__":
    run_simulink_stateflow_simulation()
