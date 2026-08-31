%% =========================================================================
%  ADAS LONGITUDINAL VEHICLE CONTROL & COLLISION AVOIDANCE SIMULATION (V3)
%  Author: Samineni Sadhwika
%  Discipline: Mechanical & Aerospace Engineering, IIT Hyderabad
%  Target Domain: Automotive Engineering, Control Systems, ADAS & HIL
% =========================================================================
%
% ARCHITECTURE OVERVIEW:
%  1. Multi-scenario lead vehicle acceleration/velocity profile generation.
%  2. Closed-loop discrete-time simulation of 1D longitudinal kinematics.
%  3. Hierarchical ADAS logic:
%       - Priority 1: Autonomous Emergency Braking (AEB)
%       - Priority 2: Safe-Gap Distance Following Control (ACC)
%       - Priority 3: Free Speed Cruising Control (CC)
%  4. Actuator rate-limiting (jerk constraint) & physical acceleration bounds.
%  5. Explicit collision detection and multi-scenario quantitative evaluation.
%  6. High-fidelity 5-panel telemetry plotting for every scenario.
% =========================================================================

clear; clc; close all;

%% =========================================================================
%  SECTION 1: SIMULATION & TIMING PARAMETERS
% =========================================================================
total_time = 30.0;          % Total simulation duration per scenario (seconds)
dt         = 0.05;          % Discrete time step: 50 ms (typical 20 Hz ADAS loop)
time_vec   = 0:dt:total_time;
N          = length(time_vec);

%% =========================================================================
%  SECTION 2: EGO (OUR) VEHICLE PARAMETERS
% =========================================================================
m_ego          = 1500;      % Mass of ego vehicle (kg) - standard sedan
v_ego_initial  = 15.0;      % Initial speed of ego vehicle (m/s) (~54 km/h)
v_target       = 22.22;     % Desired cruising set-speed (m/s) (~80 km/h)
initial_gap    = 80.0;      % Initial separation distance between vehicles (m)

%% =========================================================================
%  SECTION 3: ADAS CONTROLLER GAINS & LIMITS
% =========================================================================
% Controller Gains (Proportional-Derivative type architecture):
Kp_speed = 0.50;  % Speed-tracking proportional gain (units: 1/s)
Kp_dist  = 0.80;  % Distance-error proportional gain (units: 1/s^2)
Kd_rel   = 0.60;  % Relative-velocity damping gain (units: 1/s)

% Acceleration & Actuator Constraints:
max_accel      =  2.50;     % Maximum comfortable engine acceleration (m/s^2)
comfort_brake  = -3.50;     % Maximum normal ACC braking deceleration (m/s^2)
max_braking    = -7.00;     % Maximum AEB emergency braking deceleration (m/s^2)
max_accel_rate =  8.00;     % Slew-rate / jerk limit on commanded acceleration (m/s^3)

%% =========================================================================
%  SECTION 4: SAFETY THRESHOLDS & AEB PARAMETERS
% =========================================================================
% Following Distance Policy: d_safe = min_safe_dist + safe_time_gap * v_ego
safe_time_gap = 1.80;       % Desired headway time gap (seconds)
min_safe_dist = 10.0;       % Minimum standoff distance at standstill (meters)

% Risk Levels & AEB Trigger Thresholds:
TTC_warning   = 3.00;       % Warning threshold for Time-to-Collision (seconds)
TTC_critical  = 1.50;       % Critical threshold for AEB trigger (seconds)
AEB_distance  = 12.0;       % Critical hard distance threshold for AEB (meters)

%% =========================================================================
%  SECTION 5: RUN ALL 6 TRAFFIC SCENARIOS
% =========================================================================
scenario_names = {
    '1: Free Cruising (No Obstacle Threat)', ...
    '2: Normal Safe Following (Slower Lead)', ...
    '3: Lead Vehicle Moderate Braking (-3 m/s^2)', ...
    '4: Sudden Lead Vehicle Hard Braking (-5 m/s^2)', ...
    '5: Lead Vehicle Brakes to Complete Stop', ...
    '6: Lead Vehicle Accelerates Away'
};

num_scenarios = length(scenario_names);

% Pre-allocate storage for comparison summary table
Summary_Scenario   = strings(num_scenarios, 1);
Summary_MinDist    = zeros(num_scenarios, 1);
Summary_MinTTC     = zeros(num_scenarios, 1);
Summary_PeakBrake  = zeros(num_scenarios, 1);
Summary_AEBActive  = strings(num_scenarios, 1);
Summary_AEBTime    = zeros(num_scenarios, 1);
Summary_Collision  = strings(num_scenarios, 1);
Summary_FinalSpeed = zeros(num_scenarios, 1);

for sc_id = 1:num_scenarios
    fprintf('Simulating Scenario %d: %s...\n', sc_id, scenario_names{sc_id});
    
    % --- Generate Lead Vehicle Profile ---
    [a_lead, v_lead_init, x_lead_init] = generateLeadScenario(sc_id, time_vec, N, initial_gap);
    
    % --- Run Closed-Loop Simulation ---
    simData = runADASSimulation(time_vec, dt, N, v_ego_initial, v_target, ...
                                a_lead, v_lead_init, x_lead_init, ...
                                Kp_speed, Kp_dist, Kd_rel, ...
                                max_accel, max_braking, max_accel_rate, ...
                                safe_time_gap, min_safe_dist, ...
                                TTC_warning, TTC_critical, AEB_distance);
                            
    % --- Plot Telemetry Figures ---
    plotScenarioResults(time_vec, simData, scenario_names{sc_id}, sc_id, ...
                        v_target, min_safe_dist, AEB_distance, TTC_warning, TTC_critical);
                    
    % --- Record Performance Metrics ---
    Summary_Scenario(sc_id)   = scenario_names{sc_id};
    Summary_MinDist(sc_id)    = simData.min_distance;
    Summary_MinTTC(sc_id)     = simData.min_ttc;
    Summary_PeakBrake(sc_id)  = simData.peak_braking;
    if simData.aeb_activated
        Summary_AEBActive(sc_id) = "YES";
        Summary_AEBTime(sc_id)   = simData.aeb_activation_time;
    else
        Summary_AEBActive(sc_id) = "NO";
        Summary_AEBTime(sc_id)   = NaN;
    end
    if simData.collision_occurred
        Summary_Collision(sc_id) = "YES";
    else
        Summary_Collision(sc_id) = "NO";
    end
    Summary_FinalSpeed(sc_id) = simData.v_ego(end) * 3.6; % Convert to km/h
end

%% =========================================================================
%  SECTION 6: PERFORMANCE SUMMARY TABLE
% =========================================================================
fprintf('\n========================================================================================================\n');
fprintf('                                SCENARIO PERFORMANCE COMPARISON SUMMARY                                \n');
fprintf('========================================================================================================\n');

PerformanceTable = table(Summary_Scenario, Summary_MinDist, Summary_MinTTC, ...
                         Summary_PeakBrake, Summary_AEBActive, Summary_AEBTime, ...
                         Summary_Collision, Summary_FinalSpeed, ...
    'VariableNames', {'Scenario', 'Min_Dist_m', 'Min_TTC_s', 'Peak_Brake_ms2', ...
                      'AEB_Triggered', 'AEB_Time_s', 'Collision', 'Final_Speed_kmh'});

disp(PerformanceTable);


%% =========================================================================
%  HELPER FUNCTION 1: LEAD VEHICLE SCENARIO GENERATOR
% =========================================================================
function [a_lead, v_lead_init, x_lead_init] = generateLeadScenario(sc_id, time_vec, N, initial_gap)
    a_lead = zeros(1, N);
    x_lead_init = initial_gap;
    
    switch sc_id
        case 1
            % SCENARIO 1: Free Cruising (Lead starts far away at 250m)
            x_lead_init = 250.0;
            v_lead_init = 22.22;
            a_lead(:)   = 0.0;
            
        case 2
            % SCENARIO 2: Normal Safe Following (Slower lead at 12 m/s)
            v_lead_init = 12.0;
            a_lead(:)   = 0.0;
            
        case 3
            % SCENARIO 3: Lead Vehicle Moderate Braking (-3 m/s^2)
            v_lead_init = 18.0;
            a_lead(time_vec >= 6.0 & time_vec <= 9.0) = -3.0;
            
        case 4
            % SCENARIO 4: Sudden Lead Vehicle Hard Braking (-5 m/s^2)
            v_lead_init = 18.0;
            a_lead(time_vec >= 5.0 & time_vec <= 8.0) = -5.0;
            
        case 5
            % SCENARIO 5: Lead Vehicle Brakes to Complete Stop
            v_lead_init = 14.0;
            a_lead(time_vec >= 4.0 & time_vec <= 8.0) = -4.0;
            
        case 6
            % SCENARIO 6: Lead Vehicle Accelerates Away (+1.5 m/s^2)
            v_lead_init = 10.0;
            a_lead(time_vec >= 5.0 & time_vec <= 12.0) = 1.5;
            
        otherwise
            error('Invalid scenario ID specified.');
    end
end


%% =========================================================================
%  HELPER FUNCTION 2: CLOSED-LOOP ADAS SIMULATION ENGINE
% =========================================================================
function data = runADASSimulation(time_vec, dt, N, v_ego_initial, v_target, ...
                                  a_lead, v_lead_init, x_lead_init, ...
                                  Kp_speed, Kp_dist, Kd_rel, ...
                                  max_accel, max_braking, max_accel_rate, ...
                                  safe_time_gap, min_safe_dist, ...
                                  TTC_warning, TTC_critical, AEB_distance)

    x_ego     = zeros(1, N);
    v_ego     = zeros(1, N);
    a_ego     = zeros(1, N);
    a_cmd     = zeros(1, N);
    
    x_lead    = zeros(1, N);
    v_lead    = zeros(1, N);
    
    distance  = zeros(1, N);
    rel_speed = zeros(1, N);
    ttc       = zeros(1, N);
    d_safe    = zeros(1, N);
    
    state_hist = zeros(1, N);
    risk_hist  = zeros(1, N);
    collision  = false;
    collision_time = NaN;

    x_ego(1)    = 0.0;
    v_ego(1)    = v_ego_initial;
    a_ego(1)    = 0.0;
    
    x_lead(1)   = x_lead_init;
    v_lead(1)   = v_lead_init;
    distance(1) = x_lead(1) - x_ego(1);

    for k = 1:N-1
        distance(k)  = x_lead(k) - x_ego(k);
        rel_speed(k) = v_ego(k) - v_lead(k);
        
        if distance(k) <= 0
            if ~collision
                collision = true;
                collision_time = time_vec(k);
            end
            distance(k) = 0;
        end
        
        d_safe(k) = min_safe_dist + safe_time_gap * v_ego(k);
        
        if rel_speed(k) > 0.01
            ttc(k) = distance(k) / rel_speed(k);
        else
            ttc(k) = Inf;
        end
        
        if ttc(k) <= TTC_critical || distance(k) <= AEB_distance
            risk_hist(k) = 2;
        elseif ttc(k) <= TTC_warning
            risk_hist(k) = 1;
        else
            risk_hist(k) = 0;
        end
        
        % State Machine Priority
        if distance(k) <= AEB_distance || ttc(k) <= TTC_critical
            state_hist(k) = 3;
            a_raw = max_braking;
        elseif distance(k) < d_safe(k)
            state_hist(k) = 2;
            dist_error = distance(k) - d_safe(k);
            a_raw = Kp_dist * dist_error - Kd_rel * rel_speed(k);
        else
            state_hist(k) = 1;
            speed_error = v_target - v_ego(k);
            a_raw = Kp_speed * speed_error;
        end
        
        a_saturated = max(max_braking, min(max_accel, a_raw));
        a_cmd(k)    = a_saturated;
        
        if state_hist(k) == 3
            a_ego(k) = a_saturated;
        else
            delta_a = a_saturated - a_ego(max(1, k-1));
            max_delta = max_accel_rate * dt;
            a_ego(k) = a_ego(max(1, k-1)) + max(-max_delta, min(max_delta, delta_a));
        end
        
        x_ego(k+1) = x_ego(k) + v_ego(k) * dt + 0.5 * a_ego(k) * dt^2;
        v_ego(k+1) = max(0, v_ego(k) + a_ego(k) * dt);
        
        if v_ego(k+1) == 0 && a_ego(k) < 0
            a_ego(k) = 0;
        end
        
        if v_lead(k) <= 0 && a_lead(k) < 0
            a_lead(k) = 0;
        end
        
        x_lead(k+1) = x_lead(k) + v_lead(k) * dt + 0.5 * a_lead(k) * dt^2;
        v_lead(k+1) = max(0, v_lead(k) + a_lead(k) * dt);
    end
    
    distance(N)   = x_lead(N) - x_ego(N);
    rel_speed(N)  = v_ego(N) - v_lead(N);
    d_safe(N)     = min_safe_dist + safe_time_gap * v_ego(N);
    if rel_speed(N) > 0.01, ttc(N) = distance(N) / rel_speed(N); else, ttc(N) = Inf; end
    state_hist(N) = state_hist(N-1);
    risk_hist(N)  = risk_hist(N-1);
    a_cmd(N)      = a_cmd(N-1);
    a_ego(N)      = a_ego(N-1);

    valid_ttc = ttc(~isinf(ttc) & ~isnan(ttc));
    if isempty(valid_ttc), data.min_ttc = Inf; else, data.min_ttc = min(valid_ttc); end
    
    data.min_distance       = min(distance);
    data.peak_braking        = min(a_ego);
    data.max_accel           = max(a_ego);
    data.max_speed           = max(v_ego);
    data.collision_occurred  = collision;
    data.collision_time      = collision_time;
    data.aeb_activated       = any(state_hist == 3);
    first_aeb_idx            = find(state_hist == 3, 1, 'first');
    if ~isempty(first_aeb_idx), data.aeb_activation_time = time_vec(first_aeb_idx); else, data.aeb_activation_time = NaN; end
    
    data.x_ego      = x_ego;
    data.v_ego      = v_ego;
    data.a_ego      = a_ego;
    data.x_lead     = x_lead;
    data.v_lead     = v_lead;
    data.a_lead     = a_lead;
    data.distance   = distance;
    data.d_safe     = d_safe;
    data.ttc        = ttc;
    data.state_hist = state_hist;
    data.risk_hist  = risk_hist;
end


%% =========================================================================
%  HELPER FUNCTION 3: SCENARIO TELEMETRY PLOTTER
% =========================================================================
function plotScenarioResults(time_vec, sim, sc_name, sc_id, ...
                             v_target, min_safe_dist, AEB_dist, TTC_warn, TTC_crit)

    figure('Name', sprintf('Scenario %d Telemetry', sc_id), ...
           'Color', 'w', 'Position', [100 + (sc_id-1)*30, 50, 950, 850]);

    % Panel 1: Vehicle Speeds
    subplot(5, 1, 1);
    plot(time_vec, sim.v_ego * 3.6, 'b-', 'LineWidth', 2.0); hold on;
    plot(time_vec, sim.v_lead * 3.6, 'r--', 'LineWidth', 1.8);
    yline(v_target * 3.6, 'k:', 'Set Speed (80 km/h)', 'LineWidth', 1.2, 'LabelHorizontalAlignment', 'left');
    ylabel('Speed (km/h)');
    title(sprintf('Scenario %d: %s', sc_id, sc_name), 'FontSize', 11, 'FontWeight', 'bold');
    legend('Ego Vehicle', 'Lead Vehicle', 'Target Set-Speed', 'Location', 'best');
    grid on; xlim([0, time_vec(end)]);

    % Panel 2: Separation Distance
    subplot(5, 1, 2);
    plot(time_vec, sim.distance, 'm-', 'LineWidth', 2.0); hold on;
    plot(time_vec, sim.d_safe, 'g--', 'LineWidth', 1.5);
    yline(AEB_dist, 'r-.', 'AEB Distance Threshold (12m)', 'LineWidth', 1.2, 'LabelHorizontalAlignment', 'left');
    ylabel('Distance (m)');
    legend('Actual Separation Distance', 'Desired Headway (d_{safe})', 'Critical AEB Threshold', 'Location', 'best');
    grid on; xlim([0, time_vec(end)]);

    % Panel 3: Time-to-Collision (TTC)
    subplot(5, 1, 3);
    ttc_plot = sim.ttc;
    ttc_plot(isinf(ttc_plot) | ttc_plot > 10) = 10;
    plot(time_vec, ttc_plot, 'Color', [0.85, 0.33, 0.1], 'LineWidth', 2.0); hold on;
    yline(TTC_warn, 'y--', 'TTC Warning (3.0s)', 'LineWidth', 1.2, 'LabelHorizontalAlignment', 'left');
    yline(TTC_crit, 'r--', 'TTC Critical (1.5s)', 'LineWidth', 1.2, 'LabelHorizontalAlignment', 'left');
    ylabel('TTC (s)');
    ylim([0, 11]);
    legend('Calculated TTC (Capped at 10s)', 'Warning Bound', 'Critical AEB Bound', 'Location', 'best');
    grid on; xlim([0, time_vec(end)]);

    % Panel 4: Acceleration / Braking
    subplot(5, 1, 4);
    plot(time_vec, sim.a_ego, 'k-', 'LineWidth', 1.8); hold on;
    plot(time_vec, sim.a_lead, 'Color', [0.6, 0.6, 0.6], 'LineStyle', ':', 'LineWidth', 1.2);
    yline(0, 'k-');
    ylabel('Accel (m/s^2)');
    legend('Ego Acceleration (Actual)', 'Lead Acceleration Profile', 'Location', 'best');
    grid on; xlim([0, time_vec(end)]);

    % Panel 5: ADAS Control State
    subplot(5, 1, 5);
    plot(time_vec, sim.state_hist, 'LineWidth', 2.2, 'Color', [0.49, 0.18, 0.56]);
    ylabel('ADAS State');
    xlabel('Time (seconds)');
    yticks([1, 2, 3]);
    yticklabels({'1: Free Cruise', '2: Following', '3: AEB'});
    ylim([0.5, 3.5]);
    grid on; xlim([0, time_vec(end)]);
end
