function uav_simulation_main()
    %% Complete UAV Simulation: Hybrid Super-Twisting SMC + H-Infinity Control
    clear; clc; close all;

    %% 1. Simulation Setup & Time Vector
    dt = 0.01;                      % Time step (100 Hz tracking)
    T_total = 10;                   % Simulation duration (10 seconds)
    time = 0:dt:T_total;
    N = length(time);

    %% 2. Initialize Flight States & Environment Structures
    e.Gravity = 9.81;
    e.WindNorth = 2.5;              % Constant steady wind (North)
    e.WindEast = 1.8;               % Constant steady wind (East)
    e.WindDown = 0.0;

    FlightState.AirSpeed = 15.0;     % Cruise airspeed (m/s)
    FlightState.FlightPathAngle = 0; % Level flight assumed

    FlightState.HeadingAngle = deg2rad(10); % Starting at 10 degrees
    UHeading = deg2rad(45);                 % Target command: Turn to 45 degrees

    heading_hist = zeros(1, N);
    target_hist = zeros(1, N);
    roll_cmd_hist = zeros(1, N);
    sliding_surf_hist = zeros(1, N);

    %% 3. Main Simulation Loop
    for i = 1:N
        t = time(i);
        
        % --- DYNAMIC DISTURBANCE (Extreme Wind Gust at t = 4s to 6s) ---
        if t > 4 && t < 6
            e.WindEast = 8.5; % Sudden crosswind spike (Storm simulation)
        else
            e.WindEast = 1.8; % Back to normal wind
        end
        
        % --- CALL HYBRID H-INFINITY + STA-SMC CONTROLLER FUNCTION ---
        [RollAngle, s] = hybrid_controller_fcn(FlightState, UHeading, e);
        
        % --- SIMULATE UAV HEADING DYNAMICS (Kinematic Model) ---
        heading_rate = (e.Gravity / FlightState.AirSpeed) * tan(RollAngle);
        FlightState.HeadingAngle = FlightState.HeadingAngle + heading_rate * dt;
        
        % Save data for analysis and plotting
        heading_hist(i) = rad2deg(FlightState.HeadingAngle);
        target_hist(i) = rad2deg(UHeading);
        roll_cmd_hist(i) = rad2deg(RollAngle);
        sliding_surf_hist(i) = s;
    end

    %% 4. Professional Performance Plotting
    figure('Position', [100, 100, 900, 600]);

    % Subplot 1: Heading Tracking Performance
    subplot(3, 1, 1);
    plot(time, target_hist, 'r--', 'LineWidth', 1.5); hold on;
    plot(time, heading_hist, 'b', 'LineWidth', 2);
    grid on;
    title('UAV Heading Tracking via Hybrid H_\infty + Super-Twisting SMC');
    ylabel('Heading Angle (\circ)');
    legend('Target Heading', 'Actual UAV Heading', 'Location', 'Southeast');

    % Subplot 2: Controller Output (Roll Angle Command)
    subplot(3, 1, 2);
    plot(time, roll_cmd_hist, 'g', 'LineWidth', 2); hold on;
    yline(rad2deg(0.4), 'r:', 'Saturation Limit', 'LineWidth', 1.2);
    yline(rad2deg(-0.4), 'r:', 'LineWidth', 1.2);
    grid on;
    title('Controller Output: Generated Roll Angle (\phi_{cmd})');
    ylabel('Roll Angle (\circ)');

    % Subplot 3: Sliding Surface & Disturbance Rejection
    subplot(3, 1, 3);
    plot(time, sliding_surf_hist, 'm', 'LineWidth', 1.5); hold on;
    xline(4, 'k--', 'Wind Gust Starts');
    xline(6, 'k--', 'Wind Gust Ends');
    grid on;
    title('Sliding Surface (s) Evolution & Disturbance Rejection Area');
    xlabel('Time (seconds)');
    ylabel('Error Space (s)');
end

%% 5. Embedded Controller Function (The Core Hybrid Engine)
function [RollAngle, s] = hybrid_controller_fcn(FlightState, UHeading, e)
    % --- TUNED SUPER-TWISTING SMC GAINS ---
    k1 = 0.45;          % Sliding gain for fast error convergence
    k2 = 0.08;          % Integral sliding gain
    dt = 0.01;          
    epsilon = 0.15;     % Boundary layer for continuous smoothing

    % --- H-INFINITY ROBUST COMPENSATOR PARAMETERS ---
    gamma = 0.75;       % L2-gain attenuation level performance bound
    K_inf = 0.25;       % Optimal H-infinity feedback gain

    % --- MEMORY SET UP (Persistent Variables for Integration) ---
    persistent IntermSTA isInitialized;
    if isempty(isInitialized)
        IntermSTA = 0; 
        isInitialized = 1;
    end

    % --- FLIGHT STATE & WIND CALCULATIONS ---
    Va = FlightState.AirSpeed;
    HeadingAngle = FlightState.HeadingAngle;
    FlightPathAngle = FlightState.FlightPathAngle;
    
    YawAngle = HeadingAngle - asin((1/Va)*[e.WindNorth, e.WindEast]*[-sin(HeadingAngle); cos(HeadingAngle)]);
    b = [cos(HeadingAngle)*cos(FlightPathAngle), sin(HeadingAngle)*cos(FlightPathAngle), -sin(FlightPathAngle)]*[e.WindNorth; e.WindEast; e.WindDown];
    c = [e.WindNorth, e.WindEast, e.WindDown]*[e.WindNorth; e.WindEast; e.WindDown]- Va^2;
    
    Vg = -b + sqrt(max(b^2-c, 0)); 
    
    % --- SLIDING SURFACE DESIGN (Heading Error Space) ---
    s = angdiff(HeadingAngle, UHeading); 
    
    % --- SUPER-TWISTING SMC BLOCK ---
    smooth_sign = s / (abs(s) + epsilon); 
    IntermSTA = IntermSTA + (k2 * smooth_sign * dt);
    IntermSTA = max(min(IntermSTA, 0.1), -0.1); % Anti-windup bound
    
    u_smc = k1 * sqrt(abs(s)) * smooth_sign + IntermSTA;
    
    % --- H-INFINITY COMPENSATOR BLOCK ---
    u_h_inf = -(1 / (2 * gamma^2)) * K_inf * s;
    
    % --- TOTAL INTEGRATED ROBUST CONTROL OUTPUT ---
    HeadingControlOutput = u_smc + u_h_inf;
    
    % --- FINAL ROLL ANGLE WITH HARD SATURATION (0.4 LIMIT) ---
    RawRollAngle = atan2(HeadingControlOutput * Vg, e.Gravity * cos(HeadingAngle - YawAngle));
    RollAngle = max(min(RawRollAngle, 0.4), -0.4);
end
