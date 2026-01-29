function [next_v_ref, v_profile, v_initial, v_fwd] = generateSpeedProfile(currentSpeed, pathCurvature, waypointsDistance, K_SAFETY, AY_MAX, AX_MAX, dt, stop, egoCar)
    % INPUT:
    % currentSpeed: m/s - Current velocity of the ego vehicle
    % pathCurvature: 1/m - Vector of curvatures for the reciding horizon
    % waypointsDistance: m - Distance between consecutive waypoints
    % K_SAFETY: safety coefficient
    % AY_MAX: m/s^2 - Max lateral acceleration
    % AX_MAX: m/s^2 - Max longitudinal acceleration
    % dt: sample time
    % stop: waypoint where the car needs to stop
    % egoCar: ego vehicle
    %
    % OUTPUT:
    % next_v_ref: m/s - The target speed for the next time step
    % v_profile: m/s - The complete optimized speed profile over the horizon
    % v_initial: m/s - The initial guess
    % v_fwd: m/s - The forward pass
    
    %% Parameters
    V_MAX_LEGAL = 13.88; % m/s (approx 50 km/h)
    STOP_BUFFER = egoCar.Length/2+5; % m - meters before the last checkpoint
    ay_max_safety = AY_MAX * K_SAFETY;
    
    numPoints = length(pathCurvature);
    
    %% INITIAL GUESS

    v_initial = zeros(numPoints, 1);

    if ~isnan(stop)
        S = [0; cumsum(waypointsDistance)];

        total_length = S(stop);        
        stop_location = total_length - STOP_BUFFER;
        idx_stop = find(S > stop_location, 1, 'first');

    end
    
    for i = 1:numPoints
        if ~isnan(stop)
            if i >= idx_stop
                v_initial(i) = 0;
                continue;
            end
        end

        rho = abs(pathCurvature(i));
        
        % Avoid division by zero if path is straight (rho = 0)
        if rho < 1e-5
            v_lat_limit = 999; % Ideally infinite
        else
            v_lat_limit = sqrt(ay_max_safety / rho); 
        end
        
        v_initial(i) = min(V_MAX_LEGAL, v_lat_limit);
    end
    
    %% FORWARD PASS 
    
    v_fwd = zeros(numPoints, 1);
    v_fwd(1) = currentSpeed; % Start condition
    
    for i = 1:numPoints-1
        % Current curvature and speed
        rho = abs(pathCurvature(i));
        v_curr = v_fwd(i);
        ds = waypointsDistance(i);
        
        ay_curr = min(v_curr^2 * rho, ay_max_safety);
        
        % Available Longitudinal Acceleration using Friction Ellipse
        ratio = ay_curr / ay_max_safety;
        ax_avail = AX_MAX * sqrt(1 - ratio^2);
        
        % Integration
        v_next_kinematic = sqrt(v_curr^2 + 2 * ax_avail * ds);
        
        % The speed is limited by the Initial Guess (road/curvature limit) at the next point
        v_fwd(i+1) = min(v_next_kinematic, v_initial(i+1));
    end
    
    %% BACKWARD PASS
    
    v_bwd = zeros(numPoints, 1);
    
    v_bwd(end) = v_fwd(end); 
    
    for i = numPoints-1:-1:1
        % Look ahead at the next point (i+1) to calculate required braking
        rho = abs(pathCurvature(i+1));
        v_future = v_bwd(i+1);
        ds = waypointsDistance(i);
        
        % Lateral Acc at the future point
        ay_future = min(v_future^2 * rho, ay_max_safety);

        % Calculate Available Deceleration (ax) from Friction Ellipse
        ratio = ay_future / ay_max_safety;
        ax_avail = AX_MAX * sqrt(1 - ratio^2);
        
        v_curr_kinematic = sqrt(v_future^2 + 2 * ax_avail * ds);
        
        v_bwd(i) = min(v_fwd(i), v_curr_kinematic); 
    end
    
    v_profile = v_bwd;

    %% Aceleration required computation
    
    if length(v_profile) >= 2
        v_next_waypoint = v_profile(2);
        ds_next = waypointsDistance(1);

        if ds_next > 1e-2
            % Torricelli's formula
            ax_req = (v_next_waypoint^2 - currentSpeed^2) / (2 * ds_next);
        else
            ax_req = 0; 
        end
        ax_req = max(-AX_MAX, min(ax_req, AX_MAX));

        next_v_ref = currentSpeed + ax_req * dt;
    else
        next_v_ref = 0;
    end
    
    
end