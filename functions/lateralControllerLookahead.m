function steeringAngle = lateralControllerLookahead(pose, velocity, pathPoints, Wheelbase, prevSteering, dt, kd_star, kp_star, Max_steer_rate)
    % INPUT:
    % pose: [x, y, yaw] - current pose (yaw in rad)
    % velocity: m/s - current velocity
    % pathPoints: [N , [x,y]] - waypoints of the optimal plan
    % Wheelbase: vehicle wheelbase
    % prevSteering: previous steering
    % dt: sample time of the scenario
    % kd_star: look ahead coeff
    % kp_star: proportional coeff
    % Max_steer_rate: deg/s - maximum steering degree variation in a second
    %
    % OUTPUT:
    % SteeringAngle: deg - steering angle of the ego car in order to follow the path   

    %% Gain computation
  
    d_la = kd_star * velocity;          
    kp = kp_star * (Wheelbase / (velocity^2)); 
    
    %% COG error

    if ~isempty(pathPoints) && velocity > 1
        
        % Closest point
        diffs_near = pathPoints - [pose(1), pose(2)];
        distsSq_near = sum(diffs_near.^2, 2);
        [~, idx_near] = min(distsSq_near);
        P_near = pathPoints(idx_near, :);
    
        % Look ahead point
        diffs = pathPoints - [pose(1) + d_la * cos(pose(3)), pose(2) + d_la * sin(pose(3))];
        distsSquared = sum(diffs.^2, 2);
        [~, la_point] = min(distsSquared);
        P_la = pathPoints(la_point, :);
    
        traj_vec = P_la - P_near;
        car_vec = [pose(1), pose(2)] - P_near;
        
        % error cog
        e_cog = (traj_vec(1) * car_vec(2) - traj_vec(2) * car_vec(1)) / norm(traj_vec);
    
        %% Orientation error
    
        traj_yaw = atan2(traj_vec(2), traj_vec(1));
        car_yaw = pose(3);
        
        delta_psi = car_yaw - traj_yaw;
        delta_psi = atan2(sin(delta_psi), cos(delta_psi));
        
        %% Look ahead error
    
        e_la = e_cog + d_la * delta_psi;
        
        %% Control law
    
        delta_rad = -kp * e_la; 
        
        %% Saturation
    
        max_steer = deg2rad(35);
        delta_rad = max(min(delta_rad, max_steer), -max_steer);
    
        delta_deg = rad2deg(delta_rad);
    
        %% Rate limiting
    
        delta_steer = delta_deg - prevSteering;
        
        max_change = Max_steer_rate * dt; % Max change during the sample time
        
        delta_steer_clamped = max(min(delta_steer, max_change), -max_change);
        
        steeringAngle = prevSteering + delta_steer_clamped;

    else
        steeringAngle = prevSteering;
    end
end