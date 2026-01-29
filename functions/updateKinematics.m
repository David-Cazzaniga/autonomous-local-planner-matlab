function nextPose = updateKinematics(Pose, v, delta, Wheelbase, lr, dt)
    % INPUT:
    % pose: [x, y, yaw] - current pose (yaw in rad)
    % v: m/s - current velocity
    % delta: rad - steering angle of the ego car
    % Wheelbase: vehicle wheelbase
    % lr: distance from the rear axle to the cog
    % dt: sample time
    %
    % OUTPUT:
    % nextPose: [x, y, yaw] - pose of the next iteration
    
    %% 
    X = Pose(1);
    Y = Pose(2);
    psi = Pose(3);
    
    %% Side slip beta

    beta = atan( (lr / Wheelbase) * tan(delta) );
    
    %% differential equation

    x_dot = v * cos(psi + beta);
    y_dot = v * sin(psi + beta);
    psi_dot = (v / Wheelbase) * tan(delta) * cos(beta);
    
    %% Euler forward integration

    X_new = X + x_dot * dt;
    Y_new = Y + y_dot * dt;
    psi_new = psi + psi_dot * dt;
    
    nextPose = [X_new, Y_new, psi_new];
end