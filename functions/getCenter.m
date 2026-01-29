function center = getCenter (actor)
    % INPUT: 
    % actor: the car we want to compute the center
    %
    % OUPTUT:
    % center: coordinates of the center
    
    %% Center calculation
    L = actor.Length;
    yaw = deg2rad(actor.Yaw);
    posAxle = actor.Position(1:2); % Rear axle position
    
    RO = actor.RearOverhang;
    
    distAxleToCenter = (L / 2) - RO;
    
    centerX = posAxle(1) + distAxleToCenter * cos(yaw);
    centerY = posAxle(2) + distAxleToCenter * sin(yaw);

    center = [centerX, centerY];
end