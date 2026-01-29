function validityMask = checkFeasibility(childrens, actors, egoCar, minDist, t_at_nodes, localChunk)
    % INPUT:
    % childrens: [NodeIdx , [x,y] , OffsetIdx]
    % actors: Array actors of the scenario
    % egoCar: ego vehicle
    % minDist: m - Minimum distance from other cars
    % t_at_nodes: s - Vector of estimated time of arrival at each node layer
    % localChunk: waypoints of the reciding horizon
    %
    % OUTPUT: 
    % validityMask: [NodeIdx x OffsetIdx] - boolean mask, True for safe False for collision

    %% Init
    [numNodes, ~, numOffsets] = size(childrens);
    validityMaskVector = true(numNodes, numOffsets); 
    
    egoID = egoCar.ActorID;
    egoL = egoCar.Length;
    egoW = egoCar.Width;

    % yaw calculation of the localchunk
    diffs = diff(localChunk); 
    
    if isempty(diffs)
        chunkYaws = 0;
    else
        chunkYaws = atan2(diffs(:,2), diffs(:,1));
        chunkYaws = [chunkYaws; chunkYaws(end)]; 
    end

    steps_to_check = min(length(t_at_nodes), numNodes);

    %% Time loop
    for i = 1:steps_to_check
        t_predicted = t_at_nodes(i);
       
        egoYaw = chunkYaws(i);
        
        % Ego box (there's no padding)
        dxE = [-egoL/2, egoL/2, egoL/2, -egoL/2];
        dyE = [-egoW/2, -egoW/2, egoW/2, egoW/2];
        
        c_yaw = cos(egoYaw);
        s_yaw = sin(egoYaw);
        R_ego = [c_yaw, -s_yaw; s_yaw, c_yaw];
        
        % ego box in the origin
        baseEgoCorners = R_ego * [dxE; dyE]; 
        
        % all childrens
        layerCenters = squeeze(childrens(i, :, :));

        % Mask init
        layerCollisionMask = false(numOffsets, 1);

        %% Actors loop
        for k = 1:numel(actors)
            actor = actors(k);
            if actor.ActorID == egoID, continue; end
            
            % obstacle position prediction
            obs_pos = getCenter(actor);
            obs_vel = actor.Velocity(1:2);
            obs_yaw = deg2rad(actor.Yaw);
            pred_pos = obs_pos + obs_vel * t_predicted;
            
            % obstacle padding with minDist
            L_obs = actor.Length + 2 * minDist;
            W_obs = actor.Width + 2 * minDist;
            
            dx = [-L_obs/2, L_obs/2, L_obs/2, -L_obs/2];
            dy = [-W_obs/2, -W_obs/2, W_obs/2, W_obs/2];
            
            R_obs = [cos(obs_yaw), -sin(obs_yaw); sin(obs_yaw), cos(obs_yaw)];

            % obstacle box in the origin
            corners_obs = R_obs * [dx; dy];
            
            % obstacle box in the predicted pos
            polyObsX = corners_obs(1,:) + pred_pos(1);
            polyObsY = corners_obs(2,:) + pred_pos(2);
            polyObs = polyshape(polyObsX, polyObsY);

            %% Intersection check
                for j = 1:numOffsets
                    if layerCollisionMask(j), continue; end % skip if a colision is already been detected for that node
                    
                    % move the ego box to the children we are considering
                    polyEgoX = baseEgoCorners(1,:) + layerCenters(1, j);
                    polyEgoY = baseEgoCorners(2,:) + layerCenters(2, j);
                    polyEgo = polyshape(polyEgoX, polyEgoY);
                    
                    if sqrt(sum((layerCenters(:,j)-pred_pos)^2)) < egoCar.Length/2+actor.Length/2+minDist
                        if overlaps(polyEgo, polyObs)
                            layerCollisionMask(j) = true;
                        end
                    end
                end
        end
        % inverting cause we want true if no collision
        validityMaskVector(i, :) = ~layerCollisionMask;
    end
    
    validityMask = reshape(validityMaskVector, [numNodes, numOffsets]);
end