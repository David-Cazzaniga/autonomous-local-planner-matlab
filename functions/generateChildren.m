function [childrens, offsets] = generateChildren(localChunk, d_max, d_step)
    % INPUT:
    % localChunk: waypoints of the reciding horizon
    % d_max: m - maximum distance from the global plan waypoint
    % d_step: m - step between a children and the one close to him
    %
    % OUTPUT:
    % childrens: [NodeIdx , [x,y] , OffsetIdx]
    % offsets: offsets vector (-d_max : d_step : d_max)

    %% Init

    numNodes = size(localChunk, 1);
    
    n_side = floor(d_max / d_step);

    side_offsets = (1:n_side) * d_step;

    offsets = [-fliplr(side_offsets), 0, side_offsets];
    numOffsets = length(offsets);
    
    childrens = zeros(numNodes, 2, numOffsets);
    
    %% Yaw calculation

    for i = 1:numNodes
        
        P_curr = localChunk(i, :);
        
        if i < numNodes
            P_next = localChunk(i+1, :);
            dx = P_next(1) - P_curr(1);
            dy = P_next(2) - P_curr(2);
            yaw = atan2(dy, dx);
        elseif i > 1
            P_prev = localChunk(i-1, :);
            dx = P_curr(1) - P_prev(1);
            dy = P_curr(2) - P_prev(2);
            yaw = atan2(dy, dx);
        else
            yaw = 0; % if only one point
        end

        nx = -sin(yaw);
        ny = cos(yaw);
        
        %% Children generation
        
        for j = 1:numOffsets
            offset = offsets(j);
            
            childX = P_curr(1) + offset * nx;
            childY = P_curr(2) + offset * ny;
            
            childrens(i, :, j) = [childX, childY];
        end
    end
end