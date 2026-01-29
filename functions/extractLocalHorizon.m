function [localChunk, startIndex] = extractLocalHorizon(egoCar, globalPath, horizonDist)
    % INPUT:
    % egoCar: ego vehicle
    % globalPath: [N , [x,y]] - waypoints of the global plan
    % horizonDist: m - Distance of the waypoints considered in the receding horizon
    %
    % OUPUT: 
    % localChunk: waypoints of the reciding horizon
    % startIndex: Index of the first waypoint of the local chunck in the global path array
    
    %% Closest point
    center = getCenter(egoCar);
    centerX = center(1);
    centerY = center(2);

    diffs = globalPath - [centerX, centerY];
    distsSquared = sum(diffs.^2, 2);
    [~, minIdx] = min(distsSquared);
    
    %% Local Chunck extraction

    startIndex = minIdx;
    
    localChunk = globalPath(startIndex, :);
    accumulatedDist = 0;
    
    currIdx = startIndex;
    while accumulatedDist < horizonDist && currIdx < size(globalPath, 1)
        P_curr = globalPath(currIdx, :);
        P_next = globalPath(currIdx + 1, :);
        stepDist = norm(P_next - P_curr);
        
        accumulatedDist = accumulatedDist + stepDist;
        
        localChunk = [localChunk; globalPath(currIdx + 1, :)];
        currIdx = currIdx + 1;
    end
end