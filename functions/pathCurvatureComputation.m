function [pathCurvature, waypointsDistance] = pathCurvatureComputation(egoCar, path)
    % INPUT:
    % egoCar: ego vehicle
    % path: waypoints of the path
    %
    % OUTPUT:
    % pathCurvature: 1/m - array of the curvature of the path
    % waypointsDistance: m - first element is the distance from ego to the first checkpoint, then distance from a waypoint to the next one 
    
    %% Path curvature computation
    numWaypoints = size(path,1);
    pathCurvature = zeros(numWaypoints, 1);
    waypointsDistance = zeros(numWaypoints, 1);

    for i = 1:numWaypoints
        if i == 1
            center = getCenter(egoCar);
            distance_ego = norm(path(1,:)-center);
            if distance_ego >= 0.01
                waypointsDistance(1) = distance_ego;
                pathCurvature(1) = curvatureComputation(path(2,:), path(1,:), center);
            end
        end
        
        if i >= 2
            if i == 2 && distance_ego >= 0.01
                continue
            end
            pos_curr = path(i,:);
            pos_parent = path(i-1,:);
    
            distance = norm(pos_curr-pos_parent);
            waypointsDistance(i-1) = distance;
        end

        if i>=3
            pos_granparent = path(i-2,:);
    
            rho = curvatureComputation(pos_curr, pos_parent, pos_granparent);
            pathCurvature(i-1) = rho;
        end
    end

    if numWaypoints >= 3 
        pathCurvature(end) = pathCurvature(end-1);
        pathCurvature(1) = pathCurvature(2);
    end
end