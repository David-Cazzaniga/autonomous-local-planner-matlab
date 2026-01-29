function t_at_nodes = timeDistribution(v_profile, waypointDistances)
    % INPUT:
    % v_profile: m/s - speed profile
    % waypointDistances: m - Vector of distances between consecutive nodes of the path
    %
    % OUTPUT:
    % t_at_nodes: s - Vector of estimated time of arrival at each node layer
    
    %% Time calculation

    numNodes = length(v_profile);
    t_at_nodes = zeros(numNodes, 1);
    current_t = 0;

    for i = 1 : length(v_profile)-1
        v_avg = (v_profile(i) + v_profile(i+1)) / 2;

        if v_avg > 0.01
            dist = waypointDistances(i+1);
    
            dt = dist / v_avg;
        else
            dt = 0;
        end
    
        current_t = current_t + dt;

        t_at_nodes(i+1) = current_t;
    end

    
end