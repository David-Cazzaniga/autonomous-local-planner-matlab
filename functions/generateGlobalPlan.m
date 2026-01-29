function pathPoints = generateGlobalPlan(ds)
    % INPUT:
    % ds: m - distance from a waypoint to the next one in the Global Plan 
    %
    % OTUPUT:
    % pathPoints: [N , [x,y]] - waypoints of the global plan
    
    %% First straight

    seg1_len = 20;
    x1 = -20:ds:seg1_len; 
    y1 = -2.5 * ones(size(x1));
    x1(end) = []; y1(end) = [];

    %% Left turn

    R = 7.5;
    center = [20, 5];
    
    arc_len = R * (pi/2);
    num_pts_arc = ceil(arc_len / ds); 
   
    theta = linspace(-pi/2, 0, num_pts_arc);
    
    x2 = center(1) + R * cos(theta);
    y2 = center(2) + R * sin(theta);
    
    x2(end) = []; y2(end) = [];

    %% Second Straight

    start_y = 5;
    end_y = 50;
    y3 = start_y:ds:end_y;
    x3 = 27.5 * ones(size(y3));

    %% All waypoints

    x_total = [x1, x2, x3]';
    y_total = [y1, y2, y3]';
    
    pathPoints = [x_total, y_total];
    
end