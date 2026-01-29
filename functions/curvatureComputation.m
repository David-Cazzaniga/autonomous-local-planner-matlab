function rho = curvatureComputation(pos_curr, pos_parent, pos_granparent)
    % INPUT:
    % pos_curr: position of the children
    % pos_parent: position of the parent
    % pos_granparent: position of the granparent
    %
    % OUTPUT:
    % rho: 1/m - curvature of the turn
    
    %% Rho curvature
    
    side_a = norm(pos_curr - pos_parent);      
    side_b = norm(pos_parent - pos_granparent); 
    side_c = norm(pos_curr - pos_granparent);   

    % Area = 0.5 * |x1(y2-y3) + x2(y3-y1) + x3(y1-y2)|
    area = 0.5 * abs(pos_granparent(1)*(pos_parent(2)-pos_curr(2)) + pos_parent(1)*(pos_curr(2)-pos_granparent(2)) + pos_curr(1)*(pos_granparent(2)-pos_parent(2)));
    
    tol = 1e-6;
    if (side_a * side_b * side_c) == 0 || area < tol
        rho = 0;
        return;
    end
    
    rho = (4 * area) / (side_a * side_b * side_c);
end