function [bestPath, offsetIdxs] = calculateOptimalPath(childrens, validMask, offsets, globalChunk, pose, W_d, W_psi, W_cons, previousOptimalOffsets, rho_max)
    % INPUT:
    % childrens: [NodeIdx , [x,y] , OffsetIdx]
    % validMask: [NodeIdx , OffsetIdx] - boolean mask, True for safe False for collision
    % offsets: offsets vector (-d_max : d_step : d_max)
    % globalChunk: waypoints of the reciding horizon
    % pose: [x, y, yaw] - current pose (yaw in rad)
    % W_d: cost function coeff, distance from global plan 
    % W_psi: cost function coeff, yaw difference between the global plan and the pair child-parent
    % W_cons: cost function coeff, consistency of the optimal path
    % previousOptimalOffsets: idxs of the offset of the previous optimal path
    % rho_max: 1/m - maximum curvature
    %
    % OUTPUT:
    % bestPath: waypoints of the optimal path
    % OffsetIdxs: idxs of the offset of the optimal path when the optimal path exist, number of the first failed layer when an optimal path does not exist

    %% Vectors
    
    [numNodes, ~, numOffsets] = size(childrens);
    
    globalDiffs = diff(globalChunk); % globalChunck(2)-globalChunk(1), globalChunk(3)-globalChunk(2), ...
    globalYaws = atan2(globalDiffs(:,2), globalDiffs(:,1));

    globalYaws = [globalYaws; globalYaws(end)]; % In order to have same size as the original vector we replicate the last one
    
    %% Cost matrix init

    Costs = inf(numNodes, numOffsets); % Init as infinite

    bestParents = ones(numNodes, numOffsets); % Init best Parent
    
    % ------ First two layers ------
    needReset = isempty(previousOptimalOffsets) || isscalar(previousOptimalOffsets);

    if ~needReset
        if ~validMask(1, previousOptimalOffsets(1)) || ~validMask(2, previousOptimalOffsets(2))
            needReset = true;
        end
    end

    if needReset
        diffs = childrens(1,:,:) - [pose(1), pose(2)];
        distsSquared = squeeze(sum(diffs.^2, 2));
        [~, minIdx] = min(distsSquared);
        if minIdx > 1
            validMask(1,1:minIdx-1) = false;
        elseif minIdx < length(validMask(1))
            validMask(1,minIdx+1:end) = false;
        end
        
        for k = 1:numOffsets
            if validMask(1, k)
                Costs(1, k) = distsSquared(k) + W_d * (offsets(k)^2);
            end
        end
        
        for j = 1:numOffsets
            if ~validMask(2, j)
                continue
            end
            
            d_curr = offsets(j);
            pos_curr = squeeze(childrens(2, :, j));
            cost_d = W_d * (d_curr^2);
            
            bestCost = inf;
            bestIdx = 1;
            
            for k = 1:numOffsets
                if isinf(Costs(1, k))
                    continue
                end

                pos_parent = squeeze(childrens(1,:,k));

                dist_move = norm(pos_curr - pos_parent);
                total_c = Costs(1, k) + cost_d + dist_move*10;
                
                if total_c < bestCost
                    bestCost = total_c;
                    bestIdx = k;
                end
            end
            Costs(2, j) = bestCost;
            bestParents(2, j) = bestIdx;
        end
    else
        Costs(1, previousOptimalOffsets(1)) = 0;
        Costs(2, previousOptimalOffsets(2)) = 0;

        bestParents(2, :) = previousOptimalOffsets(1);
    end

    %% Graph search
    % ------ All the other layers ------
    for i = 3:numNodes
        
        dPsi_global = atan2(sin(globalYaws(i-1) - globalYaws(i-2)), cos(globalYaws(i-1) - globalYaws(i-2)));
        
        for j = 1:numOffsets

            if ~validMask(i, j) % skip if the node is not valid
                continue;
            end
            
            d_curr = offsets(j);
            pos_curr = squeeze(childrens(i, :, j)); % [x, y]
            
            cost_d = W_d * (d_curr^2); % distance cost
            
            bestParentCost = inf; % init for best parent
            bestParentIdx = -1;
            
            for k = 1:numOffsets
                if isinf(Costs(i-1, k)) % skip if parent is not valid
                    continue;
                end
                
                pos_parent = squeeze(childrens(i-1, :, k)); % [x, y]
                if bestParents(i-1,k) <= 0 % skip if not best parent
                    continue;
                else
                    pos_granparent = squeeze(childrens(i-2, :, bestParents(i-1,k)));
                end

                rho = curvatureComputation(pos_curr, pos_parent, pos_granparent);

                if rho > rho_max % skip if rho too big
                    continue;
                end
                
                yawCurr = atan2(pos_curr(2)-pos_parent(2), pos_curr(1)-pos_parent(1));
                yawPrec = atan2(pos_parent(2)-pos_granparent(2), pos_parent(1)-pos_granparent(1));

                dPsi_local = atan2(sin(yawCurr-yawPrec), cos(yawCurr-yawPrec)); % yaw parent-child

                diff_psi = dPsi_local - dPsi_global; % orientation change cost
                cost_psi = W_psi * (diff_psi^2);
               
                step_cost = cost_d + cost_psi;
                
                consistency_cost = 0;
                if i <= length(previousOptimalOffsets)*3/4
                    consistency_cost = W_cons* (offsets(j) - offsets(previousOptimalOffsets(i)))^2; % consistency cost
                end

                % total cost
                total_cost = Costs(i-1, k) + step_cost + consistency_cost;
                
                if total_cost < bestParentCost
                    bestParentCost = total_cost;
                    bestParentIdx = k;
                end
            end
            
            Costs(i, j) = bestParentCost;
            bestParents(i, j) = bestParentIdx;
        end
    end
    
    %% Path reconstruction

    [minCost, bestIdx] = min(Costs(end, :));
    
    if isinf(minCost)
        bestPath = []; % No path found

        % First failed layer
        minCostsPerRow = min(Costs, [], 2);
        firstFailIdx = find(isinf(minCostsPerRow), 1, 'first');

        offsetIdxs = firstFailIdx;
        return;
    end
    
    bestPath = zeros(numNodes, 2);
    offsetIdxs = zeros(numNodes, 1);
    currIdx = bestIdx;
    
    for i = numNodes:-1:1
        bestPath(i, :) = childrens(i, :, currIdx);
        offsetIdxs(i) = currIdx;
        if i > 1
            currIdx = bestParents(i, currIdx);
        end
    end
end
