%% Loading scenario

close all
clearvars

scenario = createDrivingScenario3();

addpath("functions\")

egoID = 1; 
egoCar = scenario.Actors(egoID);

W = egoCar.Width;
 
%% Simulation parameters

% Global plan
DS = 1; % m - distance from a waypoint to the next one in the Global Plan 

% Collision Mask
MIN_DIST = 1; % m - Minimum distance from other cars

% Receding horizon
HORIZON_DISTANCE = 25; % m - Distance of the waypoints considered in the receding horizon

% Children generation
D_MAX = 2.5-W/2; % m - dmax children generation
D_STEP = 0.2; % m - dstep children generation

% Optimal path
W_D = 1; % cost function distance from global plan coeff
W_PSI = 15; % cost function yaw variation coeff
W_CONS = 20; % cost function consistency coeff

% Lateral controller
KD_STAR = 0.6; % look ahead coeff for lateral controller
KP_STAR = 5; % proportional coeff for lateral controller

% Next iteration steering angle calculation
MAX_STEER_RATE = 80; % deg/s - maximum steering degree variation in a sec

% Speed profile
K_SAFETY = 0.8; % safety margin rho max calc
AY_MAX = 5; % m/s^2 - maximum laterl acc rho max calc
AX_MAX = 3; % m/s^2 - maximum longitudinal friction ellipse

%% Simulation init

sampleTime = scenario.SampleTime;

L = egoCar.Length;
Wheelbase = egoCar.Wheelbase;
lr = Wheelbase/2;
lf = Wheelbase - lr;

otherActors = scenario.Actors(:);

center = getCenter(egoCar);

initialPose = [center(1), center(2), deg2rad(egoCar.Yaw)];
currentPose = initialPose;
initialSpeed = 4.5; % m/s - starting speed
v_ref = initialSpeed;

currentSteering = 0; % starting steering direction

% Global Plan
globalPlan = generateGlobalPlan(DS);

localChunk = [];

%% Plot init

fig = figure('Position', [200 100 1000 700]);
ax = axes(fig);

% Road and cars
chasePlot(egoCar, 'parent', ax, 'ViewHeight', 100, 'ViewPitch', 90, 'ViewLocation', [0 0], 'Waypoints', 'on');

% chasePlot(egoCar, 'parent', ax, 'ViewHeight', 4, 'ViewPitch', 20, 'ViewLocation', [-5 0], 'Waypoints', 'off');
hold on; 

% Global plan waypoints
plot3(globalPlan(:,1), globalPlan(:,2), zeros(size(globalPlan(:,1))), 'k-o', 'MarkerFaceColor', 'k', 'MarkerSize', 4);

% Receding horizon waypoints
hHorizon = plot(ax, nan, nan, 'c-o', 'LineWidth', 2, 'MarkerSize', 4, 'DisplayName', 'Horizon (Chunk)');

% Safe childerns
hSafePoints = plot(ax, nan, nan, '.', 'Color', [0.5 0.8 0.5], 'MarkerSize', 8, 'DisplayName', 'Safe Points');

% Collision childrens
hCollisions = plot(ax, nan, nan, 'x', 'Color', 'r', 'MarkerSize', 6, 'DisplayName', 'Collisions');

% Optimistic Optimal path 
hOptimalPath = plot(ax, nan, nan, 'magenta-', 'LineWidth', 2.5, 'DisplayName', 'Optimal Local Plan');

% Conservative Optimal path
hOptimalPathCons = plot(ax, nan, nan, 'blue-', 'LineWidth', 2.5, 'DisplayName', 'Optimal Local Plan Conservative');

% steering line
hSteer3D = plot3([0 0], [0 0], [0 0], 'Color', 'yellow', 'LineWidth', 3, 'DisplayName', 'Steering Direction');

% current speed box
dim = [0.03 0.87 0.1 0.1]; 
hSpeedBox = annotation('textbox', dim, 'String', 'Initializing...', 'FitBoxToText', 'on', 'BackgroundColor', 'white', 'EdgeColor', 'black', 'LineWidth', 1, 'FontSize', 12, 'FontWeight', 'bold');

% state box
dimState = [0.03 0.82 0.1 0.1]; 
hStateBox = annotation('textbox', dimState, 'String', 'STATE: INIT', 'FitBoxToText', 'on', 'BackgroundColor', 'white' ,'EdgeColor', 'black', 'LineWidth', 1, 'FontSize', 12, 'FontWeight', 'bold');

% plot v_profile
% f = figure('Name', 'Simulazione Robot', 'Color', 'w');
% v_init = 0;
% v_fwd = 0;

%% Simulation restart/init
while  isvalid(fig)
    disp('--- Start Simulation ---');
    
    % Restart of the scenario
    restart(scenario);
    
    % step count init
    step = 0;
    last_optimal = nan;

    % Kinematics variables restart/init
    currentPose = initialPose;
    egoCar.Position = [initialPose(1)-((L/2)-egoCar.RearOverhang)*cos(initialPose(3)), initialPose(2)-((L/2)-egoCar.RearOverhang)*sin(initialPose(3)), 0];
    egoCar.Yaw = rad2deg(initialPose(3));

    currentSpeed = initialSpeed;
    egoCar.Velocity = [initialSpeed, 0, 0];

    currentSteering = 0;

    % Previous variable restart/init
    previousOptimalOffsets = [];
    prevLocalPath = [];
    prevLocalPathCons = [];
    previousIdx = nan;
    stop_waypoint = nan;
    OffsetLocalPath = nan;
    OffsetLocalPathConservative = nan;
    v_profile = [];
    
    % Children init
    [localChunk, startIdx] = extractLocalHorizon(scenario.Actors(egoID), globalPlan, HORIZON_DISTANCE);
    [localPathCurvature, waypointsDistance] = pathCurvatureComputation(egoCar,localChunk);
    [Childrens, offsets] = generateChildren(localChunk, D_MAX, D_STEP);

    % Optimistic prediction mask init
    v_pred_optimistic = zeros(length(waypointsDistance), 1);
    v_temp = currentSpeed;
    for k = 1:length(waypointsDistance)
        v_temp = sqrt(v_temp^2 + 2 * AX_MAX * waypointsDistance(k));
        v_temp = min(v_temp, 13.88); % Speed limit
        v_pred_optimistic(k) = v_temp;
    end
    t_optimistic = timeDistribution(v_pred_optimistic, waypointsDistance);
    validMask_Optimistic = checkFeasibility(Childrens, scenario.Actors, egoCar, MIN_DIST, t_optimistic, localChunk); 

    % Conservative prediction mask init
    v_pred_conservative = ones(length(waypointsDistance), 1) * max(currentSpeed, 0.1);
    t_conservative = timeDistribution(v_pred_conservative, waypointsDistance);
    validMask_Conservative = checkFeasibility(Childrens, scenario.Actors, egoCar, MIN_DIST, t_conservative, localChunk);

    % Plot cleaning
    set(hOptimalPath, 'XData', [], 'YData', []);
    set(hOptimalPathCons, 'XData', [], 'YData', []);
    set(hSafePoints, 'XData', [], 'YData', []);
    set(hCollisions, 'XData', [], 'YData', []);


%% Simulation Cycle
    while advance(scenario) && size(localChunk,1) > 3
        
        % ------ Reciding horizon computation ------
        [localChunk, startIdx] = extractLocalHorizon(scenario.Actors(egoID), globalPlan, HORIZON_DISTANCE);
        
        % ------ Shift Logic ------
        if (startIdx >= previousIdx+1 && ~isnan(previousIdx))
            previousOptimalOffsets = previousOptimalOffsets(2:end);
            prevLocalPath = prevLocalPath(2:end,:);
            prevLocalPathCons = prevLocalPathCons(2:end,:);
            bestLocalPathCurvature = localPathCurvature(2:end);
            bestWaypointsDistance = waypointsDistance(2:end);
            
            if ~isempty(v_profile)
                v_profile = v_profile(2:end);
            end

            [Childrens, offsets] = generateChildren(localChunk, D_MAX, D_STEP);
        end

        % ------ Masks computation ------
        [chunkCurvature, chunkWaypoints] = pathCurvatureComputation(egoCar, localChunk);

        % Optimistic mask
        v_pred_optimistic = zeros(length(chunkWaypoints), 1);
        v_temp = currentSpeed;
        for k = 1:length(chunkWaypoints)
            v_temp = sqrt(v_temp^2 + 2 * AX_MAX * chunkWaypoints(k));
            v_temp = min(v_temp, 13.88); 
            v_pred_optimistic(k) = v_temp;
        end
        t_optimistic = timeDistribution(v_pred_optimistic, chunkWaypoints);
        validMask_Optimistic = checkFeasibility(Childrens, scenario.Actors, egoCar, MIN_DIST, t_optimistic, localChunk);

        % Conservative mask
        [~, v_pred_conservative, ~, ~] = generateSpeedProfile(currentSpeed, chunkCurvature, chunkWaypoints, K_SAFETY*0.6, AY_MAX, AX_MAX, sampleTime, nan, egoCar);
        t_conservative = timeDistribution(v_pred_conservative, chunkWaypoints);
        validMask_Conservative = checkFeasibility(Childrens, scenario.Actors, egoCar, MIN_DIST, t_conservative, localChunk);

        % variable update and cleaning
        previousIdx = startIdx;
        OffsetLocalPath = nan;
        bestLocalPath = [];
        stop_waypoint = nan;

        % ------ Optimal path computation ------
        if ~isempty(localChunk)
           
            rho_max = 1/sqrt(lr^2 + (Wheelbase^2/tand(35)));
            
            % Optimistic Optimal Path
            [bestLocalPath, OffsetLocalPath] = calculateOptimalPath(Childrens, validMask_Optimistic, offsets, localChunk, currentPose, W_D, W_PSI, W_CONS, previousOptimalOffsets, rho_max);
            
            % Conservative Optimal Path
            [bestLocalPathConservative, OffsetLocalPathConservative] = calculateOptimalPath(Childrens, validMask_Conservative, offsets, localChunk, currentPose, W_D, W_PSI, W_CONS, previousOptimalOffsets, rho_max);
 
            % ------ State: Following Path ------
            if ~isempty(bestLocalPath) && ~isempty(bestLocalPathConservative)
                stateStr = 'Following Path';

                % Previous variable update
                last_optimal=step;
                prevLocalPathCons = bestLocalPathConservative;
                prevLocalPath = bestLocalPath;
                previousOptimalOffsets = OffsetLocalPath;

                % speed profile computation
                [bestLocalPathCurvature, bestWaypointsDistance] = pathCurvatureComputation(egoCar, bestLocalPath);
                [v_ref, v_profile, v_init, v_fwd] = generateSpeedProfile(currentSpeed, bestLocalPathCurvature, bestWaypointsDistance, K_SAFETY, AY_MAX, AX_MAX, sampleTime, nan, egoCar);

                % steering angle computation
                steeringAngle = lateralControllerLookahead(currentPose, v_ref, bestLocalPath, Wheelbase, currentSteering, sampleTime, KD_STAR, KP_STAR, MAX_STEER_RATE);
            
            else
            % ------ State: Braking ------
                stateStr = 'Braking';
                
                % computation for the waypoint where we want a full stop
                if isscalar(OffsetLocalPath)
                    if isscalar(OffsetLocalPathConservative)
                        stop_waypoint = min(OffsetLocalPathConservative, OffsetLocalPath);
                    else
                    stop_waypoint = OffsetLocalPath;
                    end
                elseif isscalar(OffsetLocalPathConservative)
                    stop_waypoint = OffsetLocalPathConservative;
                else
                    stop_waypoint = nan;
                    disp("----------------ERRORE---------------")
                end

                % if there exist a previous optimal path follows that, else follow the global plan
                if ~isempty(prevLocalPath)
                    if stop_waypoint <= length(prevLocalPath)
                        path = prevLocalPath;
                    else
                        path = localChunk;
                    end
                else
                    path = localChunk;
                end
                
                % speed profile computation
                [localPathCurvature, waypointsDistance] = pathCurvatureComputation(egoCar, path);
                [v_ref, v_profile, v_init, v_fwd] = generateSpeedProfile(currentSpeed, localPathCurvature, waypointsDistance, K_SAFETY, AY_MAX, AX_MAX, sampleTime, stop_waypoint, egoCar);

                % steering angle computation
                steeringAngle = lateralControllerLookahead(currentPose, currentSpeed, path, Wheelbase, currentSteering, sampleTime, KD_STAR, KP_STAR, MAX_STEER_RATE);
            end 
            
            if v_profile(2) == 0 
            % ------ State: Full Stop ------
                stateStr = 'Full Stop';
                currentSpeed = max(currentSpeed-AX_MAX*sampleTime, 0);
            else
                currentSpeed = v_ref;
            end

            % Steering direction update
            currentSteering = steeringAngle;
            steeringAngle_rad = deg2rad(steeringAngle);

            % Kinematic computaion
            currentPose = updateKinematics(currentPose, v_ref, steeringAngle_rad, Wheelbase, lr, sampleTime);
           
            % Kinematic update
            egoCar.Position = [currentPose(1)-((L/2)-egoCar.RearOverhang)*cos(currentPose(3)), currentPose(2)-((L/2)-egoCar.RearOverhang)*sin(currentPose(3)), 0];
            egoCar.Yaw = rad2deg(currentPose(3));

            %% Plot functions

            % Reciding horizon waypoints
            if ~isempty(localChunk)
                set(hHorizon, 'XData', localChunk(:,1), 'YData', localChunk(:,2));
            end

            % steering line
            posX = currentPose(1);
            posY = currentPose(2);
            yaw = currentPose(3);

            frontAxleX = posX + lf * cos(yaw); 
            frontAxleY = posY + lf * sin(yaw);

            globalSteerAngle = yaw + steeringAngle_rad;
            lineLength = 5;

            endPointX = frontAxleX + lineLength * cos(globalSteerAngle);
            endPointY = frontAxleY + lineLength * sin(globalSteerAngle);

            set(hSteer3D, 'XData', [frontAxleX, endPointX], 'YData', [frontAxleY, endPointY], 'ZData', [0.5, 0.5]);

            % Childrens plot
            validMaskJoin = validMask_Conservative & validMask_Optimistic; 

            allX = Childrens(:, 1, :);
            allY = Childrens(:, 2, :);

            safeX = allX(validMaskJoin);
            safeY = allY(validMaskJoin);

            collX = allX(~validMaskJoin);
            collY = allY(~validMaskJoin);

            % Safe Childrens
            set(hSafePoints, 'XData', safeX(:), 'YData', safeY(:));

            % Collision Childrens
            set(hCollisions, 'XData', collX(:), 'YData', collY(:));

            % Optimal Path
            if ~isempty(prevLocalPath) && step-last_optimal <= 5
                set(hOptimalPath, 'XData', prevLocalPath(:,1), 'YData', prevLocalPath(:,2));
            else 
                set(hOptimalPath, 'XData', [], 'YData', []);
            end

            % % Conservative Optimal Path
            % if ~isempty(bestLocalPathConservative)
            %     set(hOptimalPathCons, 'XData', bestLocalPathConservative(:,1), 'YData', bestLocalPathConservative(:,2));
            % else
            %     set(hOptimalPathCons, 'XData', [], 'YData', []);
            % end

            % % Optimistic Optimal Path
            % if ~isempty(bestLocalPath)
            %     set(hOptimalPath, 'XData', bestLocalPath(:,1), 'YData', bestLocalPath(:,2));
            % else
            %     set(hOptimalPath, 'XData', [], 'YData', []);
            % end

            % % Speed profile
            % set(0, 'CurrentFigure', f);
            % 
            % tl = tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
            % xlabel(tl, 'Waypoint of local plan [k]');    
            % ylabel(tl, 'Speed [m/s]');
            % 
            % % Initial guess
            % nexttile
            % plot(v_init, 'k', 'LineWidth', 2);     
            % title('Initial Guess');
            % grid on; grid minor;
            % set(gca, 'FontSize', 11);
            % ylim([0 15]);
            % 
            % % Forward Pass 
            % nexttile
            % plot(v_init, 'k--', 'LineWidth', 1.5); hold on;
            % plot(v_fwd, 'b-', 'LineWidth', 2);
            % title('Forward Pass');
            % grid on; grid minor;
            % set(gca, 'FontSize', 11);
            % ylim([0 15]);
            % 
            % % Backward Pass
            % nexttile
            % plot(v_init, 'k--', 'LineWidth', 1.5); hold on;
            % plot(v_fwd, 'b-', 'LineWidth', 2);       
            % plot(v_profile, 'r-', 'LineWidth', 2);     
            % title('Backward Pass');
            % grid on; grid minor;
            % set(gca, 'FontSize', 11);
            % ylim([0 15]);
            % legend('Initial guess', 'Forward Pass', 'Backward Pass',  'Location', 'SouthEast');
            % 
            % ax = findobj(gcf, 'Type', 'Axes');
            % linkaxes(ax, 'x');
            % 
            % drawnow limitrate;
            % 
            % set(0, 'CurrentFigure', fig); 

        else
            % Plot cleaning
            set(hSafePoints, 'XData', [], 'YData', []);
            set(hCollisions, 'XData', [], 'YData', []);
        end
        
        % Speed box
        set(hSpeedBox, 'String', sprintf('Speed: %.2f m/s', currentSpeed));

        % State box
        set(hStateBox, 'String', ['STATE: ', stateStr]);

        step=step+1;
        pause(sampleTime);
    end
    
    if isvalid(fig)
        disp('End of cycle. Restart in 1 sec');
        pause(1.0);
    end
end