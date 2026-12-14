% buildPack Generates 3D top-center coordinates for a grid of cylindrical cells.
% pitch: center-to-center spacing in meters (must be >= cellDiam)

clc 
clearvars

% Load Model 

load_robot = load("scaraRobot.mat");
robot = load_robot.robot;
robot.DataFormat = 'row';

% robot = loadrobot('abbYuMi','Gravity',[0,0,9.81]);

% Create a visulaization to replay simulated trajectories

iviz = interactiveRigidBodyTree(robot);
ax = gca;

% Define Battery Container and module
cellDiam   = 0.018;
cellHeight = 0.065;
cellGap    = 0.002;
row_length.container = 30;
row_length.module = 30;
column_length.container = 18;
column_length.module = 18;
bottom_left.container = [0.75, 0, 0];
top_right.container   = [1.5, 1, 0];

bottom_left.module = [-.25,0,0];
top_right.module = [-1, 1, 0];


[x_locations, y_locations, z_top, z_bottom, batteryCells, patchHandles]= buildPack(cellDiam, cellHeight,...
    row_length.container,column_length.container,...
    bottom_left.container , top_right.container, cellGap, ax);

% Define Battery Module 

[x_mod, y_mod, z_mod, z_mod_bottom, batteryCells_mod, patchHandles_mod]= buildPack(cellDiam, cellHeight,...
    row_length.module,column_length.module,...
    bottom_left.module, top_right.module, cellGap, ax);

% Calculate inverse Kinematics
calcIK = inverseKinematics('RigidBodyTree',robot);

%initialize weights
%SCARA cannot rotate with respect to roll or pitch (x or y) axis due to the
%nature of the robot frame, set to zero
w = [0,0,1,1,1,1];

endEffector = robot.BodyNames{end};

initGuess = homeConfiguration(robot);
R_ee = axang2tform([1 0 0 pi]); % End-effector pointing down

%% Solve IK at every battery in the pack and module (needs work)

% N = numel(x_locations);

% make all locations column arrays
x_locations = x_locations(:);
y_locations = y_locations(:);
z_top = z_top(:);
x_mod = x_mod(:);
y_mod = y_mod(:);
z_mod = z_mod(:);

    % Build the 8 states for the gripper

    offset.step1 = [0, 0, 0.025]; %step1 --> move to grasp approach position
    %offset.step2 = [0, 0 , -0.025]; % step2 --> move to grasp position and open gripper
    offset.step2 = [0, 0, 0];
    % offset.step3 = true;% step_3 close gripper is a boolean command here
    offset.step4 = [0, 0 , 2 * cellHeight]; %step 4 move to the battery out twice the height of the battery
    offset.step5 = [0, 0 , 2 * cellHeight]; %step 5 move to the battery above twice the height of the battery over the new pack
    %offset.step6 = [0, 0 , -0.025]; % step 6 pace the battery in the pack
    offset.step6 = [0, 0, 0];
    % offset.step7 = false; % step 7 is open the gripper
    offset.step8 = [0, 0, 0.025]; % step 8: move to place departure position

% 5. Preallocate Full Configuration Sequence (6 motion waypoints per cell)
N = numel(x_locations); 
N = 10; %testing
numWaypoints = 6;
numJoints = numel(initGuess);

configSequence = zeros(N * numWaypoints, numJoints);
gripperClosed  = false(N * numWaypoints, 1); % Tracks steps 3 (true) & 7 (false

for i = 1:N

    pos_pack = [x_locations(i),y_locations(i),z_top(i)]; % the location of the top of the batteries in the pack
    pos_mod = [x_mod(i),y_mod(i),z_mod(i)]; % the location of the top of the batteries in the new battery
    
    H_Position = trvec2tform(pos_pack) * axang2tform([1 0 0 pi]); % not used, only for reference
    H_Battery = trvec2tform(pos_mod) * axang2tform([1 0 0 pi]); % not used, only for reference

    H1 = trvec2tform(pos_pack + offset.step1) * R_ee; % Step 1: grasp approach
    H2 = trvec2tform(pos_pack + offset.step2) * R_ee; % Step 2: grasp (+ step 3 close)
    H4 = trvec2tform(pos_pack + offset.step4) * R_ee; % Step 4: lift out
    H5 = trvec2tform(pos_mod  + offset.step5) * R_ee; % Step 5: move over module
    H6 = trvec2tform(pos_mod  + offset.step6) * R_ee; % Step 6: place (+ step 7 open)
    H8 = trvec2tform(pos_mod  + offset.step8) * R_ee; % Step 8: depart

   % Solve inverse Kinematics for the entire configuration sequence 

    [q1, sol1] = calcIK(endEffector, H1, w, initGuess);
    [q2, sol2] = calcIK(endEffector, H2, w, q1);
    [q4, sol4] = calcIK(endEffector, H4, w, q2);
    [q5, sol5] = calcIK(endEffector, H5, w, q4);
    [q6, sol6] = calcIK(endEffector, H6, w, q5);
    [q8, sol8] = calcIK(endEffector, H8, w, q6);

    poseErrors = [sol1.PoseErrorNorm, sol2.PoseErrorNorm, sol4.PoseErrorNorm, ...
                  sol5.PoseErrorNorm, sol6.PoseErrorNorm, sol8.PoseErrorNorm];

    if any(poseErrors > 1e-3)
        warning('Cell %d not reachable (max error: %.4f m). Reconfigure pack.', i, max(poseErrors));
        configSequence = configSequence(1:(i - 1) * numWaypoints, :);
        gripperClosed  = gripperClosed(1:(i - 1) * numWaypoints);
        break
    end

    % Store all 6 waypoints and gripper states for cell i
    idx = (i - 1) * numWaypoints + (1:numWaypoints);
    configSequence(idx, :) = [q1; q2; q4; q5; q6; q8];
    gripperClosed(idx)     = [false; true; true; true; false; false];

    % Start next cell's approach from the end of this cycle
    initGuess = q8;
end

configSequence(:,4) = 0;
axis(ax, [-1.4 1.4 -1.4 1.4 0 1.3]);
view(ax, 45, 30);
% 6. Replay Full Solved Configuration Sequence
for k = 1:size(configSequence, 1)
    iviz.Configuration = configSequence(k, :);
    drawnow;
    pause(0.2);
end

% setup for Control_fsm
robot.DataFormat = 'column';
robot.Gravity = [0 0 -9.81];
q0 = configSequence(1,:)';