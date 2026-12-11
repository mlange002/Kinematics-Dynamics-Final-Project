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

% Define Battery Container

[x_locations, y_locations, z_top, z_bottom, batteryCells, patchHandles]= buildPack(0.018, 0.065, 30,18, [1,1,0], [1, 1, 0], 0.025, ax);

% Define Battery Module 

[x_mod, y_mod, z_mod, z_mod_bottom, batteryCells_mod, patchHandles_mod]= buildPack(0.018, 0.065, 30,18, [-1,-1,0], [-1, -1, 0], 0.025, ax);

% Calculate inverse Kinematics
calcIK = inverseKinematics('RigidBodyTree',robot);

%initialize weights
%SCARA cannot rotate with respect to roll or pitch (x or y) axis due to the
%nature of the robot frame, set to zero
w = [0,0,1,1,1,1];

endEffector = robot.BodyNames{end};

initGuess = homeConfiguration(robot);

%% Solve IK at every battery in the pack and module (needs work)

N = numel(x_locations);

x_locations = x_locations(:);
y_locations = y_locations(:);
z_top = z_top(:);
x_mod = x_mod(:);
y_mod = y_mod(:);
z_mod = z_mod(:);

config_pack = zeros(1,4,N);
config_battery = zeros(1,4,N);

for i = 1:N

    position_pack = [x_locations(i),y_locations(i),z_top(i)];
    position_battery = [x_mod(i),y_mod(i),z_mod(i)];
    
        H_Position = trvec2tform(position_pack) * axang2tform([1 0 0 pi]);
H_Battery = trvec2tform(position_battery) * axang2tform([1 0 0 pi]);

[qPosition, solutionPos] = calcIK(endEffector,H_Position,w,initGuess);
[qBattery, solutionBattery] = calcIK(endEffector,H_Battery,w,qPosition);

iviz.Configuration = qPosition;

config_pack(:,:,i) = qPosition;
config_battery(:,:,i) = qBattery;

initGuess = qPosition;
qPosition = qBattery;

end

% 7. Replay Solved Configurations in Visualization
for i = 1:N
    iviz.Configuration = config_pack(i, :);
    drawnow;
    pause(0.3);

    iviz.Configuration = config_battery(i, :);
    drawnow;
    pause(0.3);
end

% %confirm that SCARA can reach battery pack cell
% testPosition = [x_locations(1,1),y_locations(1,1),z_top(1,1)];
% testBattery = [x_mod(1,1),y_mod(1,1),z_mod(1,1)];
% 
% %define homogeneous transformations
% %multiplies and concatinates vects to create HT matrix
% H_Position = trvec2tform(testPosition) * axang2tform([1 0 0 pi]);
% H_Battery = trvec2tform(testBattery) * axang2tform([1 0 0 pi]);
% 
% %compute for IK of joints given HT
% [qPosition, solutionPos] = calcIK(endEffector,H_Position,w,initGuess);
% [qBattery, solutionBattery] = calcIK(endEffector,H_Battery,w,qPosition);
% 
% %update visual to match IK
% iviz.Configuration = qPosition;
% 
% %%run disp(solutionPos.Status) and disp(solutionPos.PoseErrorNorm) on
% %%command line to confirm that IK is working correctly
