% buildPack Generates 3D top-center coordinates for a grid of cylindrical cells.
% pitch: center-to-center spacing in meters (must be >= cellDiam)

clc 
clearvars

% Load Model 

load_robot = load("scaraRobot.mat");
robot = load_robot.robot;

% robot = loadrobot('abbYuMi','Gravity',[0,0,9.81]);

% Create a visulaization to replay simulated trajectories

iviz = interactiveRigidBodyTree(robot);
ax = gca;

% Define Battery Container

[x_locations, y_locations, z_top, z_bottom, batteryCells, patchHandles]= buildPack(0.018, 0.065, 30,18, [1,1,0], [1, 1, 0], 0.025, ax);

% Define Battery Module 

[x_mod, y_mod, z_mod, z_mod_bottom, batteryCells_mod, patchHandles_mod]= buildPack(0.018, 0.065, 30,18, [-1,-1,0], [-1, -1, 0], 0.025, ax);

% Caculate inverse Kinematics

