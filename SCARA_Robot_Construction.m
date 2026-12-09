

%% Build Dh table for SCARA robot

L1 = 1; % Placeholder
d1 = 1; % Placeholder
L2 = 1; % Placeholder
d2 = 0.01;% Placeholder
d4 = 0.5;% Placeholder
dhTable = [L1, 0, d1,  0; L2 0 d2 0; 0 0 0 0; 0 0 -d4 0]; % a, d, alpha, theta
radius = 0.04; % radius to build arms

body1 = rigidBody('body1');
jnt1 = rigidBodyJoint('jnt1','revolute');
setFixedTransform(jnt1, dhTable(1,:),"dh");

% Example: Add a 3D cylinder visual along Link 1 (length L1, radius 0.04 m)
radius = 0.04;
visualTform = trvec2tform([-L1/2, L1, 0]) * eul2tform([0, pi/2, 0]);
addVisual(body1, "Cylinder", [radius, L1], trvec2tform([-L1,0,0]));
addVisual(body1, "Cylinder", [radius, L1], trvec2tform([0,0,L1]))


body1.Joint = jnt1;

robot = rigidBodyTree;
addBody(robot,body1,'base')

%% Next Rigid Body

body2 = rigidBody('body2');
jnt2 = rigidBodyJoint('jnt2','revolute');
jnt2.HomePosition = 0; % placeholder
setFixedTransform(jnt2, dhTable(2,:),"dh");
body2.Joint = jnt2;
addBody(robot,body2,'body1');

%% Add remaining SCARA rigid bodies

body3 = rigidBody('body3');
body4 = rigidBody('body4');
jnt3 = rigidBodyJoint('jnt3','prismatic'); % slides along rail
setFixedTransform(jnt3,dhTable(3,:),"dh");
body3.Joint = jnt3;

addBody(robot,body3,'body2'); % adds 3 to 2

jnt4 = rigidBodyJoint('jnt4','revolute'); % End Effector
setFixedTransform(jnt4,dhTable(4,:),"dh");
body4.Joint = jnt4;
addBody(robot,body4,'body3');

%% visualise robot

showdetails(robot);
figure;
show(robot);
axis equal;
view(3);

iviz = interactiveRigidBodyTree(robot);
ax = gca;

%% Save variable robot

save('scaraRobot.mat','robot');