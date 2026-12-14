Final Project Documentation for Kinematics/Dynamics using a single arm manipulator for battery pack implementation

Sources for use:
https://www.mathworks.com/help/robotics/ug/model-and-control-a-manipulator-arm-with-simscape.html

Sophia changes to run:
In command terminal matlab:
1. SCARA_Robot_Construction
2. Model_and_Control_SCARA_IK_Loop   (N = 10 for testing; remove that line for all 540 cells if you want)
3. check_collision
4. check_control                     (uses Control.slx)
5. out = sim('Control_fsm');