function [pe,J] = kinematics_robot(q,a2,a3)

%{
Goal: Compute the solution of kinematics and differential kinematics direct
problems

Inputs:
- q: joint variables
- a2: length of link 2
- a3: length of link 3

Outputs:
- pe: position of the end effector
- J: geometric jacobian

%}

%% Extract the joint coordinates
q1 = q(1); 
q2 = q(2); 
q3 = q(3);

%% Homogeneous transformation matrices
A01 = [cos(q1), 0, sin(q1),  0;
           sin(q1), 0, -cos(q1), 0;
           0,       1, 0,        0;
           0,       0, 0,        1];
           
A12 = [cos(q2), -sin(q2), 0, a2*cos(q2);
           sin(q2),  cos(q2), 0, a2*sin(q2);
           0,        0,       1, 0;
           0,        0,       0, 1];
           
A23 = [cos(q3), -sin(q3), 0, a3*cos(q3);
           sin(q3),  cos(q3), 0, a3*sin(q3);
           0,        0,       1, 0;
           0,        0,       0, 1];

T01 = A01;
T02 = T01 * A12;
T03 = T02 * A23;

%% Position of the end effector
pe = T03(1:3, 4);

%% Geometric Jacobian

% Positions of the frame origins
p0 = [0; 0; 0];
p1 = T01(1:3, 4);
p2 = T02(1:3, 4);

% Joint axes expressed in the base frame
z0 = [0; 0; 1];
z1 = T01(1:3, 3);
z2 = T02(1:3, 3);

Jp = [cross(z0, pe - p0), cross(z1, pe - p1), cross(z2, pe - p2)];
Jo = [z0, z1, z2];
    
J = [Jp; Jo];

end



