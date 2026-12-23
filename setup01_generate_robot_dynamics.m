%% DYNAMIC MODEL OF THE 3R ANTHROPOMORPHIC MANIPULATOR
% Run from the project folder with Symbolic Math Toolbox before simulating tasks 06 to 08.
% M(q,mp)*ddq + C(q,dq,mp)*dq + g(q,mp) + Bv*dq = tau
% This script writes M_robot, C_robot, cijk_robot, g_robot and inverseDynamicsRobot to disk.
% mp = concentrated mass at the end-effector
% mp = 0  : nominal model without payload
% mp = 1  : plant with 1 kg payload

%clearvars -except P_time V_time A_time t

%%  SYMBOLIC VARIABLES 

syms q1 q2 q3 real
syms dq1 dq2 dq3 real
syms ddq1 ddq2 ddq3 real
syms mp real

q   = [q1; q2; q3];
dq  = [dq1; dq2; dq3];
ddq = [ddq1; ddq2; ddq3];

%%  NUMERIC PARAMETERS 

a2 = 0.5;
a3 = 0.5;

lc2 = a2/2;
lc3 = a3/2;

m1 = 5;
m2 = 5;
m3 = 5;

r = 0.1;
grav = 9.81;

Im = 0.0004;
Bm = 0.0001;
nr = 100;

%%  LINK INERTIAS 

% Moment of inertia about the cylinder's longitudinal axis
I_parallel = 0.5*m1*r^2;

% Moment of inertia about a transverse axis passing through the CoM
I_perp_2 = (1/12)*m2*(3*r^2 + a2^2);
I_perp_3 = (1/12)*m3*(3*r^2 + a3^2);

% Link 1: cylinder axis along y1 (coincides with z0). 
% Transverse inertia does not affect the model due to purely longitudinal rotation.
I1_body = diag([I_perp_2, I_parallel, I_perp_2]);

% Link 2 and 3: cylinder axes along x2 and x3
I2_body = diag([I_parallel, I_perp_2, I_perp_2]);
I3_body = diag([I_parallel, I_perp_3, I_perp_3]);

%%  DH MATRICES 

A01 = [cos(q1), 0, sin(q1), 0;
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
T02 = simplify(A01*A12);
T03 = simplify(T02*A23);

R01 = T01(1:3,1:3);
R02 = T02(1:3,1:3);
R03 = T03(1:3,1:3);

%%  CENTERS OF MASS 

% Transformation from frame 1 to Link 2 CoM
A1c2 = [cos(q2), -sin(q2), 0, lc2*cos(q2);
        sin(q2),  cos(q2), 0, lc2*sin(q2);
        0,        0,       1, 0;
        0,        0,       0, 1]; % translate by lc2, not a2

% Transformation from frame 2 to Link 3 CoM
A2c3 = [cos(q3), -sin(q3), 0, lc3*cos(q3);
        sin(q3),  cos(q3), 0, lc3*sin(q3);
        0,        0,       1, 0;
        0,        0,       0, 1]; % translate by lc3

% Link 1 CoM is on the q1 axis
pc1 = sym([0; 0; 0]);

T0c2 = simplify(A01*A1c2);
T0c3 = simplify(T02*A2c3);

pc2 = simplify(T0c2(1:3,4));
pc3 = simplify(T0c3(1:3,4)); % link CoM position calculation

% End-effector position, required for the payload
pe = simplify(T03(1:3,4));

%%  LINEAR JACOBIANS 

Jv1 = simplify(jacobian(pc1,q));
Jv2 = simplify(jacobian(pc2,q));
Jv3 = simplify(jacobian(pc3,q));

% Linear Jacobian at the payload application point
Jve = simplify(jacobian(pe,q)); % based on J_pci formula

%%  ANGULAR JACOBIANS 

z0 = [0; 0; 1];

% Joint axes expressed in the base frame
z1 = R01(:,3);
z2 = R02(:,3);

Jw1 = [z0, zeros(3,1), zeros(3,1)];
Jw2 = [z0, z1,         zeros(3,1)];
Jw3 = [z0, z1,         z2]; % J_o_i using geometric Jacobian formula

%%  LINK INERTIAS 

% Inertia tensors expressed in the base frame
I1_base = simplify(R01*I1_body*R01.');
I2_base = simplify(R02*I2_body*R02.');
I3_base = simplify(R03*I3_body*R03.'); % transformation from i_I_i -> I_i

% Link 1 contribution
M1 = simplify( m1*Jv1.'*Jv1 + Jw1.'*I1_base*Jw1);

% Link 2 contribution
M2 = simplify( m2*Jv2.'*Jv2 + Jw2.'*I2_base*Jw2);

% Link 3 contribution
M3 = simplify( m3*Jv3.'*Jv3 + Jw3.'*I3_base*Jw3);

M_links = simplify(M1 + M2 + M3);

%%  MOTOR INERTIAS 

Mm = (nr^2*Im)*eye(3); % book formula 5.26

% Using assignment data:
% nr^2*Im = 4 kg m^2
Mm = sym(Mm);

%%  CONCENTRATED PAYLOAD 

% Point mass payload: only translational kinetic energy
M_payload = simplify(mp*Jve.'*Jve);  % mass at pe

%% INERTIA MATRIX 

M = simplify(M_links + Mm + M_payload);

%% POTENTIAL ENERGY 

% z0 points upwards, hence U = m*g*z
U_links = simplify( m1*grav*pc1(3) + m2*grav*pc2(3) + m3*grav*pc3(3));
U_payload = simplify(mp*grav*pe(3));

U = simplify(U_links + U_payload); 

% Gravity vector
g_q = simplify(jacobian(U,q).');

%%  CORIOLIS MATRIX 

C = sym(zeros(3,3));

for i = 1:3
    for j = 1:3
        for k = 1:3
            c_ijk = 0.5*(diff(M(i,j),q(k)) + diff(M(i,k),q(j)) - diff(M(j,k),q(i)) );
            C(i,j) = C(i,j) + c_ijk*dq(k);
        end
    end
end

C = simplify(C);

% Combined Coriolis and centrifugal vector
c_q_dq = simplify(C*dq);   % c(q,q_dot) vector

%% VISCOUS FRICTION

Bv = (nr^2*Bm)*eye(3);  % Bv matrix OK

% Using assignment data:
% nr^2*Bm = 1 N m s/rad

%% FINAL MODEL

tau = simplify(M*ddq + C*dq + g_q + Bv*dq);

%% GENERATION OF MATLAB FUNCTIONS

matlabFunction(M,'Vars',{q,mp},'File','M_robot','Optimize',true);
matlabFunction(C,'Vars',{q,dq,mp},'File','C_robot','Optimize',true);
matlabFunction(c_q_dq,'Vars',{q,dq,mp},'File','cijk_robot','Optimize',true);
matlabFunction(g_q,'Vars',{q,mp},'File','g_robot','Optimize',true);
matlabFunction(tau,'Vars',{q,dq,ddq,mp},'File','inverseDynamicsRobot','Optimize',true);