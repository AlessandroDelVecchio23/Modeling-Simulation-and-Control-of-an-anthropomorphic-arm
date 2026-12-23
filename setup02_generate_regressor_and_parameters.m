%% ========================================================================
% Generate the full dynamic regressor for robust control.
% Run with Symbolic Math Toolbox to write Y_robot_robust_full.m to the project folder.
% M(q)*ddqr + C(q,dq)*dqr + g(q) + Bv*dq
%       = Y(q,dq,dqr,ddqr)*rho
% For tasks 06 and 07, run the nominal parameter sections after trajectory planning to set rho0.
% The full parameter vector rho contains
% - 11 standard parameters per link
% - the point payload mass
% - three viscous friction coefficients
%% ========================================================================

%clear;
%clc;

%% Joint variables

syms q1 q2 q3 real
syms dq1 dq2 dq3 real

% Filtered reference signals for robust control
syms dqr1 dqr2 dqr3 real
syms ddqr1 ddqr2 ddqr3 real

q = [q1; q2; q3];
dq = [dq1; dq2; dq3];

dqr = [dqr1; dqr2; dqr3];
ddqr = [ddqr1; ddqr2; ddqr3];

%% Known geometry

a2 = sym(0.5);
a3 = sym(0.5);

grav = sym(9.81);

%% Link 1 parameters

syms mL1 real

syms h1x h1y h1z real
h1 = [h1x; h1y; h1z];

syms I1xx I1xy I1xz I1yy I1yz I1zz real

Ibar1 = [ ...
    I1xx, I1xy, I1xz;
    I1xy, I1yy, I1yz;
    I1xz, I1yz, I1zz
    ];

syms Jr1 real

pi1 = [ ...
    mL1;
    h1x;
    h1y;
    h1z;
    I1xx;
    I1xy;
    I1xz;
    I1yy;
    I1yz;
    I1zz;
    Jr1
    ];

%% Link 2 parameters

syms mL2 real

syms h2x h2y h2z real
h2 = [h2x; h2y; h2z];

syms I2xx I2xy I2xz I2yy I2yz I2zz real

Ibar2 = [ ...
    I2xx, I2xy, I2xz;
    I2xy, I2yy, I2yz;
    I2xz, I2yz, I2zz
    ];

syms Jr2 real

pi2 = [ ...
    mL2;
    h2x;
    h2y;
    h2z;
    I2xx;
    I2xy;
    I2xz;
    I2yy;
    I2yz;
    I2zz;
    Jr2
    ];

%% Link 3 parameters

syms mL3 real

syms h3x h3y h3z real
h3 = [h3x; h3y; h3z];

syms I3xx I3xy I3xz I3yy I3yz I3zz real

Ibar3 = [ ...
    I3xx, I3xy, I3xz;
    I3xy, I3yy, I3yz;
    I3xz, I3yz, I3zz
    ];

syms Jr3 real

pi3 = [ ...
    mL3;
    h3x;
    h3y;
    h3z;
    I3xx;
    I3xy;
    I3xz;
    I3yy;
    I3yz;
    I3zz;
    Jr3
    ];

%% Payload and friction

syms mp real
syms b1 b2 b3 real

Bv = diag([b1,b2,b3]);

%% Full parameter vector

rho = [ ...
    pi1;
    pi2;
    pi3;
    mp;
    b1;
    b2;
    b3
    ];

fprintf('Numero parametri completi: %d\n',length(rho));

%% Denavit-Hartenberg transformations

A01 = [ ...
    cos(q1), 0, sin(q1),  0;
    sin(q1), 0, -cos(q1), 0;
    0,       1, 0,         0;
    0,       0, 0,         1
    ];

A12 = [ ...
    cos(q2), -sin(q2), 0, a2*cos(q2);
    sin(q2),  cos(q2), 0, a2*sin(q2);
    0,        0,       1, 0;
    0,        0,       0, 1
    ];

A23 = [ ...
    cos(q3), -sin(q3), 0, a3*cos(q3);
    sin(q3),  cos(q3), 0, a3*sin(q3);
    0,        0,       1, 0;
    0,        0,       0, 1
    ];

T01 = A01;
T02 = simplify(A01*A12);
T03 = simplify(T02*A23);

R01 = T01(1:3,1:3);
R02 = T02(1:3,1:3);
R03 = T03(1:3,1:3);

%% Joint pivot positions

% For a revolute joint, the pivot of link i lies at the origin
% of the preceding frame.

p0 = sym([0;0;0]);
p1 = simplify(T01(1:3,4));
p2 = simplify(T02(1:3,4));

% End-effector position
pe = simplify(T03(1:3,4));

%% Linear velocities of the joint pivots

Jp1 = simplify(jacobian(p0,q));
Jp2 = simplify(jacobian(p1,q));
Jp3 = simplify(jacobian(p2,q));

vp1 = simplify(Jp1*dq);
vp2 = simplify(Jp2*dq);
vp3 = simplify(Jp3*dq);

%% Angular velocities

z0 = [0;0;1];

z1 = R01(:,3);
z2 = R02(:,3);

Jw1 = [z0, zeros(3,1), zeros(3,1)];
Jw2 = [z0, z1, zeros(3,1)];
Jw3 = [z0, z1, z2];

omega1 = simplify(Jw1*dq);
omega2 = simplify(Jw2*dq);
omega3 = simplify(Jw3*dq);

%% Skew-symmetric matrix

S = @(v) [ ...
     0,    -v(3),  v(2);
     v(3),  0,    -v(1);
    -v(2),  v(1),  0
    ];

%% Kinetic energy of link 1

T1 = simplify( ...
      0.5*mL1*(vp1.'*vp1) ...
    + omega1.'*R01*S(h1)*R01.'*vp1 ...
    + 0.5*omega1.'*R01*Ibar1*R01.'*omega1 ...
    + 0.5*Jr1*dq1^2);

%% Kinetic energy of link 2

T2 = simplify( ...
      0.5*mL2*(vp2.'*vp2) ...
    + omega2.'*R02*S(h2)*R02.'*vp2 ...
    + 0.5*omega2.'*R02*Ibar2*R02.'*omega2 ...
    + 0.5*Jr2*dq2^2);

%% Kinetic energy of link 3

T3 = simplify( ...
      0.5*mL3*(vp3.'*vp3) ...
    + omega3.'*R03*S(h3)*R03.'*vp3 ...
    + 0.5*omega3.'*R03*Ibar3*R03.'*omega3 ...
    + 0.5*Jr3*dq3^2);

%% Payload kinetic energy

Jve = simplify(jacobian(pe,q));
ve = simplify(Jve*dq);

Tpayload = simplify(0.5*mp*(ve.'*ve));

%% Total kinetic energy

T = simplify(T1 + T2 + T3 + Tpayload);

%% Potential energy

% Gravitational acceleration expressed in the base frame
g0 = [0;0;-grav];

U1 = simplify(-g0.'*(mL1*p0 + R01*h1));
U2 = simplify(-g0.'*(mL2*p1 + R02*h2));
U3 = simplify(-g0.'*(mL3*p2 + R03*h3));

Upayload = simplify(-mp*g0.'*pe);

U = simplify(U1 + U2 + U3 + Upayload);

%% Inertia matrix

% The Hessian follows from T = (1/2) * dq' * M * dq.
M = simplify(hessian(T,dq));

%% Gravity vector

g_q = simplify(jacobian(U,q).');

%% Coriolis matrix

C = sym(zeros(3,3));

for i = 1:3
    for j = 1:3
        for k = 1:3

            cijk = 0.5*( ...
                  diff(M(i,j),q(k)) ...
                + diff(M(i,k),q(j)) ...
                - diff(M(j,k),q(i)) );

            C(i,j) = C(i,j) + cijk*dq(k);

        end
    end
end

C = simplify(C);

%% Dynamic term for robust control
%
% C depends on the measured joint velocity dq.
% In the control law, C multiplies the filtered reference velocity dqr.
% Viscous friction acts on dq.

tau_r = simplify( ...
      M*ddqr ...
    + C*dqr ...
    + g_q ...
    + Bv*dq);

%% Full regressor

Y = simplify(jacobian(tau_r,rho));

fprintf('Dimensione Y: %d x %d\n',size(Y,1),size(Y,2));

%% Verify linearity in the parameters

residual = simplify(tau_r - Y*rho);

disp('Residuo tau_r - Y*rho:');
disp(residual);

if all(isAlways(residual == zeros(3,1)))
    disp('Verifica superata: tau_r = Y*rho.');
else
    warning('Il residuo non risulta simbolicamente nullo.');
end

%% Generate the numerical regressor function

matlabFunction(Y, ...
    'Vars',{q,dq,dqr,ddqr}, ...
    'File','Y_robot_robust_full', ...
    'Optimize',true);

disp('Generata funzione Y_robot_robust_full.m');


%% Nominal vector for the reduced regressor
%% Nominal parameters

a2  = 0.5;
a3  = 0.5;

lc2 = a2/2;
lc3 = a3/2;

m1 = 5;
m2 = 5;
m3 = 5;

r = 0.1;

nr = 100;
Im = 0.0004;
Bm = 0.0001;

% Controller estimate of the payload mass
mp_hat = 0;

%% Nominal inertias

I_parallel = 0.5*m1*r^2;

I_perp_2 = (1/12)*m2*(3*r^2 + a2^2);
I_perp_3 = (1/12)*m3*(3*r^2 + a3^2);

% Inertia tensor components used by the model
I1y = I_parallel;

I2x = I_parallel;
I2y = I_perp_2;
I2z = I_perp_2;

I3x = I_parallel;
I3y = I_perp_3;
I3z = I_perp_3;

% Reflected rotor inertias
J1 = nr^2*Im;
J2 = nr^2*Im;
J3 = nr^2*Im;

%% Reduced dynamic coefficients

rho1 = I1y + J1 ...
    + 0.5*( ...
          I2x + I2y ...
        + m2*lc2^2 ...
        + (m3 + mp_hat)*a2^2 ...
        + I3x + I3y ...
        + m3*lc3^2 ...
        + mp_hat*a3^2 );

rho2 = 0.5*( ...
      I2y ...
    + m2*lc2^2 ...
    + (m3 + mp_hat)*a2^2 ...
    - I2x );

rho3 = 0.5*( ...
      I3y ...
    + m3*lc3^2 ...
    + mp_hat*a3^2 ...
    - I3x );

rho4 = m3*lc3 + mp_hat*a3;

rho5 = ...
      I2z + I3z + J2 ...
    + m2*lc2^2 ...
    + m3*(a2^2 + lc3^2) ...
    + mp_hat*(a2^2 + a3^2);

rho6 = ...
      I3z ...
    + m3*lc3^2 ...
    + mp_hat*a3^2;

rho7 = J3;

rho8 = ...
      m2*lc2 ...
    + (m3 + mp_hat)*a2;

%% Viscous friction coefficients

b1 = nr^2*Bm;
b2 = nr^2*Bm;
b3 = nr^2*Bm;

rho0 = [ ...
    rho1;
    rho2;
    rho3;
    rho4;
    rho5;
    rho6;
    rho7;
    rho8;
    b1;
    b2;
    b3
    ];