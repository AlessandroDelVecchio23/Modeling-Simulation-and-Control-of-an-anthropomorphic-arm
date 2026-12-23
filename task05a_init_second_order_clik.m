% Task 05a. Prepare the second-order CLIK reference and gains.
% Run after trajectory_planning_02, then simulate task05b_second_order_clik. Tasks 06 to 08 also use these references.

dt = 0.001;

%% 1. Desired Cartesian acceleration
% Use the planned acceleration when it is available in the workspace.
% Otherwise estimate it by differentiating the desired velocity.
if ~exist('a_global', 'var')
    a_global = [diff(v_global, 1, 2) / dt, zeros(3, 1)];
end

%% 2. Extend the trajectory with a stationary hold
T_ext = 8.0; % Final position hold duration in seconds
t_ext = (t_global(end) + dt : dt : t_global(end) + T_ext);
N_ext = length(t_ext);

% Keep the final position constant for all hold samples.
p_ext = repmat(p_global(:, end), 1, N_ext);

% Set the velocity and acceleration to zero during the hold.
v_ext = zeros(3, N_ext);
a_ext = zeros(3, N_ext);

% Append the hold samples to the trajectory.
t_global_ext = [t_global, t_ext];
p_global_ext = [p_global, p_ext];
v_global_ext = [v_global, v_ext];
a_global_ext = [a_global, a_ext];

%% 3. From Workspace inputs with columns for time, X, Y and Z
Yd      = [t_global_ext', p_global_ext'];
Yd_dot  = [t_global_ext', v_global_ext'];
Yd_ddot = [t_global_ext', a_global_ext'];

%% 4. Manipulator geometry
a2 = 0.5;
a3 = 0.5;
a = [a2; a3];

%% 5. Second-order controller gains
% Tracking error dynamics follow ddot(e) + Kd*dot(e) + Kp*e = 0.
% wn is the natural frequency and xi the damping ratio. The simulation uses the gains assigned below.
wn = 20; % rad/s
xi = 1.0;

kp_val = wn^2;          % 400
kd_val = 2 * xi * wn;   % 40
kp_val = 100;
kd_val = 10;

Kp = diag([kp_val, kp_val, kp_val]);
Kd = diag([kd_val, kd_val, kd_val]);

%% 6. Joint initial conditions for the two integrators
% Initial joint position and velocity
q0      = [0.0; 0.5; -0.5];
q_dot0  = [0.0; 0.0; 0.0];




%% 7. Adaptive controller gains
% SIGMA sets the sliding surface s = dot(e) + SIGMA*e.
SIGMA = diag([10, 10, 10]);  

% Proportional gain on the sliding variable
KD_adat = diag([50, 50, 50]); 

% Parameter adaptation gain matrix
K_rho = diag([5, 5, 5, 5, 5, 5, 5, 5, 1, 1, 1]);