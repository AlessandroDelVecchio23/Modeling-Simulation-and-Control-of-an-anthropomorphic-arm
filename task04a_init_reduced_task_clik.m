% Task 04a. Run after trajectory_planning_02, then simulate task04b_pseudoinverse_clik.
dt = 0.001;

% 1. Select the two task coordinates (X and Y).
% Use the first two rows of the Cartesian position and velocity references.
p_global_xy = p_global(1:2, :);
v_global_xy = v_global(1:2, :);

% 2. Extend the trajectory with a stationary hold.
T_ext = 8.0; % Final position hold duration in seconds
t_ext = (t_global(end) + dt : dt : t_global(end) + T_ext); % Time samples during the hold
N_ext = length(t_ext); 

% Repeat the final planar position for all hold samples.
p_ext = repmat(p_global_xy(:, end), 1, N_ext); 

% Set both planar velocity components to zero during the hold.
v_ext = zeros(2, N_ext); 

% Append the hold samples to the planned trajectory.
t_global_ext = [t_global, t_ext];
p_global_ext = [p_global_xy, p_ext];
v_global_ext = [v_global_xy, v_ext];

% ------------------------------------------------------
% 3. Format inputs for the From Workspace blocks.
% Each array contains the time column followed by the X and Y components.
Yd     = [t_global_ext', p_global_ext']; 
Yd_dot = [t_global_ext', v_global_ext']; 

% 4. Manipulator geometry
a2 = 0.5;
a3 = 0.5;
a = [a2; a3]; % Link lengths

% 5. Controller gain
% The two Cartesian task coordinates require a 2-by-2 gain matrix.
K = diag([5, 5]); 

% 6. Initial joint coordinates for the integrator
q0 = [0.0; 0.5; -0.5];