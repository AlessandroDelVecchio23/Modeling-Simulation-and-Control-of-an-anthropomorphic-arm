% Task 02. Plan and plot the Cartesian reference trajectory.
% This script clears the workspace. Run it before initializing the task-specific parameters.
clc; clear; close all;

% --- Set LaTeX as default interpreter for all plots ---
set(groot, 'defaultTextInterpreter', 'latex');
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');

%% 1. WAYPOINTS DEFINITION (3 x 11 Matrix)
P = zeros(3, 11);

% --- Straight Section ---
P(:, 1) = [0.4; -0.2; 0.3];  % Start
P(:, 2) = [0.4;  0.2; 0.3];  % End of straight section / Start of LPB

% --- Linear with Parabolic Blends (LPB) ---
P(:, 3) = [0.5;  0.3; 0.4];  % Via point 1
P(:, 4) = [0.6;  0.2; 0.25]; % Via point 2
P(:, 5) = [0.6;  0.0; 0.3];  % Via point 3
P(:, 6) = [0.5;  0.0; 0.2];  % End of LPB / Spline node 1

% --- Cubic Spline ---
P(:, 7) = [0.4; -0.1; 0.2];  % Spline node 2
P(:, 8) = [0.45; -0.3; 0.35];% Spline node 3
P(:, 9)  = [0.5; -0.4; 0.3]; % End of Spline / Start of Circle

% --- Circular Arc ---
P(:, 10) = [0.6; -0.3; 0.3]; % Circle via point
P(:, 11) = [0.5; -0.2; 0.3]; % End of Circle

%% 2. GEOMETRIC VERIFICATION OF POINTS (Spatial Plot)
figure('Name', 'Waypoints Planning', 'Color', 'w');
plot3(P(1,:), P(2,:), P(3,:), 'ko', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
hold on; grid on; axis equal; view(135, 30);
xlabel('$X$ [m]', 'Interpreter', 'latex'); 
ylabel('$Y$ [m]', 'Interpreter', 'latex'); 
zlabel('$Z$ [m]', 'Interpreter', 'latex');
% title('Verification of 11 Waypoints in Operational Space', 'Interpreter', 'latex');

% Adding numbering to understand the movement flow
for i = 1:size(P, 2)
    text(P(1,i)+0.015, P(2,i)+0.015, P(3,i)+0.015, sprintf('$P_{%d}$', i), ...
        'FontSize', 10, 'FontWeight', 'bold', 'Color', 'b', 'Interpreter', 'latex');
end

% Dashed line to grasp the nominal path (before interpolation)
plot3(P(1,:), P(2,:), P(3,:), 'k--', 'LineWidth', 1);

%% 3. GENERATION OF LOCAL TRAJECTORIES
dt = 0.001; % Global time step [s]

% =========================================================================
% BLOCK 1: Straight Section (P1 -> P2)
% =========================================================================
T_rect = 2.0; 
[t_rect, p_rect, v_rect, a_rect] = compute_rectilinear_quintic(P(:,1), P(:,2), T_rect, dt);

% =========================================================================
% BLOCK 2: Linear with Parabolic Blends (P2 -> P6)
% =========================================================================
P_lpb = P(:, 2:6); 
V_mag = 0.5;       
V_lpb = V_mag * ones(size(P_lpb, 2)-1, 1); 
dT_blend = 0.1;    

[t_lpb, p_lpb, v_lpb, a_lpb] = compute_blended_trajectory(P_lpb, V_lpb, dT_blend, dt);

% =========================================================================
% BLOCK 3: Cubic Splines (P6 -> P9)
% =========================================================================
P_cs = P(:, 6:9); 
T_cubic = 4.0; 

v_start_cubic = [0.0; 0.0; 0.0];   
a_start_cubic = [0.0; 0.0; 0.0];   
v_end_cubic   = [0.0; 0.0; 0.0];   
a_end_cubic   = [0.0; 0.0; 0.0];   

[t_cs, p_cs, v_cs, a_cs, ~] = compute_cubic_spline_trajectory(P_cs, T_cubic, ...
    v_start_cubic, a_start_cubic, v_end_cubic, a_end_cubic, dt);

% =========================================================================
% BLOCK 4: Circular Arc (P9 -> P11)
% =========================================================================
P_circ = P(:, 9:11);
pA = P_circ(:,1);
pB = P_circ(:,2);
pC = P_circ(:,3);

% Dynamic limits for automatic time calculation
vmax  = 1.5;   % [m/s]
atmax = 2.0;   % [m/s^2]
anmax = 3.0;   % [m/s^2]

[t_circ, p_circ, v_circ, a_circ] = compute_circular_trajectory(pA, pB, pC, vmax, atmax, anmax, dt);


%% 4. OVERALL TIMING LAW (Global Stitching)
% Collecting local results into cell arrays for easy iteration
t_cell = {t_rect, t_lpb, t_cs, t_circ}; 
p_cell = {p_rect, p_lpb, p_cs, p_circ};
v_cell = {v_rect, v_lpb, v_cs, v_circ};
a_cell = {a_rect, a_lpb, a_cs, a_circ}; 

% Initialization of global vectors
t_global = [];
p_global = [];
v_global = [];
a_global = [];
t_offset = 0; % Initial time offset

for i = 1:length(t_cell)
    t_curr = t_cell{i};
    p_curr = p_cell{i};
    v_curr = v_cell{i};
    a_curr = a_cell{i};
    
    % Shifting the local time vector forward
    t_shifted = t_curr + t_offset;
    
    if i == 1
        t_global = t_shifted;
        p_global = p_curr;
        v_global = v_curr;
        a_global = a_curr;
    else
        % Discarding the first sample (index 2:end) to avoid 
        % duplicating the time instant at the junction node
        t_global = [t_global, t_shifted(2:end)];
        p_global = [p_global, p_curr(:, 2:end)];
        v_global = [v_global, v_curr(:, 2:end)];
        a_global = [a_global, a_curr(:, 2:end)];
    end
    
    % Updating the offset for the next block with the last calculated instant
    t_offset = t_global(end);
end

%% 5. VALIDATION PLOTS
% --- 3D Plot of Spatial Trajectory (1x2 Subplot) ---
figure('Name', 'Complete Trajectory Validation', 'Color', 'w');

% Left Plot (View 1)
subplot(1, 2, 1);
plot3(P(1,:), P(2,:), P(3,:), 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 6, 'DisplayName', 'Knots');
hold on; grid on; axis equal; view(135, 30);
plot3(p_rect(1,:), p_rect(2,:), p_rect(3,:), 'b-', 'LineWidth', 2.5, 'DisplayName', '1. Straight Line ($P_1 \rightarrow P_2$)');
plot3(p_lpb(1,:), p_lpb(2,:), p_lpb(3,:), 'g-', 'LineWidth', 2.5, 'DisplayName', '2. LPB ($P_2 \rightarrow P_6$)');
plot3(p_cs(1,:), p_cs(2,:), p_cs(3,:), 'm-', 'LineWidth', 2.5, 'DisplayName', '3. Cubic Spline ($P_6 \rightarrow P_9$)');
plot3(p_circ(1,:), p_circ(2,:), p_circ(3,:), 'r-', 'LineWidth', 2.5, 'DisplayName', '4. Circular Arc ($P_9 \rightarrow P_{11}$)');
xlabel('$X$ [m]', 'Interpreter', 'latex'); 
ylabel('$Y$ [m]', 'Interpreter', 'latex'); 
zlabel('$Z$ [m]', 'Interpreter', 'latex');
% title('View 1', 'Interpreter', 'latex');
legend('Location', 'best', 'Interpreter', 'latex');

% Right Plot (View 2)
subplot(1, 2, 2);
plot3(P(1,:), P(2,:), P(3,:), 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 6, 'DisplayName', 'Knots');
hold on; grid on; axis equal; view(45, 15); % Different view angle
plot3(p_rect(1,:), p_rect(2,:), p_rect(3,:), 'b-', 'LineWidth', 2.5, 'DisplayName', '1. Straight Line ($P_1 \rightarrow P_2$)');
plot3(p_lpb(1,:), p_lpb(2,:), p_lpb(3,:), 'g-', 'LineWidth', 2.5, 'DisplayName', '2. LPB ($P_2 \rightarrow P_6$)');
plot3(p_cs(1,:), p_cs(2,:), p_cs(3,:), 'm-', 'LineWidth', 2.5, 'DisplayName', '3. Cubic Spline ($P_6 \rightarrow P_9$)');
plot3(p_circ(1,:), p_circ(2,:), p_circ(3,:), 'r-', 'LineWidth', 2.5, 'DisplayName', '4. Circular Arc ($P_9 \rightarrow P_{11}$)');
xlabel('$X$ [m]', 'Interpreter', 'latex'); 
ylabel('$Y$ [m]', 'Interpreter', 'latex'); 
zlabel('$Z$ [m]', 'Interpreter', 'latex');
% title('View 2', 'Interpreter', 'latex');
legend('Location', 'best', 'Interpreter', 'latex');

% --- Plot of Global Kinematic Profiles ---
figure('Name', 'Global Kinematic Profiles', 'Color', 'w');

subplot(3,1,1);
plot(t_global, p_global', 'LineWidth', 1.5); grid on;
ylabel('Position [m]', 'Interpreter', 'latex'); 
legend('$p_x$', '$p_y$', '$p_z$', 'Location', 'best', 'Interpreter', 'latex');
% title('Overall Timing Law: Position, Velocity and Acceleration', 'Interpreter', 'latex');
xlim([0, t_global(end)]);

subplot(3,1,2);
plot(t_global, v_global', 'LineWidth', 1.5); grid on;
ylabel('Velocity [m/s]', 'Interpreter', 'latex'); 
legend('$v_x$', '$v_y$', '$v_z$', 'Location', 'best', 'Interpreter', 'latex');
xlim([0, t_global(end)]);

subplot(3,1,3);
plot(t_global, a_global', 'LineWidth', 1.5); grid on;
ylabel('Acceleration [m/s$^2$]', 'Interpreter', 'latex'); 
xlabel('Time [s]', 'Interpreter', 'latex'); 
legend('$a_x$', '$a_y$', '$a_z$', 'Location', 'best', 'Interpreter', 'latex');
xlim([0, t_global(end)]);


%% ========================================================================
% LOCAL FUNCTIONS
% =========================================================================

function [traj_t, traj_p, traj_v, traj_a] = compute_rectilinear_quintic(p_start, p_end, Tf, dt)
    traj_t = 0:dt:Tf;
    if traj_t(end) ~= Tf, traj_t = [traj_t, Tf]; end
    N_pts = length(traj_t);
    traj_p = zeros(3, N_pts); traj_v = zeros(3, N_pts); traj_a = zeros(3, N_pts);
    delta_p = p_end - p_start;
    for i = 1:N_pts
        tau = traj_t(i) / Tf; 
        s      = 10*tau^3 - 15*tau^4 + 6*tau^5;
        s_dot  = (30*tau^2 - 60*tau^3 + 30*tau^4) / Tf;
        s_ddot = (60*tau - 180*tau^2 + 120*tau^3) / Tf^2;
        traj_p(:, i) = p_start + delta_p * s;
        traj_v(:, i) = delta_p * s_dot;
        traj_a(:, i) = delta_p * s_ddot;
    end
end

function [traj_t, traj_p, traj_v, traj_a] = compute_blended_trajectory(P, V, dT_blend, dt)
    N = size(P, 2);
    num_segments = N - 1;
    L = zeros(num_segments, 1); k = zeros(3, num_segments);       
    for i = 1:num_segments
        dp = P(:, i+1) - P(:, i); L(i) = norm(dp); k(:, i) = dp / L(i);
    end
    T_nominal = zeros(N, 1);
    for i = 2:N, T_nominal(i) = T_nominal(i-1) + L(i-1)/V(i-1); end
    t_start_blend = zeros(N, 1); t_end_blend = zeros(N, 1);
    for i = 2:N-1
        t_start_blend(i) = T_nominal(i) - dT_blend/2;
        t_end_blend(i)   = T_nominal(i) + dT_blend/2;
    end
    t_start_decel = T_nominal(end) - dT_blend/2;
    T_total = T_nominal(end) + dT_blend/2; 
    traj_t = 0:dt:T_total;
    if abs(traj_t(end) - T_total) > 1e-6, traj_t = [traj_t, T_total]; end
    num_pts = length(traj_t);
    traj_p = zeros(3, num_pts); traj_v = zeros(3, num_pts); traj_a = zeros(3, num_pts);
    for idx = 1:num_pts
        t = traj_t(idx);
        is_blend = false; blend_idx = 0;
        for i = 2:N-1
            if t >= (t_start_blend(i) - 1e-12) && t <= (t_end_blend(i) + 1e-12)
                is_blend = true; blend_idx = i; break;
            end
        end
        is_final_decel = (t >= t_start_decel - 1e-12);
        if is_blend && ~is_final_decel
            i = blend_idx;
            k1 = k(:, i-1); V1 = V(i-1); k2 = k(:, i); V2 = V(i); t1 = t_start_blend(i);
            p_t1 = P(:, i) - V1 * (dT_blend / 2) * k1;
            acc_blend = (k2*V2 - k1*V1) / dT_blend;
            traj_p(:, idx) = p_t1 + k1*V1*(t - t1) + 0.5 * acc_blend * (t - t1)^2;
            traj_v(:, idx) = k1*V1 + acc_blend * (t - t1);
            traj_a(:, idx) = acc_blend;
        elseif is_final_decel
            V_last = V(end) * k(:, end);
            acc_decel = -V_last / dT_blend; 
            p_t_decel = P(:, end) - V_last * (dT_blend / 2); t_rel = t - t_start_decel;
            traj_p(:, idx) = p_t_decel + V_last * t_rel + 0.5 * acc_decel * t_rel^2;
            traj_v(:, idx) = V_last + acc_decel * t_rel;
            traj_a(:, idx) = acc_decel;
        else
            seg_idx = 1;
            for i = 1:num_segments
                t_lower = 0; if i > 1, t_lower = t_end_blend(i); end
                t_upper = T_total; if i < num_segments, t_upper = t_start_blend(i+1); else, t_upper = t_start_decel; end
                if t >= (t_lower - 1e-12) && t <= (t_upper + 1e-12), seg_idx = i; break; end
            end
            i = seg_idx; sigma = V(i) * (t - T_nominal(i)); 
            traj_p(:, idx) = P(:, i) + sigma * k(:, i);
            traj_v(:, idx) = V(i) * k(:, i); traj_a(:, idx) = [0; 0; 0]; 
        end
    end
    traj_p(:, end) = P(:, end); traj_v(:, end) = [0; 0; 0]; traj_a(:, end) = [0; 0; 0];
end

function [t_vec, P_t, V_t, A_t, t_k] = compute_cubic_spline_trajectory(P, T_total, v0, a0, vf, af, dt)
    N = size(P, 2);
    distances = zeros(1, N-1);
    for i = 1:N-1, distances(i) = norm(P(:, i+1) - P(:, i)); end
    total_distance = sum(distances);
    t_k = zeros(1, N); t_k(1) = 0.0;
    for i = 2:N, t_k(i) = t_k(i-1) + (distances(i-1) / total_distance) * T_total; end
    t_a = t_k(1) + (t_k(2) - t_k(1)) / 2;
    t_b = t_k(end-1) + (t_k(end) - t_k(end-1)) / 2;
    t_extended = [t_k(1), t_a, t_k(2:end-1), t_b, t_k(end)];
    M_intervals = length(t_extended) - 1; 
    dt_intervals = diff(t_extended);
    t_vec = t_k(1):dt:t_k(end);
    if t_vec(end) ~= t_k(end), t_vec = [t_vec, t_k(end)]; end
    N_samples = length(t_vec);
    P_t = zeros(3, N_samples); V_t = zeros(3, N_samples); A_t = zeros(3, N_samples);
    for dim = 1:3
        q_reals = P(dim, :);
        q0_dot = v0(dim); q0_ddot = a0(dim); qf_dot = vf(dim); qf_ddot = af(dim);
        M_eq = 4 * M_intervals;
        A_poly = zeros(M_eq, M_eq); b_poly = zeros(M_eq, 1); row = 1;
        A_poly(row, 1) = 1; b_poly(row) = q_reals(1); row = row + 1;
        A_poly(row, 5) = 1; A_poly(row, 6) = dt_intervals(2); A_poly(row, 7) = dt_intervals(2)^2; A_poly(row, 8) = dt_intervals(2)^3; b_poly(row) = q_reals(2); row = row + 1; 
        A_poly(row, 9) = 1; b_poly(row) = q_reals(2); row = row + 1; 
        A_poly(row, 9) = 1; A_poly(row, 10) = dt_intervals(3); A_poly(row, 11) = dt_intervals(3)^2; A_poly(row, 12) = dt_intervals(3)^3; b_poly(row) = q_reals(3); row = row + 1; 
        A_poly(row, 13) = 1; b_poly(row) = q_reals(3); row = row + 1; 
        A_poly(row, 17) = 1; A_poly(row, 18) = dt_intervals(5); A_poly(row, 19) = dt_intervals(5)^2; A_poly(row, 20) = dt_intervals(5)^3; b_poly(row) = q_reals(4); row = row + 1; 
        A_poly(row, 1) = 1; A_poly(row, 2) = dt_intervals(1); A_poly(row, 3) = dt_intervals(1)^2; A_poly(row, 4) = dt_intervals(1)^3; A_poly(row, 5) = -1; row = row + 1;
        A_poly(row, 2) = 1; A_poly(row, 3) = 2*dt_intervals(1); A_poly(row, 4) = 3*dt_intervals(1)^2; A_poly(row, 6) = -1; row = row + 1;
        A_poly(row, 3) = 2; A_poly(row, 4) = 6*dt_intervals(1); A_poly(row, 7) = -2; row = row + 1;
        A_poly(row, 13) = 1; A_poly(row, 14) = dt_intervals(4); A_poly(row, 15) = dt_intervals(4)^2; A_poly(row, 16) = dt_intervals(4)^3; A_poly(row, 17) = -1; row = row + 1;
        A_poly(row, 14) = 1; A_poly(row, 15) = 2*dt_intervals(4); A_poly(row, 16) = 3*dt_intervals(4)^2; A_poly(row, 18) = -1; row = row + 1;
        A_poly(row, 15) = 2; A_poly(row, 16) = 6*dt_intervals(4); A_poly(row, 19) = -2; row = row + 1;
        A_poly(row, 6) = 1; A_poly(row, 7) = 2*dt_intervals(2); A_poly(row, 8) = 3*dt_intervals(2)^2; A_poly(row, 10) = -1; row = row + 1;
        A_poly(row, 7) = 2; A_poly(row, 8) = 6*dt_intervals(2); A_poly(row, 11) = -2; row = row + 1;
        A_poly(row, 10) = 1; A_poly(row, 11) = 2*dt_intervals(3); A_poly(row, 12) = 3*dt_intervals(3)^2; A_poly(row, 14) = -1; row = row + 1;
        A_poly(row, 11) = 2; A_poly(row, 12) = 6*dt_intervals(3); A_poly(row, 15) = -2; row = row + 1;
        A_poly(row, 2) = 1; b_poly(row) = q0_dot; row = row + 1; 
        A_poly(row, 3) = 2; b_poly(row) = q0_ddot; row = row + 1; 
        A_poly(row, 18) = 1; A_poly(row, 19) = 2*dt_intervals(5); A_poly(row, 20) = 3*dt_intervals(5)^2; b_poly(row) = qf_dot; row = row + 1; 
        A_poly(row, 19) = 2; A_poly(row, 20) = 6*dt_intervals(5); b_poly(row) = qf_ddot; 
        coeffs = A_poly \ b_poly; C = reshape(coeffs, 4, M_intervals)'; 
        for j = 1:N_samples
            t = t_vec(j);
            if t >= t_extended(end) - 1e-12, idx_interv = M_intervals;
            else
                idx_interv = 1;
                for i = 1:M_intervals
                    if t >= (t_extended(i) - 1e-12) && t < (t_extended(i+1) + 1e-12), idx_interv = i; end
                end
            end
            t_local = t - t_extended(idx_interv);
            c0 = C(idx_interv, 1); c1 = C(idx_interv, 2); c2 = C(idx_interv, 3); c3 = C(idx_interv, 4);
            P_t(dim, j) = c0 + c1*t_local + c2*t_local^2 + c3*t_local^3;
            V_t(dim, j) = c1 + 2*c2*t_local + 3*c3*t_local^2;
            A_t(dim, j) = 2*c2 + 6*c3*t_local;
        end
    end
end

function [traj_t, P, V, A_vec] = compute_circular_trajectory(pA, pB, pC, vmax, atmax, anmax, dt)
    % 1. Definition of the local frame and center calculation
    n1 = (pB - pA) / norm(pB - pA); 
    n2 = (pC - pA) / norm(pC - pA);
    xt = n1; 
    zt = cross(n1, n2) / norm(cross(n1, n2)); 
    yt = cross(zt, xt);
    Rt = [xt, yt, zt]; 
    rt = pA;
    
    t_pAB = Rt' * (pB - pA); 
    t_pAC = Rt' * (pC - pA);
    x_B = t_pAB(1); y_B = t_pAB(2); 
    x_C = t_pAC(1); y_C = t_pAC(2);
    
    M = [0, 0, 1; x_B, y_B, 1; x_C, y_C, 1];
    b_vec = [0; -(x_B^2 + y_B^2); -(x_C^2 + y_C^2)];
    abc = M \ b_vec; 
    x0 = -abc(1)/2; 
    y0 = -abc(2)/2; 
    r = sqrt((x0^2 + y0^2) - abc(3));
    C0 = [x0; y0; 0]; 
    
    % 2. Calculation of angles to trace ONLY the desired arc
    phi_i = atan2(-y0, -x0);           % Angle of pA (start of arc)
    phi_f = atan2(y_C - y0, x_C - x0); % Angle of pC (end of arc)
    
    % Calculation of the swept angle (delta_phi)
    % The local frame is defined to make the motion counterclockwise
    delta_phi = phi_f - phi_i;
    if delta_phi <= 0
        delta_phi = delta_phi + 2*pi;
    end
    
    % 3. Time calculation based on the ARC length (delta_phi * r)
    arc_length = delta_phi * r;
    Tf_v = arc_length / vmax;          
    Tf_a = sqrt((2 * arc_length) / atmax);   
    Tf = max(Tf_v, Tf_a) * 1.5;          
    
    traj_t = 0:dt:Tf;
    if traj_t(end) ~= Tf, traj_t = [traj_t, Tf]; end
    N_pts = length(traj_t);
    P = zeros(3, N_pts); V = zeros(3, N_pts); A_vec = zeros(3, N_pts);
    
    % 4. Kinematic generation of the arc
    for j = 1:N_pts
        tau = traj_t(j) / Tf; 
        s = 10*tau^3 - 15*tau^4 + 6*tau^5;
        s_dot = (30*tau^2 - 60*tau^3 + 30*tau^4) / Tf;
        s_ddot = (60*tau - 180*tau^2 + 120*tau^3) / (Tf^2);
        
        % Replacing 2*pi with delta_phi to stop exactly at pC
        angle = phi_i + delta_phi * s;
        p_target = C0 + r * [cos(angle); sin(angle); 0];
        p_prime_target = delta_phi * r * [-sin(angle);  cos(angle); 0];
        p_double_prime_target = -(delta_phi^2) * r * [cos(angle); sin(angle); 0];
        
        P(:, j) = rt + Rt * p_target;
        V(:, j) = Rt * (p_prime_target * s_dot);
        A_vec(:, j) = Rt * (p_prime_target * s_ddot + p_double_prime_target * s_dot^2);
    end
end