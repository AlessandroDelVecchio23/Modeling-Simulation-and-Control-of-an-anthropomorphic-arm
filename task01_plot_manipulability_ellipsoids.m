% Task 01. Plot manipulability ellipsoids and the manipulability map. Run independently.
clc; clear; close all;

% Use LaTeX formatting for all plotted text and axis tick labels
set(groot, 'defaultTextInterpreter', 'latex');
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');
set(groot, 'defaultColorbarTickLabelInterpreter', 'latex');

% Geometric parameters
a2 = 0.5;
a3 = 0.5;

% Pedestal height (used only for graphical visualization)
h_base = a2 / 2;

% Generate a unit sphere for the ellipsoids
[sx, sy, sz] = sphere(30);
sphere_points = [sx(:)'; sy(:)'; sz(:)'];

% --- CONFIGURATION DEFINITIONS ---
q_elbow_near = [pi/6; pi/4; -0.3];
q_shoulder_near = [pi/4; pi/3 + 0.05; pi/3 + 0.05];
q_generic = [pi/4; pi/4; -pi/3];

Q_singularities = [q_elbow_near, q_shoulder_near];

% Graphical scale factors and 3-D parameters
scale_vel = 0.15;
scale_force = 0.03;

% Appearance parameters
r_link = 0.025;               % Link radius
r_joint = 0.05;               % Joint radius (reduced)
l_joint = 0.12;               % Joint cylinder length
col_link = [0.2, 0.4, 0.6];   % Steel blue
col_joint = [0.8, 0.6, 0.2];  % Bronze

% =========================================================================
% FIGURE 1: SEPARATE VELOCITY AND FORCE SUBPLOTS (NEAR-SINGULARITIES)
% =========================================================================
figure('Name', 'Manipulability Ellipsoids (Near-Singularities)', 'Color', 'w');

% --- PLOT 1: VELOCITY ---
ax1 = subplot(1,2,1); hold on; grid on; axis equal;
view(45, 30);
xlabel('$X\,[\mathrm{m}]$', 'Interpreter', 'latex');
ylabel('$Y\,[\mathrm{m}]$', 'Interpreter', 'latex');
zlabel('$Z\,[\mathrm{m}]$', 'Interpreter', 'latex');
% title('Velocity Manipulability (Near-Singularities)', 'Interpreter', 'latex');
xlim([-1, 1]); ylim([-1, 1]); zlim([-0.3, 1.2]);

% --- PLOT 2: FORCE ---
ax2 = subplot(1,2,2); hold on; grid on; axis equal;
view(45, 30);
xlabel('$X\,[\mathrm{m}]$', 'Interpreter', 'latex');
ylabel('$Y\,[\mathrm{m}]$', 'Interpreter', 'latex');
zlabel('$Z\,[\mathrm{m}]$', 'Interpreter', 'latex');
% title('Force Manipulability (Near-Singularities)', 'Interpreter', 'latex');
xlim([-1, 1]); ylim([-1, 1]); zlim([-0.3, 1.2]);

for i = 1:size(Q_singularities, 2)
    q = Q_singularities(:, i);
    q1 = q(1); q2 = q(2); q3 = q(3);

    [pe, J] = kinematics_robot(q, a2, a3);
    Jp = J(1:3, :);

    % Geometric points
    p_base = [0; 0; -h_base];
    p1 = [0; 0; 0];
    p2 = [a2*cos(q1)*cos(q2); a2*sin(q1)*cos(q2); a2*sin(q2)];

    % Joint rotation axes
    z0 = [0; 0; 1];
    z1 = [sin(q1); -cos(q1); 0];
    z2 = z1;

    % Draw the 3-D robot
    axes(ax1);
    draw_3D_robot(p_base, p1, p2, pe, z0, z1, z2, ...
        r_link, r_joint, l_joint, col_link, col_joint);
    axes(ax2);
    draw_3D_robot(p_base, p1, p2, pe, z0, z1, z2, ...
        r_link, r_joint, l_joint, col_link, col_joint);

    [U, S, ~] = svd(Jp);

    % Velocity ellipsoid
    ell_vel_pts = U * S * sphere_points;
    ex = reshape(ell_vel_pts(1,:)*scale_vel + pe(1), size(sx));
    ey = reshape(ell_vel_pts(2,:)*scale_vel + pe(2), size(sy));
    ez = reshape(ell_vel_pts(3,:)*scale_vel + pe(3), size(sz));
    axes(ax1);
    surf(ex, ey, ez, 'FaceColor', 'b', 'FaceAlpha', 0.4, ...
        'EdgeColor', 'none');

    % Force ellipsoid
    S_inv = zeros(3);
    for j = 1:3
        if S(j,j) > 1e-6
            S_inv(j,j) = 1 / S(j,j);
        else
            S_inv(j,j) = 1 / 1e-6;
        end
    end
    ell_force_pts = U * S_inv * sphere_points;
    fx = reshape(ell_force_pts(1,:)*scale_force + pe(1), size(sx));
    fy = reshape(ell_force_pts(2,:)*scale_force + pe(2), size(sy));
    fz = reshape(ell_force_pts(3,:)*scale_force + pe(3), size(sz));
    axes(ax2);
    surf(fx, fy, fz, 'FaceColor', 'r', 'FaceAlpha', 0.4, ...
        'EdgeColor', 'none');
end

axes(ax1); camlight('headlight'); lighting gouraud; material dull;
axes(ax2); camlight('headlight'); lighting gouraud; material dull;

% =========================================================================
% FIGURE 2: OVERLAID COMPARISON FOR A GENERIC CONFIGURATION
% =========================================================================
figure('Name', 'Direct Comparison (Generic Configuration)', 'Color', 'w');
ax3 = axes; hold on; grid on; axis equal;
view(45, 30);
xlabel('$X\,[\mathrm{m}]$', 'Interpreter', 'latex');
ylabel('$Y\,[\mathrm{m}]$', 'Interpreter', 'latex');
zlabel('$Z\,[\mathrm{m}]$', 'Interpreter', 'latex');
% title('Ellipsoid Overlay (Generic Configuration)', 'Interpreter', 'latex');
xlim([-1, 1]); ylim([-1, 1]); zlim([-0.3, 1.2]);

q_single = q_generic;
q1 = q_single(1); q2 = q_single(2); q3 = q_single(3);

[pe_s, J_s] = kinematics_robot(q_single, a2, a3);
Jp_s = J_s(1:3, :);

p_base_s = [0; 0; -h_base];
p1_s = [0; 0; 0];
p2_s = [a2*cos(q1)*cos(q2); a2*sin(q1)*cos(q2); a2*sin(q2)];

z0_s = [0; 0; 1];
z1_s = [sin(q1); -cos(q1); 0];
z2_s = z1_s;

% Draw the 3-D robot
draw_3D_robot(p_base_s, p1_s, p2_s, pe_s, z0_s, z1_s, z2_s, ...
    r_link, r_joint, l_joint, col_link, col_joint);

[U_s, S_s, ~] = svd(Jp_s);

S_inv_s = zeros(3);
for i = 1:3
    if S_s(i,i) > 1e-6
        S_inv_s(i,i) = 1 / S_s(i,i);
    else
        S_inv_s(i,i) = 1 / 1e-6;
    end
end
ell_vel_s = U_s * S_s * sphere_points;
ell_force_s = U_s * S_inv_s * sphere_points;

% Plot the velocity ellipsoid (blue)
ex_s = reshape(ell_vel_s(1,:)*scale_vel + pe_s(1), size(sx));
ey_s = reshape(ell_vel_s(2,:)*scale_vel + pe_s(2), size(sy));
ez_s = reshape(ell_vel_s(3,:)*scale_vel + pe_s(3), size(sz));
surf(ex_s, ey_s, ez_s, 'FaceColor', 'b', 'FaceAlpha', 0.4, ...
    'EdgeColor', 'none');

% Plot the force ellipsoid (red)
fx_s = reshape(ell_force_s(1,:)*scale_force + pe_s(1), size(sx));
fy_s = reshape(ell_force_s(2,:)*scale_force + pe_s(2), size(sy));
fz_s = reshape(ell_force_s(3,:)*scale_force + pe_s(3), size(sz));
surf(fx_s, fy_s, fz_s, 'FaceColor', 'r', 'FaceAlpha', 0.4, ...
    'EdgeColor', 'none');

camlight('headlight'); lighting gouraud; material dull;

% Geometric parameters
a2 = 0.5;
a3 = 0.5;

% Joint-space discretization
q1_vec = linspace(0, pi, 40);
q2_vec = linspace(-pi/2, pi/2, 40);
q3_vec = linspace(-pi, pi, 40);

% Initialize plotting vectors
X = zeros(1, length(q1_vec)*length(q2_vec)*length(q3_vec));
Y = zeros(size(X));
Z = zeros(size(X));
W = zeros(size(X)); % Manipulability-index vector
idx = 1;

% Compute the manipulability index at every workspace point
for q1 = q1_vec
    for q2 = q2_vec
        for q3 = q3_vec
            q = [q1; q2; q3];
            [pe, J] = kinematics_robot(q, a2, a3);

            % Extract Jp and compute Yoshikawa's index
            Jp = J(1:3, :);
            w_index = abs(det(Jp));

            % Store the data
            X(idx) = pe(1);
            Y(idx) = pe(2);
            Z(idx) = pe(3);
            W(idx) = w_index;
            idx = idx + 1;
        end
    end
end

% --- EXTRACT A HORIZONTAL SLICE IN THE XY PLANE ---
% Select a slice at a constant Z value (for example, Z = 0.3 m) using a tolerance
Z_cut = 0.0;
tol = 0.02;
mask_xy = abs(Z - Z_cut) < tol;
X_slice = X(mask_xy);
Y_slice = Y(mask_xy);
W_slice = W(mask_xy);

% =========================================================================
% MANIPULABILITY MAP (3-D VIEW AND 2-D SLICE)
% =========================================================================
figure('Name', 'Manipulability Map (Workspace)', 'Color', 'w');

% --- SUBPLOT 1: 3-D VIEW ---
subplot(1, 2, 1);
hold on; grid on; axis equal;
view(135, 30);
xlabel('$X\,[\mathrm{m}]$', 'Interpreter', 'latex');
ylabel('$Y\,[\mathrm{m}]$', 'Interpreter', 'latex');
zlabel('$Z\,[\mathrm{m}]$', 'Interpreter', 'latex');
% title('3-D View ($Y \geq 0$)', 'Interpreter', 'latex');
scatter3(X, Y, Z, 15, W, 'filled', 'MarkerFaceAlpha', 0.6);
colormap('turbo');
xlim([-1.2 1.2]); ylim([-0.1 1.2]); zlim([-1.2 1.2]);

% --- SUBPLOT 2: 2-D VIEW (HORIZONTAL SLICE IN THE XY PLANE) ---
subplot(1, 2, 2);
hold on; grid on; axis equal;
xlabel('$X\,[\mathrm{m}]$', 'Interpreter', 'latex');
ylabel('$Y\,[\mathrm{m}]$', 'Interpreter', 'latex');
% title(sprintf('XY-Plane Slice ($Z \\approx %.2f\,\\mathrm{m}$)', Z_cut), ...
%     'Interpreter', 'latex');
% Use a 2-D scatter plot with slightly larger, more clearly defined points
scatter(X_slice, Y_slice, 25, W_slice, 'filled', ...
    'MarkerFaceAlpha', 0.8);
colormap('turbo');
xlim([-1.2 1.2]); ylim([-0.0 1.2]);

% Add the colorbar
cb = colorbar;
cb.TickLabelInterpreter = 'latex';
cb.Label.String = '$\mathrm{Manipulability\ index}\; w = |\det(J_p)|$';
cb.Label.Interpreter = 'latex';
cb.Label.FontSize = 11;
cb.Label.FontWeight = 'bold';

% =========================================================================
% LOCAL FUNCTIONS FOR 3-D RENDERING
% =========================================================================

function draw_3D_robot(p_base, p1, p2, pe, z0, z1, z2, ...
        r_link, r_joint, l_joint, col_link, col_joint)
    % Draw links as cylinders
    draw_cylinder(p_base, p1, r_link, col_link);
    draw_cylinder(p1, p2, r_link, col_link);
    draw_cylinder(p2, pe, r_link, col_link);

    % Draw joints as centered cylinders with intersecting axes
    draw_joint(p_base, z0, r_joint, l_joint, col_joint);
    draw_joint(p1, z1, r_joint, l_joint, col_joint);
    draw_joint(p2, z2, r_joint, l_joint, col_joint);
end

function draw_joint(center, axis_dir, radius, length, color)
    axis_dir = axis_dir / norm(axis_dir);
    p1 = center - axis_dir * (length/2);
    p2 = center + axis_dir * (length/2);
    draw_cylinder(p1, p2, radius, color);
end

function draw_cylinder(p1, p2, r, color)
    v = p2 - p1;
    L = norm(v);
    if L < 1e-6, return; end

    [X, Y, Z] = cylinder(r, 20);
    Z = Z * L;
    z_dir = [0; 0; 1];
    v_dir = v / L;
    c = dot(z_dir, v_dir);

    if c > 0.999
        R = eye(3);
    elseif c < -0.999
        R = diag([1, -1, -1]);
    else
        cross_prod = cross(z_dir, v_dir);
        s = norm(cross_prod);
        axis_rot = cross_prod / s;
        K = [0, -axis_rot(3), axis_rot(2); ...
            axis_rot(3), 0, -axis_rot(1); ...
            -axis_rot(2), axis_rot(1), 0];
        R = eye(3) + s*K + (1-c)*(K^2);
    end

    X2 = zeros(size(X)); Y2 = zeros(size(Y)); Z2 = zeros(size(Z));
    for k1 = 1:size(X,1)
        for k2 = 1:size(X,2)
            p_rot = R * [X(k1,k2); Y(k1,k2); Z(k1,k2)] + p1;
            X2(k1,k2) = p_rot(1);
            Y2(k1,k2) = p_rot(2);
            Z2(k1,k2) = p_rot(3);
        end
    end

    surf(X2, Y2, Z2, 'FaceColor', color, 'EdgeColor', 'none');

    % Close the cylinder ends with caps
    fill3(X2(1,:), Y2(1,:), Z2(1,:), color, 'EdgeColor', 'none');
    fill3(X2(2,:), Y2(2,:), Z2(2,:), color, 'EdgeColor', 'none');
end