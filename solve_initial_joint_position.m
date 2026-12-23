% Optional. Use the first planned Cartesian point and the link lengths a2 and a3.
p_start = p_global(:, 1);

% Forward kinematics of the 3R arm
k_dir = @(q) [
    cos(q(1)) * (a2*cos(q(2)) + a3*cos(q(2)+q(3)));
    sin(q(1)) * (a2*cos(q(2)) + a3*cos(q(2)+q(3)));
    a2*sin(q(2)) + a3*sin(q(2)+q(3))
];

% Cartesian position residual for the root finder
err_fun = @(q) k_dir(q) - p_start;

% Solve for the initial joint position using the specified initial guess.
options = optimoptions('fsolve', 'Display', 'none', 'TolFun', 1e-9);
q0_esatto = fsolve(err_fun, [0; 0.5; -0.5], options);

% Store the joint configuration and set the initial joint velocity to zero.
q0 = q0_esatto;
q_dot0 = [0; 0; 0];