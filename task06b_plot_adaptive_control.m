% Task 06b. Plot the joint-space adaptive control results.
% Prepare the step 05a references, nominal rho0 and generated dynamics before simulating task06a_adaptive_control.

%% 1. Read the simulation results from the workspace
% If signals are stored in the SimulationOutput object out, extract them as follows.
% e_q = out.e_q; e_q_dot = out.e_q_dot; sigma = out.sigma; tau = out.tau;

% Time vector shared by the signals
t = e_q.Time;

% Joint position error
e_q_val = squeeze(e_q.Data);
if size(e_q_val, 1) == 3 && size(e_q_val, 2) ~= 3, e_q_val = e_q_val'; end

% Joint velocity error
eq_dot_val = squeeze(e_q_dot.Data);
if size(eq_dot_val, 1) == 3 && size(eq_dot_val, 2) ~= 3, eq_dot_val = eq_dot_val'; end

% Sliding variable
sigma_val = squeeze(sigma.Data);
if size(sigma_val, 1) == 3 && size(sigma_val, 2) ~= 3, sigma_val = sigma_val'; end

% Control torques
tau_val = squeeze(tau.Data);
if size(tau_val, 1) == 3 && size(tau_val, 2) ~= 3, tau_val = tau_val'; end

%% 2. Plot colours and settings
c_j1 = [0.00, 0.45, 0.74]; % Blue
c_j2 = [0.85, 0.33, 0.10]; % Orange
c_j3 = [0.93, 0.69, 0.13]; % Ochre
line_w = 1.5;
leg_str = {'Giunto 1', 'Giunto 2', 'Giunto 3'};


%% Figure 1. Joint position and velocity errors
figure('Name', 'Errori nello Spazio dei Giunti (Adaptive)', ...
       'Color', 'w', 'Units', 'pixels');

% Joint position error
ax1 = subplot(1, 2, 1);
plot(t, e_q_val(:, 1), 'Color', c_j1, 'LineWidth', line_w); hold on;
plot(t, e_q_val(:, 2), 'Color', c_j2, 'LineWidth', line_w);
plot(t, e_q_val(:, 3), 'Color', c_j3, 'LineWidth', line_w);
grid on; set(gca, 'GridLineStyle', ':', 'GridAlpha', 0.6);
title('Errore di Posizione $e_q$', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Tempo [s]', 'FontSize', 11);
ylabel('$e_q$ [rad]', 'Interpreter', 'latex', 'FontSize', 12);
xlim([t(1), t(end)]);
legend(leg_str, 'Location', 'best', 'FontSize', 10);

% Joint velocity error
ax2 = subplot(1, 2, 2);
plot(t, eq_dot_val(:, 1), 'Color', c_j1, 'LineWidth', line_w); hold on;
plot(t, eq_dot_val(:, 2), 'Color', c_j2, 'LineWidth', line_w);
plot(t, eq_dot_val(:, 3), 'Color', c_j3, 'LineWidth', line_w);
grid on; set(gca, 'GridLineStyle', ':', 'GridAlpha', 0.6);
title('Errore di Velocit\`a $\dot{e}_q$', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Tempo [s]', 'FontSize', 11);
ylabel('$\dot{e}_q$ [rad/s]', 'Interpreter', 'latex', 'FontSize', 12);
xlim([t(1), t(end)]);
legend(leg_str, 'Location', 'best', 'FontSize', 10);


%% Figure 2. Sliding variable
figure('Name', 'Superficie di Sliding Sigma', ...
       'Color', 'w', 'Units', 'pixels');

plot(t, sigma_val(:, 1), 'Color', c_j1, 'LineWidth', line_w); hold on;
plot(t, sigma_val(:, 2), 'Color', c_j2, 'LineWidth', line_w);
plot(t, sigma_val(:, 3), 'Color', c_j3, 'LineWidth', line_w);
grid on; set(gca, 'GridLineStyle', ':', 'GridAlpha', 0.6);
title('Variabile di Sliding $s = \dot{e}_q + \Lambda e_q$', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Tempo [s]', 'FontSize', 11);
ylabel('$s$', 'Interpreter', 'latex', 'FontSize', 12);
xlim([t(1), t(end)]);
legend(leg_str, 'Location', 'best', 'FontSize', 10);


%% Figure 3. Control torques
figure('Name', 'Coppia di Controllo (Tau)', ...
       'Color', 'w', 'Units', 'pixels');

plot(t, tau_val(:, 1), 'Color', c_j1, 'LineWidth', line_w); hold on;
plot(t, tau_val(:, 2), 'Color', c_j2, 'LineWidth', line_w);
plot(t, tau_val(:, 3), 'Color', c_j3, 'LineWidth', line_w);
grid on; set(gca, 'GridLineStyle', ':', 'GridAlpha', 0.6);
title('Sforzo di Controllo $\tau$', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Tempo [s]', 'FontSize', 11);
ylabel('$\tau$ [Nm]', 'Interpreter', 'latex', 'FontSize', 12);
xlim([t(1), t(end)]);
legend(leg_str, 'Location', 'best', 'FontSize', 10);