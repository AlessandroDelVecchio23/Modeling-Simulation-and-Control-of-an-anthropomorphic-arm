% Task 08c. Plot the task-space inverse dynamics control results.
% Run after simulating task08b_task_space_inverse_dynamics with the step 08a gains.

%% 1. Read the simulation results from the workspace
% The To Workspace blocks must provide timeseries signals.

% Simulation time
t = tau_tsc.Time;

% Control torques
tau_val = squeeze(tau_tsc.Data); 
if size(tau_val, 1) == 3 && size(tau_val, 2) ~= 3, tau_val = tau_val'; end

% Cartesian position error
eq_val = squeeze(eq_tsc.Data);   
if size(eq_val, 1) == 3 && size(eq_val, 2) ~= 3, eq_val = eq_val'; end


%% 2. Plot colours and settings
c_1 = [0.00, 0.45, 0.74]; % Blue for joint 1 or the X axis
c_2 = [0.85, 0.33, 0.10]; % Orange for joint 2 or the Y axis
c_3 = [0.93, 0.69, 0.13]; % Ochre for joint 3 or the Z axis
line_w = 1.5;


%% Figure 1. Control torques over time
figure('Name', 'Sforzo di Controllo (Task Space)', ...
       'Color', 'w', 'Units', 'pixels', 'Position', [100, 100, 800, 400]);

plot(t, tau_val(:, 1), 'Color', c_1, 'LineWidth', line_w); hold on;
plot(t, tau_val(:, 2), 'Color', c_2, 'LineWidth', line_w);
plot(t, tau_val(:, 3), 'Color', c_3, 'LineWidth', line_w);

grid on; set(gca, 'GridLineStyle', ':', 'GridAlpha', 0.6);
title('Sforzo di Controllo $\tau$', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Tempo [s]', 'FontSize', 12);
ylabel('$\tau$ [Nm]', 'Interpreter', 'latex', 'FontSize', 12);
xlim([t(1), t(end)]);
legend({'Giunto 1', 'Giunto 2', 'Giunto 3'}, 'Location', 'best', 'FontSize', 11);


%% Figure 2. Cartesian position error over time
figure('Name', 'Errore nello Spazio Operativo', ...
       'Color', 'w', 'Units', 'pixels', 'Position', [150, 150, 800, 400]);

plot(t, eq_val(:, 1), 'Color', c_1, 'LineWidth', line_w); hold on;
plot(t, eq_val(:, 2), 'Color', c_2, 'LineWidth', line_w);
plot(t, eq_val(:, 3), 'Color', c_3, 'LineWidth', line_w);

grid on; set(gca, 'GridLineStyle', ':', 'GridAlpha', 0.6);
title('Errore nello Spazio Operativo $e_x = x_d - x$', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Tempo [s]', 'FontSize', 12);
ylabel('Errore [m]', 'FontSize', 12);
xlim([t(1), t(end)]);
legend({'Asse x', 'Asse y', 'Asse z'}, 'Location', 'best', 'FontSize', 11);