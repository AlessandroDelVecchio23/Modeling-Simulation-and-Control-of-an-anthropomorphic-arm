% Task 07c. Compare robust control with and without the boundary layer.
% With step 05a, rho0 and the generated dynamics ready, simulate both task07 models in the same workspace.

%% 1. Read the simulation results from the workspace
% The To Workspace blocks must provide timeseries signals.

% Common time axis for simulations of equal duration
t = tau.Time;

% Signals from the controller with chattering
tau_val = squeeze(tau.Data); 
if size(tau_val, 1) == 3 && size(tau_val, 2) ~= 3, tau_val = tau_val'; end

qm_val = squeeze(qm.Data);   
if size(qm_val, 1) == 3 && size(qm_val, 2) ~= 3, qm_val = qm_val'; end

% Desired joint position
qd_val = squeeze(qd.Data);   
if size(qd_val, 1) == 3 && size(qd_val, 2) ~= 3, qd_val = qd_val'; end

% Signals from the boundary-layer controller
tau_no_val = squeeze(tau_nochat.Data); 
if size(tau_no_val, 1) == 3 && size(tau_no_val, 2) ~= 3, tau_no_val = tau_no_val'; end

qm_no_val = squeeze(qm_nochat.Data);   
if size(qm_no_val, 1) == 3 && size(qm_no_val, 2) ~= 3, qm_no_val = qm_no_val'; end

qd_no_val = squeeze(qd_nochat.Data);   
if size(qd_no_val, 1) == 3 && size(qd_no_val, 2) ~= 3, qd_no_val = qd_no_val'; end

%% 2. Plot colours and settings
% Joint torque colours
c_j1 = [0.00, 0.45, 0.74];       % Blue
c_j2 = [0.85, 0.33, 0.10];       % Orange
c_j3 = [0.93, 0.69, 0.13];       % Ochre

% Contrasting colours for the tracking plots
c_ref = 'y';                     % Yellow for the desired trajectory
c_act = [0.85, 0.15, 0.15];      % Red for the measured trajectory
line_w = 2;

%% Figure 1. Compare control torques
figure('Name', 'Sforzo di Controllo: Chattering vs Boundary Layer', ...
       'Color', 'w', 'Units', 'pixels');

% Control torques with chattering
subplot(2, 1, 1);
plot(t, tau_val(:, 1), 'Color', c_j1, 'LineWidth', 1); hold on;
plot(t, tau_val(:, 2), 'Color', c_j2, 'LineWidth', 1);
plot(t, tau_val(:, 3), 'Color', c_j3, 'LineWidth', 1);
grid on; set(gca, 'GridLineStyle', ':', 'GridAlpha', 0.6);
title('Sforzo di Controllo (Con Chattering)', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Tempo [s]', 'FontSize', 11);
ylabel('$\tau$ [Nm]', 'Interpreter', 'latex', 'FontSize', 12);
xlim([t(1), t(end)]);
legend({'Giunto 1', 'Giunto 2', 'Giunto 3'}, 'Location', 'best');

% Control torques with the boundary layer
subplot(2, 1, 2);
plot(t, tau_no_val(:, 1), 'Color', c_j1, 'LineWidth', line_w); hold on;
plot(t, tau_no_val(:, 2), 'Color', c_j2, 'LineWidth', line_w);
plot(t, tau_no_val(:, 3), 'Color', c_j3, 'LineWidth', line_w);
grid on; set(gca, 'GridLineStyle', ':', 'GridAlpha', 0.6);
title('Sforzo di Controllo (Senza Chattering)', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Tempo [s]', 'FontSize', 11);
ylabel('$\tau$ [Nm]', 'Interpreter', 'latex', 'FontSize', 12);
xlim([t(1), t(end)]);
legend({'Giunto 1', 'Giunto 2', 'Giunto 3'}, 'Location', 'best');

%% Figure 2. Tracking by joint
figure('Name', 'Tracciamento Traiettoria (qd vs qm)', ...
       'Color', 'w', 'Units', 'pixels');

for i = 1:3
    % Left column: tracking with chattering
    subplot(3, 2, 2*i - 1);
    plot(t, qm_val(:, i), 'Color', c_act, 'LineWidth', line_w);hold on;
    plot(t, qd_val(:, i), '--', 'Color', c_ref, 'LineWidth', line_w);
    grid on; set(gca, 'GridLineStyle', ':', 'GridAlpha', 0.6);
    ylabel(['$q_', num2str(i), '$ [rad]'], 'Interpreter', 'latex', 'FontSize', 12);
    xlim([t(1), t(end)]);
    if i == 1
        title('Tracciamento CON Chattering', 'FontSize', 12);
        legend({'$q_d$', '$q_m$'}, 'Interpreter', 'latex', 'Location', 'best');
    end
    if i == 3, xlabel('Tempo [s]', 'FontSize', 11); end
    
    % Right column: tracking with the boundary layer
    subplot(3, 2, 2*i);
    plot(t, qm_no_val(:, i), 'Color', c_act, 'LineWidth', line_w);hold on;
    plot(t, qd_no_val(:, i), '--', 'Color', c_ref, 'LineWidth', line_w);
    grid on; set(gca, 'GridLineStyle', ':', 'GridAlpha', 0.6);
    xlim([t(1), t(end)]);
    if i == 1
        title('Tracciamento SENZA Chattering', 'FontSize', 12);
        legend({'$q_d$', '$q_m$'}, 'Interpreter', 'latex', 'Location', 'best');
    end
    if i == 3, xlabel('Tempo [s]', 'FontSize', 11); end
end