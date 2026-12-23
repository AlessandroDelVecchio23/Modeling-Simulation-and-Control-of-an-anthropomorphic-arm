% Task 03c. Compare inverse- and transpose-Jacobian CLIK.
% Run task03a_run_inverse_jacobian_clik, then simulate task03b_transpose_jacobian_clik in the same workspace.

%% 1. Read inverse-Jacobian model outputs
t_e_inv = e_clik.Time;
e_val_inv = squeeze(e_clik.Data);
if size(e_val_inv, 1) == 3 && size(e_val_inv, 2) ~= 3
    e_val_inv = e_val_inv'; 
end
e_norm_inv = sqrt(sum(e_val_inv.^2, 2)); 

t_ym_inv = Ym_clik.Time;
ym_val_inv = squeeze(Ym_clik.Data);
if size(ym_val_inv, 1) == 3 && size(ym_val_inv, 2) ~= 3
    ym_val_inv = ym_val_inv'; 
end

%% 2. Read transpose-Jacobian model outputs
t_e_trans = e_transJ.Time;
e_val_trans = squeeze(e_transJ.Data);
if size(e_val_trans, 1) == 3 && size(e_val_trans, 2) ~= 3
    e_val_trans = e_val_trans'; 
end
e_norm_trans = sqrt(sum(e_val_trans.^2, 2)); 

t_ym_trans = Ym_transJ.Time;
ym_val_trans = squeeze(Ym_transJ.Data);
if size(ym_val_trans, 1) == 3 && size(ym_val_trans, 2) ~= 3
    ym_val_trans = ym_val_trans'; 
end

% Desired trajectory shared by both models
t_yd = Yd(:, 1);
yd_val = Yd(:, 2:4);


%% Figure 3. Transpose-Jacobian tracking error
figure('Name', '3. Errore - Jacobiano Trasposto', 'Color', 'w');
subplot(2,1,1);
plot(t_e_trans, e_val_trans, 'LineWidth', 1.5);
grid on;
% title('Cartesian error components (transpose Jacobian)');
xlabel('T [s]');
ylabel('Error [m]');
legend('e_x', 'e_y', 'e_z', 'Location', 'best');
axis tight;

subplot(2,1,2);
plot(t_e_trans, e_norm_trans, 'r-', 'LineWidth', 1.5);
grid on;
% title('Euclidean error norm (transpose Jacobian)');
xlabel('T [s]');
ylabel('||e|| [m]');
axis tight;


%% Figure 4. Transpose-Jacobian trajectories
figure('Name', '4. Traiettorie - Jacobiano Trasposto', 'Color', 'w');
subplot(3,1,1);
plot(t_yd, yd_val(:,1), '--','Color', 'g', 'LineWidth', 1.5); hold on;
plot(t_ym_trans, ym_val_trans(:,1), '-', 'Color', [0, 0.4470, 0.7410],'LineWidth', 1.2);
grid on;
% title('X coordinate (transpose Jacobian)');
ylabel('X [m]');
legend('Desired (Y_d)', 'Measured (Y_m)', 'Location', 'best');
xlim([0 11])

subplot(3,1,2);
plot(t_yd, yd_val(:,2), '--','Color', 'g', 'LineWidth', 1.5); hold on;
plot(t_ym_trans, ym_val_trans(:,2), '-', 'Color', [0, 0.4470, 0.7410], 'LineWidth', 1.2);
grid on;
% title('Y coordinate (transpose Jacobian)');
ylabel('Y [m]');
legend('Desired (Y_d)', 'Measured (Y_m)', 'Location', 'best');
xlim([0 11])

subplot(3,1,3);
plot(t_yd, yd_val(:,3), '--','Color', 'g', 'LineWidth', 1.5); hold on;
plot(t_ym_trans, ym_val_trans(:,3), '-', 'Color', [0, 0.4470, 0.7410], 'LineWidth', 1.2);
grid on;
% title('Z coordinate (transpose Jacobian)');
xlabel('Tempo [s]');
ylabel('Z [m]');
legend('Desired (Y_d)', 'Measured (Y_m)', 'Location', 'best');
xlim([0 11])


%% Figure 5. Compare the tracking error norms
figure('Name', '5. Comparazione Norme degli Errori', 'Color', 'w');
plot(t_e_inv, e_norm_inv, 'b-', 'LineWidth', 1.8); hold on;
plot(t_e_trans, e_norm_trans, 'r--', 'LineWidth', 1.8);
grid on;

% Label the time and error axes.
xlabel('T [s]', 'Interpreter', 'latex');
ylabel('$||e||$ [m]', 'Interpreter', 'latex');

% Use LaTeX notation for the two Jacobians.
legend('CLIK with Jacobian Inverse ($J^{-1}$)', ...
       'CLIK with Jacobian Transpose ($J^T$)', ...
       'Location', 'best', 'Interpreter', 'latex');

% Flatten both signals to obtain a common upper limit.
ylim([0, max([e_norm_inv(:); e_norm_trans(:)]) * 1.1]);
xlim([0 11]);