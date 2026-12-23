% Task 04c. Plot the reduced-task CLIK results.
% Run after simulating task04b_pseudoinverse_clik with the step 04a inputs.

%% 1. Read the simulation results from the workspace
% Desired position from Yd
t_yd = Yd(:, 1);
yd_val = Yd(:, 2:3); % Columns 2 and 3 contain the desired X and Y positions.

% Measured position with manipulability optimization
t_ym = Ym_pinv.Time;
ym_val = squeeze(Ym_pinv.Data);
if size(ym_val, 1) == 2 && size(ym_val, 2) ~= 2
    ym_val = ym_val'; 
end

% X and Y tracking errors
t_e = e_pinv.Time;
e_val = squeeze(e_pinv.Data);
if size(e_val, 1) == 2 && size(e_val, 2) ~= 2
    e_val = e_val'; 
end

% Manipulability indices with the null-space velocity disabled and enabled
t_w0 = w_q_0.Time;
w0_val = squeeze(w_q_0.Data);

t_wN = w_q_vN.Time;
wN_val = squeeze(w_q_vN.Data);


%% Figure 1. Desired and measured X and Y positions
figure('Name', '1. Confronto Posizioni Task Spazio (X e Y)', 'Color', 'w', 'Position', [100, 100, 1000, 450]);

subplot(1, 2, 1);
plot(t_yd, yd_val(:, 1), 'b--', 'LineWidth', 1.8); hold on;
plot(t_ym, ym_val(:, 1), 'r-', 'LineWidth', 1.2);
grid on;
title('Coordinata X');
xlabel('Tempo [s]');
ylabel('X [m]');
legend('Desiderata (X_d)', 'Effettiva (X_m)', 'Location', 'best');

subplot(1, 2, 2);
plot(t_yd, yd_val(:, 2), 'b--', 'LineWidth', 1.8); hold on;
plot(t_ym, ym_val(:, 2), 'r-', 'LineWidth', 1.2);
grid on;
title('Coordinata Y');
xlabel('Tempo [s]');
ylabel('Y [m]');
legend('Desiderata (Y_d)', 'Effettiva (Y_m)', 'Location', 'best');


%% Figure 2. X and Y tracking errors
figure('Name', '2. Errore di Inseguimento nel Task Space', 'Color', 'w');
plot(t_e, e_val, 'LineWidth', 1.5);
grid on;
title('Componenti dell''Errore Cartesiano (X e Y)');
xlabel('Tempo [s]');
ylabel('Errore [m]');
legend('Errore X (e_x)', 'Errore Y (e_y)', 'Location', 'best');
ylim([-2e-3, 2e-3]); % Show errors within two millimetres of zero.


%% Figure 3. Compare manipulability with and without null-space motion
figure('Name', '3. Comparazione Indice di Manipolabilità di Yoshikawa', 'Color', 'w');
plot(t_w0, w0_val, 'b--', 'LineWidth', 1.8); hold on;
plot(t_wN, wN_val, 'r-', 'LineWidth', 1.8);
grid on;
title('Confronto Indice di Manipolabilità w(q)');
xlabel('Tempo [s]');
ylabel('Indice w(q)');
legend('Senza Ottimizzazione (v_N = 0)', 'Con Ottimizzazione Spazio Nullo (v_N \neq 0)', 'Location', 'best');
ylim([0, max([w0_val; wN_val]) * 1.1]);