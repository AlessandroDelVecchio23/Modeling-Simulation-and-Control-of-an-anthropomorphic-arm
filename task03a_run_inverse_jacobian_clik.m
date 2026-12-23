%% Task 03a. Run inverse-Jacobian CLIK and plot tracking results
% This script runs trajectory_planning_02 and clik_invJ. Keep its workspace for step 03b.
run("trajectory_planning_02.m")

modelName = 'clik_invJ'; % Name of the .slx file, without extension

requiredInputs = {'t_global', 'p_global', 'v_global'};
for i = 1:numel(requiredInputs)
    assert(exist(requiredInputs{i}, 'var') == 1, ...
        'Manca la variabile richiesta "%s".', requiredInputs{i});
end

%% 1. Data preparation for Simulink
dt = 0.001;
T_ext = 3.0;

t_ext = t_global(end) + dt : dt : t_global(end) + T_ext;
N_ext = numel(t_ext);

p_ext = repmat(p_global(:, end), 1, N_ext);
v_ext = zeros(3, N_ext);

t_global_ext = [t_global, t_ext];
p_global_ext = [p_global, p_ext];
v_global_ext = [v_global, v_ext];

% Format [time, value_1, value_2, value_3] for the From Workspace blocks.
Yd     = [t_global_ext(:), p_global_ext.'];
Yd_dot = [t_global_ext(:), v_global_ext.'];

a2 = 0.5;
a3 = 0.5;
a = [a2; a3];

K = diag([5, 5, 5]);
q0 = [0.0; 0.5; -0.5];
%q0 = [-0.4636; 1.5930; -2.0042]; exact initial condition

%% 2. Model execution
% sim() is blocking: the next section starts only after the simulation ends.
assert(~strcmp(modelName, 'NOME_MODELLO'), ...
    'Imposta modelName con il nome del tuo file Simulink.');

load_system(modelName);

simIn = Simulink.SimulationInput(modelName);
simIn = simIn.setVariable('Yd', Yd);
simIn = simIn.setVariable('Yd_dot', Yd_dot);
simIn = simIn.setVariable('a', a);
simIn = simIn.setVariable('K', K);
simIn = simIn.setVariable('q0', q0);
simIn = simIn.setModelParameter('StopTime', num2str(t_global_ext(end), 17));

simOut = sim(simIn);

% Compatible with both "Single simulation output" and base-workspace variables.
e_clik = getSimulationVariable(simOut, 'e_clik');
Ym_clik = getSimulationVariable(simOut, 'Ym_clik');

%% 3. Result extraction
t_e = e_clik.Time;
e_val = squeeze(e_clik.Data);
if size(e_val, 1) == 3 && size(e_val, 2) ~= 3
    e_val = e_val.';
end
e_norm_val = sqrt(sum(e_val.^2, 2));

t_ym = Ym_clik.Time;
ym_val = squeeze(Ym_clik.Data);
if size(ym_val, 1) == 3 && size(ym_val, 2) ~= 3
    ym_val = ym_val.';
end

t_yd = Yd(:, 1);
yd_val = Yd(:, 2:4);

%% 4. Error plots
figure('Name', 'Analisi dell''Errore di Inseguimento', 'Color', 'w');

subplot(2,1,1);
plot(t_e, e_val, 'LineWidth', 1.5);
grid on;
% title('Cartesian Error Components', 'Interpreter', 'latex');
xlabel('$t\,[\mathrm{s}]$', 'Interpreter', 'latex');
ylabel('$e\,[\mathrm{m}]$', 'Interpreter', 'latex');
legend('$e_x$', '$e_y$', '$e_z$', 'Location', 'best', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');
xlim([0 3])

subplot(2,1,2);
plot(t_e, e_norm_val, 'r-', 'LineWidth', 1.5);
grid on;
% title('Euclidean Error Norm (Calculated in MATLAB)', 'Interpreter', 'latex');
xlabel('$t\,[\mathrm{s}]$', 'Interpreter', 'latex');
ylabel('$\|e\|\,[\mathrm{m}]$', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');
xlim([0 3])

%% 5. Desired and measured trajectory plots
figure('Name', 'Confronto Traiettoria Desiderata vs Misurata', 'Color', 'w');

labels = {'X', 'Y', 'Z'};
for i = 1:3
    subplot(3,1,i);
    plot(t_ym, ym_val(:,i), '-','Color', [0, 0.4470, 0.7410], 'LineWidth', 1.5);
    hold on;
    plot(t_yd, yd_val(:,i), '--','Color', 'g', 'LineWidth', 1.5);
    grid on;
    % title(['Coordinate Comparison: ', labels{i}], 'Interpreter', 'latex');
    ylabel(['$', labels{i}, '\,[\mathrm{m}]$'], 'Interpreter', 'latex');
    legend('$Y_d$ (desired)', '$Y_m$ (measured)', ...
        'Location', 'best', 'Interpreter', 'latex');
    set(gca, 'TickLabelInterpreter', 'latex');
    axis tight;
end
xlabel('$t\,[\mathrm{s}]$', 'Interpreter', 'latex');

%% Local function for retrieving a simulation result
function value = getSimulationVariable(simOut, variableName)
    try
        value = simOut.get(variableName);
    catch
        if evalin('base', sprintf('exist(''%s'', ''var'')', variableName))
            value = evalin('base', variableName);
        else
            error('Il modello non ha prodotto la variabile "%s".', variableName);
        end
    end
end