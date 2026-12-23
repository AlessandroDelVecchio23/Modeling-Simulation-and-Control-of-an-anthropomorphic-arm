% Task 05c. Plot second-order CLIK tracking results.
% This plot requires ym_2oc, ymdot_2oc, ey_2oc and eydot_2oc as workspace timeseries.

%% 1. Read the simulation results from the workspace
t_yd = Yd(:, 1);
yd_val = Yd(:, 2:4);

t_yddot = Yd_dot(:, 1);
yddot_val = Yd_dot(:, 2:4);

t_ym = ym_2oc.Time;
ym_val = squeeze(ym_2oc.Data);
if size(ym_val, 1) == 3 && size(ym_val, 2) ~= 3
    ym_val = ym_val';
end

t_ymdot = ymdot_2oc.Time;
ymdot_val = squeeze(ymdot_2oc.Data);
if size(ymdot_val, 1) == 3 && size(ymdot_val, 2) ~= 3
    ymdot_val = ymdot_val';
end

t_ey = ey_2oc.Time;
ey_val = squeeze(ey_2oc.Data);
if size(ey_val, 1) == 3 && size(ey_val, 2) ~= 3
    ey_val = ey_val';
end
ey_norm = sqrt(sum(ey_val.^2, 2));

t_eydot = eydot_2oc.Time;
eydot_val = squeeze(eydot_2oc.Data);
if size(eydot_val, 1) == 3 && size(eydot_val, 2) ~= 3
    eydot_val = eydot_val';
end
eydot_norm = sqrt(sum(eydot_val.^2, 2));

%% 2. Plot colours
c_des = [0.10, 0.10, 0.10];
c_pos = [0.00, 0.45, 0.74];
c_vel = [0.85, 0.33, 0.10];


%% Figure 1. Cartesian tracking error norms
figure('Name', 'Norme Errori Cartesiani (2° Ordine)', ...
       'Color', 'w', 'Units', 'pixels');

% Position error norm
ax1 = subplot(2, 1, 1);
plot(t_ey, ey_norm, 'Color', c_pos, 'LineWidth', 1.8);
grid(ax1, 'on'); set(ax1, 'GridLineStyle', ':', 'GridAlpha', 0.6, 'FontSize', 10);
title(ax1, 'Norma Euclidea Errore di Posizione $\|e_y\|$', 'Interpreter', 'latex', 'FontSize', 12);
ylabel(ax1, '$\|e_y\|\;[\mathrm{m}]$', 'Interpreter', 'latex', 'FontSize', 11);
xlim(ax1, [t_ey(1), t_ey(end)]);
ylim(ax1, [0, max(ey_norm) * 1.15]);

% Velocity error norm
ax2 = subplot(2, 1, 2);
plot(t_eydot, eydot_norm, 'Color', c_vel, 'LineWidth', 1.8);
grid(ax2, 'on'); set(ax2, 'GridLineStyle', ':', 'GridAlpha', 0.6, 'FontSize', 10);
title(ax2, 'Norma Euclidea Errore di Velocit\`a $\|\dot{e}_y\|$', 'Interpreter', 'latex', 'FontSize', 12);
xlabel(ax2, 'Tempo [s]', 'FontSize', 11);
ylabel(ax2, '$\|\dot{e}_y\|\;[\mathrm{m/s}]$', 'Interpreter', 'latex', 'FontSize', 11);
xlim(ax2, [t_eydot(1), t_eydot(end)]);
ylim(ax2, [0, max(eydot_norm) * 1.15]);


%% Figure 2. Position and velocity by Cartesian axis
figure('Name', 'Confronto Assi Cartesiani (2° Ordine)', ...
       'Color', 'w', 'Units', 'pixels');

labels_pos = {'$X\;[\mathrm{m}]$', '$Y\;[\mathrm{m}]$', '$Z\;[\mathrm{m}]$'};
labels_vel = {'$\dot{X}\;[\mathrm{m/s}]$', '$\dot{Y}\;[\mathrm{m/s}]$', '$\dot{Z}\;[\mathrm{m/s}]$'};
axes_names = {'Asse X', 'Asse Y', 'Asse Z'};

for k = 1:3
    % Left column: position
    ax_p = subplot(3, 2, 2*k - 1);
    plot(t_yd, yd_val(:, k), '--', 'Color', c_des, 'LineWidth', 2.0); hold(ax_p, 'on');
    plot(t_ym, ym_val(:, k), '-',  'Color', c_pos, 'LineWidth', 1.4);
    grid(ax_p, 'on'); set(ax_p, 'GridLineStyle', ':', 'GridAlpha', 0.6, 'FontSize', 10);
    title(ax_p, sprintf('Posizione - %s', axes_names{k}), 'Interpreter', 'none', 'FontSize', 11, 'FontWeight', 'bold');
    ylabel(ax_p, labels_pos{k}, 'Interpreter', 'latex', 'FontSize', 11);
    xlim(ax_p, [t_yd(1), t_yd(end)]);
    legend(ax_p, {'$Y_d$', '$y_m$'}, 'Interpreter', 'latex', 'Location', 'best', 'Box', 'on', 'FontSize', 10);
    if k == 3
        xlabel(ax_p, 'Tempo [s]', 'FontSize', 10);
    end

    % Right column: velocity
    ax_v = subplot(3, 2, 2*k);
    plot(t_yddot, yddot_val(:, k), '--', 'Color', c_des, 'LineWidth', 2.0); hold(ax_v, 'on');
    plot(t_ymdot, ymdot_val(:, k), '-',  'Color', c_vel, 'LineWidth', 1.4);
    grid(ax_v, 'on'); set(ax_v, 'GridLineStyle', ':', 'GridAlpha', 0.6, 'FontSize', 10);
    title(ax_v, sprintf('Velocita - %s', axes_names{k}), 'Interpreter', 'none', 'FontSize', 11, 'FontWeight', 'bold');
    ylabel(ax_v, labels_vel{k}, 'Interpreter', 'latex', 'FontSize', 11);
    xlim(ax_v, [t_yddot(1), t_yddot(end)]);
    legend(ax_v, {'$\dot{Y}_d$', '$\dot{y}_m$'}, 'Interpreter', 'latex', 'Location', 'best', 'Box', 'on', 'FontSize', 10);
    if k == 3
        xlabel(ax_v, 'Tempo [s]', 'FontSize', 10);
    end
end