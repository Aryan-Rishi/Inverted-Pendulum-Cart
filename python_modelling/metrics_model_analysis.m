%% 1. Configuration(Change Plot Limits Here) 
u_constraint_val = 10; % Voltage / Force limit(V or N) 
du_constraint_val = 100;  % Rate limit (V/step or N/step) - Increased for consistency if needed

% Select which dataset to analyze:
% suffix = 'A_LQR';
% suffix = 'B_LQR';
% suffix = 'B_PID';
% suffix = 'B_MPC';
suffix = 'B_pole_placement';

% %
% 2. Load Data

use_out = 0; % Set to 0 to force loading from CSV

if use_out 
    if ~exist('out', 'var')
        error('No simulation data found! Run the Simulink model first.');
    end

    % Extract signals 
    t = out.data_time.Data;
    x = out.data_theta.Data;
    alpha = out.data_alpha.Data;
    u = out.data_u.Data;
    du = out.data_du.Data;
    % comp_time = out.comp_time.Data;

    % Save raw data to CSV 
    csvwrite(['data_' suffix '.csv'], [t, x, alpha, u, du]);
else 
    % Load data from CSV file 
    filename = ['data_' suffix '.csv'];
    if ~isfile(filename) 
        error(['File ' filename ' not found. Run python simulation first: python run_simulation_with_logging.py']);
    end 
    data = readmatrix(filename);

    % CSV Columns : t, x, theta_deg, u, du, comp_time 
    t = data(:, 1);
    x = data(:, 2); % Cart Position(m) 
    alpha = data(:, 3); % Pendulum Angle(deg) 
    u = data(:, 4); % Control Input 
    du = data(:, 5); % Control Input Rate

    if size(data, 2) >= 6 
        comp_time = data(:, 6); % Computation Time(s) 
    else 
        comp_time = [];
    end 
end 

% % 3. Calculate Key Metrics

% -- -A.Settling Time-- -
threshold_deg = 0.5;
is_settled = abs(alpha) < threshold_deg;
unsettled_indices = find(~is_settled);
if isempty(unsettled_indices)
    settling_time = 0;
else
    last_unsettled_idx = unsettled_indices(end);
    if last_unsettled_idx == length(t) 
        settling_time = NaN;
    else 
        settling_time = t(last_unsettled_idx);
    end 
end

% -- -B.Rise Time-- -
initial_alpha = abs(alpha(1));
if initial_alpha > 1 
    t_90 = t(find(abs(alpha) <= 0.9 * initial_alpha, 1));
    t_10 = t(find(abs(alpha) <= 0.1 * initial_alpha, 1));
    if isempty(t_90) || isempty(t_10) 
        rise_time = NaN;
    else 
        rise_time = t_10 - t_90;
    end 
else 
    rise_time = 0;
end

% -- -C.True Overshoot-- -
if alpha(1) > 0 
    max_excursion = min(alpha);
    overshoot_val = (max_excursion < 0) * abs(max_excursion);
else 
    max_excursion = max(alpha);
    overshoot_val = (max_excursion > 0) * max_excursion;
end

% -- -D.RMS Input-- -
rms_u = rms(u);

% -- -E.Max Voltage / Force-- - 
max_u = max(abs(u));

% -- -F.Constraint Activations-- - 
constraints_active_count = sum(abs(u) >= (u_constraint_val - 0.01));
percent_constrained = (constraints_active_count / length(t)) * 100;

% -- -G.Computational Cost(Zero - Filtering Method)-- -
if ~isempty(comp_time) 
    % Filter out steps where the controller was disabled (comp_time == 0) 
    % This automatically removes the t = 0 initialisation spike if start angle > 10 deg 
    valid_comp_time = comp_time(comp_time > 0);

    if isempty(valid_comp_time)
        avg_comp_time = 0;
        max_comp_time = 0;
        % warning('No active computation time recorded. Check your angle threshold.');
    else 
        avg_comp_time = mean(valid_comp_time);
        max_comp_time = max(valid_comp_time);
    end 
else 
    avg_comp_time = NaN;
    max_comp_time = NaN;
end

% %
% 4. Print Metrics Table 
fprintf('\n========================================\n');
fprintf('      EXPERIMENTAL RESULTS SUMMARY      \n');
fprintf('========================================\n');
fprintf('Settling Time (< %.1f deg):     %.4f s\n', threshold_deg, settling_time);
fprintf('Rise Time (10%% to 90%%):        %.4f s\n', rise_time);
fprintf('Overshoot:                      %.4f deg\n', overshoot_val);
fprintf('Max Input Used:                 %.4f\n', max_u);
fprintf('RMS Control Input:              %.4f\n', rms_u);
fprintf('Constraint Activations:         %.1f%% of time\n', percent_constrained);
fprintf('----------------------------------------\n');
fprintf('Avg Computation Time:           %.6f s\n', avg_comp_time);
fprintf('Max Computation Time:           %.6f s\n', max_comp_time);
if max_comp_time > 0.002 
    fprintf('STATUS: FAILED Real-Time Limit (>2ms)\n');
else
    fprintf('STATUS: PASSED Real-Time Limit\n');
end 
fprintf('========================================\n\n');

% % 5. Generate Individual Plots 
line_width = 1.5;
font_size = 12;

% Plot 1 : Cart Position(x) 
figure(1);
clf;
set(gcf, 'Name', 'Cart Position', 'Color', 'w');
plot(t, x, 'LineWidth', line_width, 'Color', [0 0.4470 0.7410]);
grid on;
xlabel('Time (s)');
ylabel('Position (m)');
title('Cart Position Response (x)');
set(gca, 'FontSize', font_size);

% Plot 2 : Pendulum Angle(alpha) 
figure(2);
clf;
set(gcf, 'Name', 'Alpha', 'Color', 'w');
plot(t, alpha, 'LineWidth', line_width, 'Color', [0.8500 0.3250 0.0980]);
yline(0.5, '--k');
yline(-0.5, '--k');
grid on;
xlabel('Time (s)');
ylabel('\alpha (deg)');
title('Pendulum Angle Response (\alpha)');
set(gca, 'FontSize', font_size);

% Plot 3 : Control Input 
figure(3);
clf;
set(gcf, 'Name', 'Input', 'Color', 'w');
plot(t, u, 'LineWidth', line_width, 'Color', [0.4660 0.6740 0.1880]);
yline(u_constraint_val, '--r');
yline(-u_constraint_val, '--r');
grid on;
xlabel('Time (s)');
ylabel('Input (N or V)');
title('Control Input Effort (u)');
set(gca, 'FontSize', font_size);
ylim([-1.2 * u_constraint_val, 1.2 * u_constraint_val]);

% Plot 4 : Input Rate 
figure(4);
clf;
set(gcf, 'Name', 'Rate', 'Color', 'w');
plot(t, du, 'LineWidth', line_width, 'Color', [0.4940 0.1840 0.5560]);
yline(du_constraint_val, '--r');
yline(-du_constraint_val, '--r');
grid on;
xlabel('Time (s)');
ylabel('\Deltau / step');
title('Input Rate of Change (\Deltau)');
set(gca, 'FontSize', font_size);
ylim([-1.2 * du_constraint_val, 1.2 * du_constraint_val]);

% Plot 5 : Computation Time 
if ~isempty(comp_time) 
    figure(5);
    clf;
    set(gcf, 'Name', 'CompTime', 'Color', 'w');
    plot(t, comp_time, 'Color', [0.2 0.2 0.2], 'LineWidth', 1);
    hold on;
    yline(0.002, '--r', 'Limit (2ms)', 'LineWidth', 2);
    grid on;
    xlabel('Time (s)');
    ylabel('Time (s)');
    title('Computational Cost');
    set(gca, 'FontSize', font_size);
    % Scale Y to show steady state clearly 
    ylim([0, max(0.0025, max(valid_comp_time) * 1.5)]);
    xlim([0, max(t)]);
end

% % 6. Save Plots Automatically 
plot_names = {'cart_position', 'alpha_response', 'control_input', 'delta_u', 'computation_cost'};
if ~exist('images', 'dir'), mkdir('images'); end

for i = 1:5
    if i == 5 && isempty(comp_time), continue; end 
    h = figure(i);
    filename_base = fullfile('images', [plot_names{i} '_' suffix]);
    saveas(h, [filename_base '.fig']);
    % exportgraphics requires 2020a or later,
    % using saveas usually safer if version unknown,
    % but sticking to original code structure if possible
    try 
        exportgraphics(h, [filename_base '.png'], 'Resolution', 300);
    catch 
        saveas(h, [filename_base '.png']);
    end 
    fprintf('Saved %s\n', plot_names{i});
end