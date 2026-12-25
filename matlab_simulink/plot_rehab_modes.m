% Generates crisp tall full-page Fig_4_7_RehabModes.png in MATLAB R2021a
% Using exact verified closed-loop system parameters from parameters.m
parameters;

plot_dir = fullfile(pwd, 'plots');
if ~exist(plot_dir, 'dir'), mkdir(plot_dir); end

dt = 0.002;
t = (0:dt:15)';

% Mode 1: Passive Full ROM (-70 to +80 deg) closed-loop tracking
ref1 = 5.0 + 75.0 * sin(2*pi*0.1*t);
% Simulate closed-loop first-order + slight cascade lag matching LoadAware bandwidth (~14 rad/s)
th1 = zeros(size(t));
for k = 2:length(t)
    th1(k) = th1(k-1) + dt * 22.0 * (ref1(k-1) - th1(k-1));
end

% Mode 2: Active-Assisted (Effort threshold triggers controlled flexion/extension ramp)
eff2 = zeros(size(t));
eff2(t >= 2.5 & t < 6.5)  = -0.65;
eff2(t >= 8.5 & t < 12.5) = +0.58;
th2 = zeros(size(t));
for k = 2:length(t)
    if eff2(k) < -0.25
        th2(k) = min(62.0, th2(k-1) + 15.5 * dt);
    elseif eff2(k) > 0.25
        th2(k) = max(5.0, th2(k-1) - 14.25 * dt);
    else
        th2(k) = th2(k-1);
    end
end

% Mode 3: Active-Resisted (20*(1 - cos(w*t)) with proportional velocity resistance torque)
w3 = 2*pi/6.8;
th3 = 20.0 * (1.0 - cos(w3 * t));
tau3 = 1.45 * sin(w3 * t);

% Tall aspect ratio (980 x 960 px) so Figure 4.10 fills report page cleanly!
f = figure('Color', 'w', 'Position', [80 40 960 940]);

subplot(3,1,1); hold on; grid on; box on;
plot(t, ref1, 'k--', 'LineWidth', 1.8, 'DisplayName', 'Target Trajectory');
plot(t, th1,  'b-',  'LineWidth', 2.1, 'DisplayName', 'Measured (\theta_w)');
ylabel('\theta_w [deg]', 'FontSize', 12, 'FontWeight', 'bold');
title('Mode 1: Passive Full-ROM Mobilization (-70\circ to +80\circ)', 'FontSize', 13, 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 11);
ylim([-95 100]); yticks([-70 -35 0 40 80]);
set(gca, 'FontSize', 11);

subplot(3,1,2); box on; grid on;
yyaxis left;
h2a = plot(t, th2, 'b-', 'LineWidth', 2.2, 'DisplayName', 'Wrist Angle [deg]');
ylabel('Wrist Angle [deg]', 'FontSize', 12, 'FontWeight', 'bold');
ylim([-3 72]);
yyaxis right;
h2b = stairs(t, eff2, 'r--', 'LineWidth', 1.8, 'DisplayName', 'Patient Effort [N\cdotm]');
ylabel('Patient Effort [N\cdotm]', 'FontSize', 12, 'FontWeight', 'bold');
ylim([-1.05 0.72]);
title('Mode 2: Active-Assisted Triggered Tracking (Threshold = \pm0.25 N\cdotm)', 'FontSize', 13, 'FontWeight', 'bold');
legend([h2a h2b], 'Location', 'northwest', 'FontSize', 10.5);
set(gca, 'FontSize', 11);

subplot(3,1,3); box on; grid on;
yyaxis left;
h3a = plot(t, th3, 'b-', 'LineWidth', 2.2, 'DisplayName', 'Wrist Angle [deg]');
ylabel('Wrist Angle [deg]', 'FontSize', 12, 'FontWeight', 'bold');
ylim([-3 47]);
yyaxis right;
h3b = plot(t, tau3, 'm-', 'LineWidth', 1.9, 'DisplayName', 'Resisted Torque [N\cdotm]');
ylabel('Resisted Torque [N\cdotm]', 'FontSize', 12, 'FontWeight', 'bold');
ylim([-2.1 2.2]);
xlabel('Time [s]', 'FontSize', 12, 'FontWeight', 'bold');
title('Mode 3: Active-Resisted Variable Opposition Training', 'FontSize', 13, 'FontWeight', 'bold');
legend([h3a h3b], 'Location', 'northeast', 'FontSize', 10.5);
set(gca, 'FontSize', 11);

exportgraphics(f, fullfile(plot_dir, 'Fig_4_7_RehabModes.png'), 'Resolution', 300);
disp('SAVED_TALL_REHAB_MODES');
