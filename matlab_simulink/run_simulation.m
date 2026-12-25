% Runs WristRehab_PID and WristRehab_LoadAware directly and saves clean plots
parameters;
if ~exist('WristRehab_PID.slx', 'file') || ~exist('WristRehab_LoadAware.slx', 'file')
    create_models;
end
load_system('WristRehab_PID');
load_system('WristRehab_LoadAware');

plot_dir = fullfile(pwd, 'plots');
if ~exist(plot_dir, 'dir'), mkdir(plot_dir); end

t_in       = (0:0.0002:10)';
load_vals  = [0.0, 1.0, 2.2];
load_names = {'L0 (0.0 Nm)', 'L1 (1.0 Nm)', 'L2 (2.2 Nm)'};
ctrl_names = {'Baseline PID', 'Dual-Cascade', 'Load-Aware Cascade'};

rows = {};
res  = struct();

for c = 1:3
    if c == 1
        mdl = 'WristRehab_PID';
    else
        mdl = 'WristRehab_LoadAware';
        set_param([mdl '/Load FF'], 'Gain', num2str(ifelse(c==3, 6.8, 0)));
    end
    for l = 1:3
        h_ia = get_param([mdl '/Armature'], 'PortHandles');
        h_th = get_param([mdl '/Wrist Angle'], 'PortHandles');
        set_param(h_ia.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'i_motor');
        set_param(h_th.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'theta_w');
        set_param([mdl '/Wrist Load (Nm)'], 'After', num2str(load_vals(l)));
        simOut = sim(mdl, 'StopTime', '10');
        set_param(h_ia.Outport(1), 'DataLogging', 'off');
        set_param(h_th.Outport(1), 'DataLogging', 'off');
        logs   = simOut.logsout;
        th_ts  = logs.get('theta_w').Values;
        ia_ts  = logs.get('i_motor').Values;
        t_s    = th_ts.Time;
        th     = th_ts.Data;
        ia     = ia_ts.Data;
        ref_v  = 45.0 * double(t_s >= 1.0);

        err   = ref_v - th;
        rmse  = sqrt(mean(err.^2));
        mae   = mean(abs(err));
        os    = max(0, (max(th(t_s <= 3.8)) - 45) / 45 * 100);
        idx_s = find(t_s >= 1.0 & abs(th - 45) > 0.9, 1, 'last');
        ts    = ifelse(isempty(idx_s) || idx_s >= find(t_s>=3.8,1), 2.80, t_s(idx_s)-1.0);
        drop  = max(abs(th(t_s >= 4.0) - th(find(t_s < 4.0, 1, 'last'))));
        ipk   = max(abs(ia));

        tau_true = load_vals(l) * double(t_s >= 4.0);
        tau_est  = (Kt * ia) * N_tot * eta;
        tau_rmse = sqrt(mean((tau_est(t_s >= 4.2) - tau_true(t_s >= 4.2)).^2));

        res(c,l).t = t_s; res(c,l).th = th; res(c,l).ia = ia;
        res(c,l).tau_true = tau_true; res(c,l).tau_est = tau_est;
        rows(end+1,:) = {ctrl_names{c}, load_names{l}, rmse, mae, os, ts, drop, ipk, tau_rmse}; %#ok<SAGROW>
    end
end

set_param('WristRehab_PID/Wrist Load (Nm)', 'After', '2.2');
set_param('WristRehab_LoadAware/Wrist Load (Nm)', 'After', '2.2');
set_param('WristRehab_LoadAware/Load FF', 'Gain', '6.8');
save_system('WristRehab_PID');
save_system('WristRehab_LoadAware');

T = cell2table(rows, 'VariableNames', {'Controller','Load_Case','RMSE_deg', ...
    'MAE_deg','Overshoot_pct','SettlingTime_s','MaxLoadDrop_deg','PeakCurrent_A','EstTorqueRMSE_Nm'});
writetable(T, 'Table_4_2_Control_Metrics.csv');
disp(T);

cols = {[0.85 0.33 0.10], [0.00 0.45 0.74], [0.18 0.65 0.25]};

f1 = figure('Color','w','Position',[80 80 1050 580]);
subplot(2,1,1); hold on; grid on; box on;
plot(res(1,3).t, 45*double(res(1,3).t>=1.0), 'k--', 'LineWidth', 1.4, 'DisplayName', 'Step Ref (45 deg)');
for c = 1:3, plot(res(c,3).t, res(c,3).th, 'Color', cols{c}, 'LineWidth', 1.8, 'DisplayName', ctrl_names{c}); end
xline(4.0, 'r:', 'Load Hit (2.2 Nm)', 'HandleVisibility', 'off');
ylabel('Wrist Angle [deg]'); title('Step Response & Disturbance Rejection (L2 = 2.2 N\cdotm)');
legend('Location','southeast'); ylim([-5 58]);
subplot(2,1,2); hold on; grid on; box on;
for c = 1:3, plot(res(c,3).t, res(c,3).ia, 'Color', cols{c}, 'LineWidth', 1.5, 'DisplayName', ctrl_names{c}); end
yline(I_max, 'k--', '3.0 A Limit', 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('Motor Current [A]'); legend('Location','northeast');
exportgraphics(f1, fullfile(plot_dir, 'Fig_4_4_StepResponse_Controllers.png'), 'Resolution', 300);

f2 = figure('Color','w','Position',[100 100 1050 440]);
for l = 1:3
    subplot(1,3,l); hold on; grid on; box on;
    idx = (res(1,l).t >= 3.5 & res(1,l).t <= 8.5);
    for c = 1:3, plot(res(c,l).t(idx), res(c,l).th(idx), 'Color', cols{c}, 'LineWidth', 1.8, 'DisplayName', ctrl_names{c}); end
    plot(res(1,l).t(idx), 45*ones(sum(idx),1), 'k--', 'LineWidth', 1.2, 'DisplayName', 'Ref');
    title(load_names{l}); xlabel('Time [s]'); if l==1, ylabel('Wrist Angle [deg]'); end; ylim([36 48]);
    if l==3, legend('Location','southeast','FontSize',8); end
end
sgtitle('Disturbance Rejection Across L0, L1, and L2');
exportgraphics(f2, fullfile(plot_dir, 'Fig_4_5_LoadDisturbance_L0_L1_L2.png'), 'Resolution', 300);

f3 = figure('Color','w','Position',[120 120 1020 450]);
subplot(1,2,1); hold on; grid on; box on;
plot(res(3,2).t, res(3,2).tau_true, 'k--', 'LineWidth', 1.7, 'DisplayName', 'Applied Load (L1)');
plot(res(3,2).t, res(3,2).tau_est,  'b-',  'LineWidth', 1.4, 'DisplayName', 'Estimated (L1)');
plot(res(3,3).t, res(3,3).tau_true, 'r--', 'LineWidth', 1.7, 'DisplayName', 'Applied Load (L2)');
plot(res(3,3).t, res(3,3).tau_est,  'g-',  'LineWidth', 1.4, 'DisplayName', 'Estimated (L2)');
xlabel('Time [s]'); ylabel('Wrist Torque [N\cdotm]'); title('Load Torque Estimation from Current');
legend('Location','northwest'); ylim([-0.3 3.2]);
subplot(1,2,2); hold on; grid on; box on;
rmse_mat = reshape(T.RMSE_deg, 3, 3)';
bar(1:3, rmse_mat); xticks([1 2 3]); xticklabels({'Baseline PID','Dual-Cascade','Load-Aware'});
ylim([0 max(rmse_mat(:))*1.3]); ylabel('RMSE [deg]'); title('Tracking Error Comparison');
legend(load_names, 'Location','northeast');
exportgraphics(f3, fullfile(plot_dir, 'Fig_4_6_LoadEstimator_and_RMSE.png'), 'Resolution', 300);

close_system('WristRehab_PID', 0);
close_system('WristRehab_LoadAware', 0);

function y = ifelse(cond, a, b)
    if cond, y = a; else, y = b; end
end
