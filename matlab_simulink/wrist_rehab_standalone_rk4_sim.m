%% ========================================================================
%  Multi-Mode, Load-Aware 1-DOF Wrist Rehabilitation Robot Simulation
%  Implements State-Space Plant (Sec. 3.3.5), 3 Controllers (Sec. 3.3.6),
%  and Load Test Matrix L0/L1/L2 (Table 3.8 & Table 4.2)
%  Requires: Base MATLAB only (no Simulink or extra toolboxes needed)
% =========================================================================
clear; clc; close all;
rng(42);  % Reproducible noise if enable_noise = true

%% 1. SYSTEM & MODEL PARAMETERS (Table 3.6 & Table 4.1)
p.ig  = 70;                  % Candidate Pololu 37D gearbox ratio
p.ib  = 100 / 34;            % HTD 3M belt ratio (100T / 34T = 2.9412)
p.N   = p.ig * p.ib;         % Total nominal ratio (~205.8824)
p.eta = 1.0;                 % Transmission efficiency (1.0 = ideal per Sec 3.3.5.3; try 0.70 for losses)

% --- Motor Parameters (PLACEHOLDERS: replace with Pololu #4694 / ID data) ---
p.V_max = 24.0;              % Rated supply voltage [V]
p.R     = 8.0;               % Armature resistance [Ohm]
p.L     = 0.005;             % Armature inductance [H]
p.Kt    = 0.022;             % Torque constant [N*m/A]
p.Ke    = 0.022;             % Back-EMF constant [V*s/rad]
p.Jm    = 1.5e-5;            % Rotor inertia [kg*m^2]
p.Jw    = 0.005;             % Hand platform + fixture inertia [kg*m^2]
p.Jeq   = p.Jm + p.Jw / (p.N^2);  % Equivalent inertia at motor shaft [kg*m^2]
p.Beq   = 5.0e-6;            % Equivalent viscous damping [N*m*s/rad]

% --- Mechanical ROM Stops (Sec. 3.3.2.4) ---
p.theta_min_deg = -70;       % Extension limit [deg]
p.theta_max_deg =  80;       % Flexion limit [deg]

% --- Simulation & Sampling Timing ---
p.dt    = 0.0002;            % Physics RK4 integration step [s] (5 kHz)
p.Ts    = 0.002;             % STM32 discrete control period [s] (500 Hz)
p.T_end = 5.0;               % Total simulation duration [s]

% --- Optional Sensor Noise (set true to test ACS712 + encoder noise) ---
p.enable_noise = false;
p.noise_i_std  = 0.04;       % ACS712 current noise std [A]
p.noise_w_std  = 0.40;       % Motor-side speed noise std [rad/s]

% Quick sanity check vs Table 4.1 (~47.6 rpm no-load wrist speed)
w_nl_rpm = (p.Kt * p.V_max / (p.R * p.Beq + p.Kt * p.Ke)) / p.N * 60 / (2*pi);
fprintf('Total Ratio N = %.2f | Model No-Load Wrist Speed = %.2f rpm\n', p.N, w_nl_rpm);

%% 2. CONTROLLER PARAMETERS (Sec. 3.3.6)
% Motor mechanical time constant (used for systematic inner PI tuning)
tau_m = p.R * p.Jeq / (p.R * p.Beq + p.Kt * p.Ke);

% (A) Conventional PID Position Control (Sec. 3.3.6.1)
ctrl.Kp_pid = 70.0;          % [V/rad]
ctrl.Ki_pid = 90.0;          % [V/(rad*s)]
ctrl.Kd_pid = 6.0;           % [V*s/rad]
ctrl.tau_f  = 0.02;          % Filtered derivative time constant [s]

% (B) Dual-Cascade PI-PI Control (Sec. 3.3.6.2)
ctrl.Kp_pos  = 6.0;          % Outer position P gain [1/s]
ctrl.Ki_pos  = 1.0;          % Outer position I gain [1/s^2]
ctrl.w_w_lim = 3.5;          % Max wrist angular speed reference [rad/s] (~200 deg/s)
ctrl.Kp_vel  = 25.0;         % Inner speed P gain [V*s/rad]
ctrl.Ki_vel  = ctrl.Kp_vel / tau_m;  % Inner speed I gain (pole-zero cancellation)

% (C) Load-Aware Cascade Control (Sec. 3.3.5.3 & Sec. 3.3.6.3)
ctrl.tau_est    = 0.03;      % Matched Q-filter time constant [s]
ctrl.gamma_ff   = 0.85;      % Partial feedforward factor (0 < gamma < 1 for stability)
ctrl.u_comp_max = 12.0;      % Safety bound on compensation voltage [V]

%% 3. STEP TEST MATRIX: L0, L1, L2 (Table 3.8 & Table 4.2)
t_step      = 0.2;           % Step command time [s]
theta_step  = 45.0;          % Target wrist flexion angle [deg]
t_load      = 2.5;           % External load application time [s]
load_levels = [0.0, 1.0, 2.0];   % Wrist torque [N*m] (~0, 0.5 kg, 1.0 kg @ 0.2 m arm)
load_labels = {'L0 (0.0 Nm)', 'L1 (1.0 Nm)', 'L2 (2.0 Nm)'};
ctrl_types  = {'PID', 'Cascade', 'LoadAware'};
ctrl_labels = {'Conventional PID', 'Dual-Cascade PI-PI', 'Load-Aware Cascade'};

nL = numel(load_levels);
nC = numel(ctrl_types);
res = cell(nL, nC);

MAE_mat  = zeros(nL, nC);
RMSE_mat = zeros(nL, nC);
OS_mat   = zeros(nL, nC);
Ts_mat   = zeros(nL, nC);
Dip_mat  = zeros(nL, nC);
Est_RMSE = zeros(nL, nC);

ref_step_fcn = @(t) theta_step * (t >= t_step);

fprintf('\n===========================================================================================\n');
fprintf('  STEP TEST SUMMARY  |  Ref: 0 -> %.0f deg @ t=%.1fs  |  Load applied @ t=%.1fs\n', ...
        theta_step, t_step, t_load);
fprintf('===========================================================================================\n');
fprintf('%-12s | %-18s | %8s | %9s | %6s | %6s | %8s | %9s\n', ...
        'Load Case', 'Controller', 'MAE[deg]', 'RMSE[deg]', 'OS[%]', 'Ts[s]', 'Dip[deg]', 'EstRMSE');
fprintf('-------------------------------------------------------------------------------------------\n');

for iL = 1:nL
    tau_L_val = load_levels(iL);
    load_fcn  = @(t) tau_L_val * (t >= t_load);
    for iC = 1:nC
        out = simulate_system(p, ctrl, ctrl_types{iC}, ref_step_fcn, load_fcn);
        m   = compute_metrics(out, t_step, t_load, theta_step);
        res{iL, iC} = out;

        MAE_mat(iL, iC)  = m.MAE;
        RMSE_mat(iL, iC) = m.RMSE;
        OS_mat(iL, iC)   = m.OS_pct;
        Ts_mat(iL, iC)   = m.Ts_settle;
        Dip_mat(iL, iC)  = m.DistDip;
        Est_RMSE(iL, iC) = m.EstRMSE;

        if strcmp(ctrl_types{iC}, 'LoadAware')
            est_str = sprintf('%.3f Nm', m.EstRMSE);
        else
            est_str = '   N/A   ';
        end
        fprintf('%-12s | %-18s | %8.3f | %9.3f | %6.2f | %6.3f | %8.3f | %s\n', ...
                load_labels{iL}, ctrl_labels{iC}, m.MAE, m.RMSE, m.OS_pct, m.Ts_settle, m.DistDip, est_str);
    end
    fprintf('-------------------------------------------------------------------------------------------\n');
end

%% 4. PASSIVE MODE SINUSOIDAL TRACKING TEST (Under L2 = 2.0 N*m)
p_sin = p;
p_sin.T_end = 8.0;
ref_sin_fcn  = @(t) 5.0 + 45.0 * sin(2*pi*0.25*t);   % Range: -40 to +50 deg (safe inside -70/+80)
load_sin_fcn = @(t) 2.0 * (t >= 1.0);                % Constant 2.0 N*m load after 1.0 s

sin_res = cell(1, nC);
fprintf('\nSINUSOIDAL TRACKING SUMMARY (Passive Mode, -40 to +50 deg, L2 = 2.0 Nm @ t=1.0s):\n');
for iC = 1:nC
    sin_res{iC} = simulate_system(p_sin, ctrl, ctrl_types{iC}, ref_sin_fcn, load_sin_fcn);
    e_sin = sin_res{iC}.theta_ref_deg - sin_res{iC}.theta_deg;
    fprintf('  %-18s -> MAE = %.3f deg | RMSE = %.3f deg\n', ...
            ctrl_labels{iC}, mean(abs(e_sin)), sqrt(mean(e_sin.^2)));
end

%% 5. PUBLICATION-READY PLOTS FOR CHAPTER 4
colors = {'#D95319', '#0072BD', '#2E8B57'};

% --- Figure 1: Step Response, Current & Voltage under L2 (2.0 N*m) ---
figure('Name', 'Fig 1 - Step Response L2', 'Color', 'w', 'Position', [80 60 900 720]);
subplot(3,1,1);
plot(res{3,1}.t, res{3,1}.theta_ref_deg, 'k--', 'LineWidth', 1.4, 'DisplayName', 'Reference (\theta_{ref})'); hold on;
for iC = 1:nC
    plot(res{3,iC}.t, res{3,iC}.theta_deg, 'Color', colors{iC}, 'LineWidth', 1.6, 'DisplayName', ctrl_labels{iC});
end
xline(t_load, ':k', 'Load L2 Applied (2.0 N\cdotm)', 'LabelVerticalAlignment', 'bottom');
grid on; ylabel('Wrist Angle [deg]'); ylim([-5 60]);
title('Step Response Comparison Under L2 Load (2.0 N\cdotm @ t = 2.5 s)');
legend('Location', 'southeast');

subplot(3,1,2);
for iC = 1:nC
    plot(res{3,iC}.t, res{3,iC}.i_a, 'Color', colors{iC}, 'LineWidth', 1.4, 'DisplayName', ctrl_labels{iC}); hold on;
end
xline(t_load, ':k');
grid on; ylabel('Armature Current [A]');
title('Motor Armature Current i(t)');
legend('Location', 'northeast');

subplot(3,1,3);
for iC = 1:nC
    plot(res{3,iC}.t, res{3,iC}.V_cmd, 'Color', colors{iC}, 'LineWidth', 1.4, 'DisplayName', ctrl_labels{iC}); hold on;
end
yline(p.V_max, '--r', '+24 V Limit'); yline(-p.V_max, '--r', '-24 V Limit');
xline(t_load, ':k');
grid on; xlabel('Time [s]'); ylabel('Applied Voltage [V]'); ylim([-28 28]);
title('Control Voltage V(t) with Saturation Bounds');

% --- Figure 2: Load Torque Estimator Calibration (L1 & L2) ---
figure('Name', 'Fig 2 - Load Estimation', 'Color', 'w', 'Position', [120 100 840 430]);
plot(res{2,3}.t, res{2,3}.tau_true_w, 'k--', 'LineWidth', 1.4, 'DisplayName', 'True Load L1 (1.0 N\cdotm)'); hold on;
plot(res{2,3}.t, res{2,3}.tau_est_w,  'Color', '#0072BD', 'LineWidth', 1.8, 'DisplayName', 'Estimated L1');
plot(res{3,3}.t, res{3,3}.tau_true_w, 'r--', 'LineWidth', 1.4, 'DisplayName', 'True Load L2 (2.0 N\cdotm)');
plot(res{3,3}.t, res{3,3}.tau_est_w,  'Color', '#2E8B57', 'LineWidth', 1.8, 'DisplayName', 'Estimated L2');
grid on; xlabel('Time [s]'); ylabel('Wrist Load Torque [N\cdotm]');
title('Model-Based Load Torque Estimation (\tau_{w,load} vs. \tau_{hat,w})');
legend('Location', 'northwest');

% --- Figure 3: Grouped Bar Chart of RMSE & MAE (L0, L1, L2) ---
figure('Name', 'Fig 3 - Error Metrics', 'Color', 'w', 'Position', [160 120 880 400]);
subplot(1,2,1);
b1 = bar(RMSE_mat); grid on;
for iC = 1:nC, b1(iC).FaceColor = colors{iC}; end
xticklabels({'L0 (0 Nm)', 'L1 (1 Nm)', 'L2 (2 Nm)'});
ylabel('RMSE [deg]'); title('Position RMSE Across Loads');
legend(ctrl_labels, 'Location', 'northwest');

subplot(1,2,2);
b2 = bar(MAE_mat); grid on;
for iC = 1:nC, b2(iC).FaceColor = colors{iC}; end
xticklabels({'L0 (0 Nm)', 'L1 (1 Nm)', 'L2 (2 Nm)'});
ylabel('MAE [deg]'); title('Position MAE Across Loads');
legend(ctrl_labels, 'Location', 'northwest');

% --- Figure 4: Passive Mode Sinusoidal Tracking (L2 = 2.0 N*m) ---
figure('Name', 'Fig 4 - Sinusoidal Tracking', 'Color', 'w', 'Position', [200 80 900 560]);
subplot(2,1,1);
plot(sin_res{1}.t, sin_res{1}.theta_ref_deg, 'k--', 'LineWidth', 1.4, 'DisplayName', 'Reference (\theta_{ref})'); hold on;
for iC = 1:nC
    plot(sin_res{iC}.t, sin_res{iC}.theta_deg, 'Color', colors{iC}, 'LineWidth', 1.5, 'DisplayName', ctrl_labels{iC});
end
xline(1.0, ':k', 'Load L2 Applied');
grid on; ylabel('Wrist Angle [deg]');
title('Passive Mode Sinusoidal Tracking Under L2 Load (2.0 N\cdotm)');
legend('Location', 'northeast');

subplot(2,1,2);
for iC = 1:nC
    err_deg = sin_res{iC}.theta_ref_deg - sin_res{iC}.theta_deg;
    plot(sin_res{iC}.t, err_deg, 'Color', colors{iC}, 'LineWidth', 1.4, 'DisplayName', ctrl_labels{iC}); hold on;
end
xline(1.0, ':k');
grid on; xlabel('Time [s]'); ylabel('Tracking Error [deg]');
title('Angular Tracking Error e_\theta(t) = \theta_{ref} - \theta_w');
legend('Location', 'northeast');

% Uncomment below to auto-export 300-DPI PNG figures for your Word report:
% print(1, '-dpng', '-r300', 'Fig_Step_Response_L2.png');
% print(2, '-dpng', '-r300', 'Fig_Load_Estimation.png');
% print(3, '-dpng', '-r300', 'Fig_Metrics_Comparison.png');
% print(4, '-dpng', '-r300', 'Fig_Sinusoidal_Tracking.png');

%% ========================================================================
%  LOCAL FUNCTIONS
% =========================================================================
function out = simulate_system(p, ctrl, ctrl_type, ref_fcn, load_fcn)
    % State-space matrices from Sec. 3.3.5.4: x = [i; omega_m; theta_w]
    A  = [-p.R/p.L,     -p.Ke/p.L,     0;
           p.Kt/p.Jeq,  -p.Beq/p.Jeq,  0;
           0,            1/p.N,        0];
    Bu = [1/p.L; 0; 0];
    Bd = [0; -1/p.Jeq; 0];

    t  = (0:p.Ts:p.T_end)';
    Ns = length(t);
    substeps = round(p.Ts / p.dt);

    th_min_rad = deg2rad(p.theta_min_deg);
    th_max_rad = deg2rad(p.theta_max_deg);

    % Logs
    out.t             = t;
    out.theta_ref_deg = zeros(Ns, 1);
    out.theta_deg     = zeros(Ns, 1);
    out.omega_deg     = zeros(Ns, 1);
    out.i_a           = zeros(Ns, 1);
    out.V_cmd         = zeros(Ns, 1);
    out.u_comp        = zeros(Ns, 1);
    out.tau_true_w    = zeros(Ns, 1);
    out.tau_est_w     = zeros(Ns, 1);

    % States & controller memories
    x          = [0; 0; 0];
    int_e_pid  = 0;  th_w_prev = 0;  d_th_filt = 0;
    int_e_pos  = 0;  int_e_vel = 0;
    i_f        = 0;  w_f       = 0;  tau_hat   = 0;
    alpha_d    = ctrl.tau_f / (ctrl.tau_f + p.Ts);
    c_est      = p.Ts / (ctrl.tau_est + p.Ts);

    for k = 1:Ns
        tk = t(k);
        th_ref_deg = ref_fcn(tk);
        th_ref     = deg2rad(th_ref_deg);
        tau_w_true = load_fcn(tk);

        % Measured signals (with optional sensor noise)
        noise_w  = p.enable_noise * p.noise_w_std * randn;
        noise_i  = p.enable_noise * p.noise_i_std * randn;
        i_meas   = x(1) + noise_i;
        w_m_meas = x(2) + noise_w;
        w_w_meas = w_m_meas / p.N;
        th_w     = x(3);

        % Control law selection
        e_th   = th_ref - th_w;
        u_comp = 0;

        switch ctrl_type
            case 'PID'
                d_th_meas = (th_w - th_w_prev) / p.Ts;
                th_w_prev = th_w;
                d_th_filt = alpha_d * d_th_filt + (1 - alpha_d) * d_th_meas;

                u_raw = ctrl.Kp_pid * e_th + ctrl.Ki_pid * int_e_pid - ctrl.Kd_pid * d_th_filt;
                u     = min(max(u_raw, -p.V_max), p.V_max);
                if (u == u_raw) || (e_th * u < 0)
                    int_e_pid = int_e_pid + e_th * p.Ts;
                end

            case {'Cascade', 'LoadAware'}
                % Outer position loop -> speed reference [rad/s]
                w_ref_raw = ctrl.Kp_pos * e_th + ctrl.Ki_pos * int_e_pos;
                w_ref     = min(max(w_ref_raw, -ctrl.w_w_lim), ctrl.w_w_lim);
                if (w_ref == w_ref_raw) || (e_th * w_ref < 0)
                    int_e_pos = int_e_pos + e_th * p.Ts;
                end

                % Feedforward load compensation (LoadAware only)
                if strcmp(ctrl_type, 'LoadAware')
                    u_comp = ctrl.gamma_ff * (p.R / p.Kt) * tau_hat;
                    u_comp = min(max(u_comp, -ctrl.u_comp_max), ctrl.u_comp_max);
                end

                % Inner speed loop -> motor voltage [V]
                e_w   = w_ref - w_w_meas;
                u_raw = ctrl.Kp_vel * e_w + ctrl.Ki_vel * int_e_vel + u_comp;
                u     = min(max(u_raw, -p.V_max), p.V_max);
                if (u == u_raw) || (e_w * u < 0)
                    int_e_vel = int_e_vel + e_w * p.Ts;
                end

            otherwise
                error('Unknown controller type: %s', ctrl_type);
        end

        % Log current sample (before estimator update for causal 1-step timing)
        out.theta_ref_deg(k) = th_ref_deg;
        out.theta_deg(k)     = rad2deg(x(3));
        out.omega_deg(k)     = rad2deg(x(2) / p.N);
        out.i_a(k)           = x(1);
        out.V_cmd(k)         = u;
        out.u_comp(k)        = u_comp;
        out.tau_true_w(k)    = tau_w_true;
        out.tau_est_w(k)     = tau_hat * p.N * p.eta;

        % Matched Q-filter load torque estimator (Sec. 3.3.5.3)
        % Implements: tau_hat(s) = [1/(tau_est*s + 1)] * (Kt*i - Beq*w_m - Jeq*s*w_m)
        i_f     = i_f + c_est * (i_meas - i_f);
        w_f_new = w_f + c_est * (w_m_meas - w_f);
        dw_f    = (w_m_meas - w_f_new) / ctrl.tau_est;
        w_f     = w_f_new;
        tau_hat = p.Kt * i_f - p.Beq * w_f - p.Jeq * dw_f;

        % Physics integration: 4th-order Runge-Kutta (ZOH on voltage u)
        for s = 1:substeps
            ts     = tk + (s - 1) * p.dt;
            d_eq_s = load_fcn(ts) / (p.N * p.eta);

            k1 = A * x + Bu * u + Bd * d_eq_s;
            k2 = A * (x + 0.5 * p.dt * k1) + Bu * u + Bd * d_eq_s;
            k3 = A * (x + 0.5 * p.dt * k2) + Bu * u + Bd * d_eq_s;
            k4 = A * (x + p.dt * k3) + Bu * u + Bd * d_eq_s;
            x  = x + (p.dt / 6.0) * (k1 + 2*k2 + 2*k3 + k4);

            % Enforce mechanical ROM hard stops (Sec. 3.3.2.4)
            if x(3) <= th_min_rad
                x(3) = th_min_rad;
                if x(2) < 0, x(2) = 0; end
            elseif x(3) >= th_max_rad
                x(3) = th_max_rad;
                if x(2) > 0, x(2) = 0; end
            end
        end
    end
end

function m = compute_metrics(out, t_step, t_load, theta_step)
    t   = out.t;
    err = out.theta_ref_deg - out.theta_deg;

    % Overall tracking accuracy from step onset onward
    idx_eval = (t >= t_step);
    m.MAE    = mean(abs(err(idx_eval)));
    m.RMSE   = sqrt(mean(err(idx_eval).^2));

    % Step transient metrics (evaluated before load disturbance t_load)
    idx_step = (t >= t_step) & (t < t_load);
    th_step  = out.theta_deg(idx_step);
    t_s      = t(idx_step);

    peak_th  = max(th_step);
    m.OS_pct = max(0, (peak_th - theta_step) / theta_step * 100);

    % 2% settling time relative to t_step
    band = 0.02 * abs(theta_step);
    out_of_band = find(abs(th_step - theta_step) > band, 1, 'last');
    if isempty(out_of_band)
        m.Ts_settle = 0;
    elseif out_of_band < numel(t_s)
        m.Ts_settle = t_s(out_of_band + 1) - t_step;
    else
        m.Ts_settle = t_s(end) - t_step;
    end

    % Disturbance dip relative to pre-load wrist angle (captures true load drop)
    idx_pre = find(t < t_load, 1, 'last');
    th_pre  = out.theta_deg(idx_pre);
    th_post = out.theta_deg(t >= t_load);
    m.DistDip     = max(0, th_pre - min(th_post));
    m.DistDip_ref = max(0, theta_step - min(th_post));

    % Load torque estimator RMSE (full run & steady-state post-load)
    est_err      = out.tau_true_w - out.tau_est_w;
    m.EstRMSE    = sqrt(mean(est_err.^2));
    idx_ss       = (t >= t_load + 0.15);
    m.EstRMSE_ss = sqrt(mean(est_err(idx_ss).^2));
end
