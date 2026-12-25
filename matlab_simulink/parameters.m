% Mechanical, motor, and controller parameters for 1-DOF Wrist Rehab Robot
clear; clc;

% Gearbox and timing belt transmission (CATIA dimensions)
N_gear = 70;
N_belt = 100 / 34;
N_tot  = N_gear * N_belt;      % Total reduction = 205.8824
eta    = 0.72 * 0.94;          % Gearbox * belt efficiency = 0.6768

% Inertias and friction (CATIA moving mass + hand model)
J_mech = 0.00126;              % Mechanism inertia [kg.m^2]
J_hand = 0.00253;              % Hand inertia [kg.m^2]
J_w    = J_mech + J_hand;      % Total wrist inertia [kg.m^2]
J_eq   = 4.5e-6 + J_w / (N_tot^2);
B_eq   = 2.2e-6;               % Equivalent viscous damping [N.m.s/rad]

% Pololu 37D 24V motor & BTS7960 driver limits
V_max = 24.0;                  % Supply voltage [V]
I_max = 3.0;                   % Current limit [A]
Ra    = 8.0;                   % Armature resistance [Ohm]
La    = 2.5e-3;                % Armature inductance [H]
Kt    = 0.02261;               % Torque constant [N.m/A]
Ke    = 0.02261;               % Back-EMF constant [V.s/rad]

% Clinical limits and sample rate
Ts        = 0.002;             % 500 Hz sample period [s]
theta_min = -70;               % Dorsal extension limit [deg]
theta_max =  80;               % Palmar flexion limit [deg]
omega_lim =  60;               % Max safe speed [deg/s]

% 1) Baseline PID gains
Kp_pid = 1.40;
Ki_pid = 2.20;
Kd_pid = 0.055;
N_pid  = 40;

% 2) Dual-Cascade & Load-Aware gains
Kp_pos   = 26.0;               % Outer position gain [1/s]
Kp_vel   = 0.65;               % Inner speed P gain
Ki_vel   = 7.0;                % Inner speed I gain
alpha_ff  = 0.96;              % Load feedforward factor
ff_enable = 1;                 % 0=Dual-Cascade, 1=Load-Aware
fc_obs    = 22.0;              % Current filter cutoff [Hz]

% Default workspace simulation inputs (overwritten by run_simulation.m)
t_in      = (0:Ts:10)';
ref_sig   = timeseries(45 ./ (1 + exp(-5.2*(t_in - 1.5))), t_in);
load_sig  = timeseries(2.2 * (t_in >= 4.0), t_in);
