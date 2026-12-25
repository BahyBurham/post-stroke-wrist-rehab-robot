% Creates compact, student-style white Simulink models with short laser-straight
% wires (auto-leveled), numeric parameters inside blocks, labels ABOVE every block,
% and zero Wi-Fi signal-logging icons.

function create_models()
    build_pid_model();
    build_load_aware_model();
end

function align_and_wire(mdl, src, dst)
    % Connects src -> dst and shifts dst vertically/horizontally by exact port delta (if <= 6px)
    % so every horizontal/vertical wire is strictly 0-deg / 90-deg straight.
    h = add_line(mdl, src, dst, 'autorouting', 'off');
    pts = get_param(h, 'Points');
    p1 = pts(1,:); p2 = pts(end,:);
    dst_blk = [mdl '/' strtok(dst, '/')];
    pos = get_param(dst_blk, 'Position');
    if abs(p1(2) - p2(2)) > 0 && abs(p1(2) - p2(2)) <= 12
        dy = p1(2) - p2(2);
        set_param(dst_blk, 'Position', [pos(1), pos(2)+dy, pos(3), pos(4)+dy]);
    elseif abs(p1(1) - p2(1)) > 0 && abs(p1(1) - p2(1)) <= 12
        dx = p1(1) - p2(1);
        set_param(dst_blk, 'Position', [pos(1)+dx, pos(2), pos(3)+dx, pos(4)]);
    end
end

function connect_L(mdl, src, dst, mode)
    h = add_line(mdl, src, dst, 'autorouting', 'off');
    pts = get_param(h, 'Points');
    p1 = pts(1,:); p2 = pts(end,:);
    if strcmp(mode, 'hv')
        set_param(h, 'Points', [p1; p2(1), p1(2); p2]);
    else
        set_param(h, 'Points', [p1; p1(1), p2(2); p2]);
    end
end

function connect_step_L(mdl, src, dst, x_turn)
    h = add_line(mdl, src, dst, 'autorouting', 'off');
    pts = get_param(h, 'Points');
    p1 = pts(1,:); p2 = pts(end,:);
    set_param(h, 'Points', [p1; x_turn, p1(2); x_turn, p2(2); p2]);
end

function connect_rail(mdl, src, dst, x_off, y_rail)
    h = add_line(mdl, src, dst, 'autorouting', 'off');
    pts = get_param(h, 'Points');
    p1 = pts(1,:); p2 = pts(end,:);
    x1 = p1(1) + x_off;
    set_param(h, 'Points', [p1; x1, p1(2); x1, y_rail; p2(1), y_rail; p2]);
end

function build_pid_model()
    mdl = 'WristRehab_PID';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end

    new_system(mdl);
    open_system(mdl);
    set_param(mdl, 'Solver', 'ode4', 'FixedStep', '0.0002', 'StopTime', '10');

    % --- Compact Forward Path (all centers aligned to y = 200) ---
    add_block('simulink/Sources/Step', [mdl '/Target (45 deg)'], ...
        'Time', '1', 'Before', '0', 'After', '45', 'NamePlacement', 'alternate', ...
        'Position', [40, 180, 90, 220]);
    add_block('simulink/Math Operations/Sum', [mdl '/Err'], ...
        'Inputs', '|+-', 'IconShape', 'round', 'ShowName', 'off', ...
        'Position', [130, 185, 160, 215]);

    add_block('simulink/Math Operations/Gain', [mdl '/Kp'], ...
        'Gain', '0.9', 'NamePlacement', 'alternate', 'Position', [220, 90, 280, 130]);
    add_block('simulink/Math Operations/Gain', [mdl '/Ki'], ...
        'Gain', '0.08', 'NamePlacement', 'alternate', 'Position', [210, 180, 270, 220]);
    add_block('simulink/Continuous/Integrator', [mdl '/Int_I'], ...
        'NamePlacement', 'alternate', 'Position', [310, 180, 350, 220]);
    add_block('simulink/Math Operations/Gain', [mdl '/Kd'], ...
        'Gain', '0.35', 'NamePlacement', 'alternate', 'Position', [210, 270, 270, 310]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Deriv Filter'], ...
        'Numerator', '[40 0]', 'Denominator', '[1 40]', 'NamePlacement', 'alternate', ...
        'Position', [305, 267, 395, 313]);

    add_block('simulink/Math Operations/Sum', [mdl '/PID'], ...
        'Inputs', '+++', 'IconShape', 'round', 'ShowName', 'off', ...
        'Position', [435, 185, 465, 215]);
    add_block('simulink/Discontinuities/Saturation', [mdl '/24V Limit'], ...
        'UpperLimit', '24', 'LowerLimit', '-24', 'NamePlacement', 'alternate', ...
        'Position', [500, 180, 540, 220]);

    add_block('simulink/Math Operations/Sum', [mdl '/KVL'], ...
        'Inputs', '|+-', 'IconShape', 'round', 'ShowName', 'off', ...
        'Position', [580, 185, 610, 215]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Armature'], ...
        'Numerator', '[1]', 'Denominator', '[0.0025 8]', 'NamePlacement', 'alternate', ...
        'Position', [645, 175, 765, 225]);
    add_block('simulink/Math Operations/Gain', [mdl '/Kt'], ...
        'Gain', '0.0226', 'NamePlacement', 'alternate', 'Position', [800, 180, 870, 220]);
    add_block('simulink/Math Operations/Sum', [mdl '/Load'], ...
        'Inputs', '-+|', 'IconShape', 'round', 'ShowName', 'off', ...
        'Position', [905, 185, 935, 215]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Motor & Wrist'], ...
        'Numerator', '[10649]', 'Denominator', '[1 0.0234]', 'NamePlacement', 'alternate', ...
        'Position', [970, 175, 1090, 225]);
    add_block('simulink/Math Operations/Gain', [mdl '/Belt Ratio'], ...
        'Gain', '0.278', 'NamePlacement', 'alternate', 'Position', [1125, 180, 1190, 220]);
    add_block('simulink/Continuous/Integrator', [mdl '/Wrist Angle'], ...
        'LimitOutput', 'on', 'UpperSaturationLimit', '80', 'LowerSaturationLimit', '-70', ...
        'NamePlacement', 'alternate', 'Position', [1225, 178, 1277, 222]);
    add_block('simulink/Sinks/Scope', [mdl '/Scope'], ...
        'NamePlacement', 'alternate', 'Position', [1315, 178, 1365, 222]);

    % External Wrist Load Step directly above Load Sum & Back-EMF below
    add_block('simulink/Math Operations/Gain', [mdl '/Gear & Belt'], ...
        'Gain', '0.0072', 'Orientation', 'down', 'NamePlacement', 'alternate', ...
        'Position', [891, 95, 949, 155]);
    add_block('simulink/Sources/Step', [mdl '/Wrist Load (Nm)'], ...
        'Time', '4', 'Before', '0', 'After', '2.2', 'NamePlacement', 'alternate', ...
        'Position', [900, 28, 940, 68]);
    add_block('simulink/Math Operations/Gain', [mdl '/Ke'], ...
        'Gain', '0.0226', 'Orientation', 'left', 'NamePlacement', 'alternate', ...
        'Position', [800, 270, 870, 310]);

    % --- Wire & Auto-Align Every Straight Segment ---
    align_and_wire(mdl, 'Target (45 deg)/1', 'Err/1');
    align_and_wire(mdl, 'Err/1', 'Ki/1');
    align_and_wire(mdl, 'Ki/1', 'Int_I/1');
    align_and_wire(mdl, 'Int_I/1', 'PID/2');
    align_and_wire(mdl, 'PID/1', '24V Limit/1');
    align_and_wire(mdl, '24V Limit/1', 'KVL/1');
    align_and_wire(mdl, 'KVL/1', 'Armature/1');
    align_and_wire(mdl, 'Armature/1', 'Kt/1');
    align_and_wire(mdl, 'Kt/1', 'Load/2');
    align_and_wire(mdl, 'Load/1', 'Motor & Wrist/1');
    align_and_wire(mdl, 'Motor & Wrist/1', 'Belt Ratio/1');
    align_and_wire(mdl, 'Belt Ratio/1', 'Wrist Angle/1');
    align_and_wire(mdl, 'Wrist Angle/1', 'Scope/1');

    % Vertical Load column aligned exactly to Load top port
    align_and_wire(mdl, 'Gear & Belt/1', 'Load/1');
    align_and_wire(mdl, 'Wrist Load (Nm)/1', 'Gear & Belt/1');

    % Clean Orthogonal Parallel & Feedback Loops
    connect_step_L(mdl, 'Err/1', 'Kp/1', 185);
    connect_step_L(mdl, 'Err/1', 'Kd/1', 185);
    align_and_wire(mdl, 'Kd/1', 'Deriv Filter/1');
    connect_L(mdl, 'Kp/1', 'PID/1', 'hv');
    connect_L(mdl, 'Deriv Filter/1', 'PID/3', 'hv');

    connect_rail(mdl, 'Motor & Wrist/1', 'Ke/1', 18, 290);
    h_ke = find_system(mdl, 'FindAll', 'on', 'Type', 'line', 'SrcBlockHandle', get_param([mdl '/Motor & Wrist'], 'Handle'));
    for k = 1:numel(h_ke)
        if get_param(h_ke(k), 'DstBlockHandle') == get_param([mdl '/Ke'], 'Handle')
            pts = get_param(h_ke(k), 'Points');
            set_param(h_ke(k), 'Points', [pts(1,:); pts(1,1)+18, pts(1,2); pts(1,1)+18, pts(end,2); pts(end,:)]);
        end
    end
    connect_L(mdl, 'Ke/1', 'KVL/2', 'hv');
    connect_rail(mdl, 'Wrist Angle/1', 'Err/2', 20, 355);

    set_param(mdl, 'ZoomFactor', '105');
    set_param(mdl, 'ScrollbarOffset', [-15 -15]);
    save_system(mdl);
    close_system(mdl, 0);
end

function build_load_aware_model()
    mdl = 'WristRehab_LoadAware';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end

    new_system(mdl);
    open_system(mdl);
    set_param(mdl, 'Solver', 'ode4', 'FixedStep', '0.0002', 'StopTime', '10');

    % --- Compact Forward Path (all centers y = 200) ---
    add_block('simulink/Sources/Step', [mdl '/Target (45 deg)'], ...
        'Time', '1', 'Before', '0', 'After', '45', 'NamePlacement', 'alternate', ...
        'Position', [35, 180, 85, 220]);
    add_block('simulink/Math Operations/Sum', [mdl '/Pos Err'], ...
        'Inputs', '|+-', 'IconShape', 'round', 'ShowName', 'off', ...
        'Position', [120, 185, 150, 215]);
    add_block('simulink/Math Operations/Gain', [mdl '/Kp_pos'], ...
        'Gain', '4.5', 'NamePlacement', 'alternate', 'Position', [185, 180, 245, 220]);
    add_block('simulink/Discontinuities/Saturation', [mdl '/Speed Limit'], ...
        'UpperLimit', '60', 'LowerLimit', '-60', 'NamePlacement', 'alternate', ...
        'Position', [280, 180, 320, 220]);

    add_block('simulink/Math Operations/Sum', [mdl '/Vel Err'], ...
        'Inputs', '-+|', 'IconShape', 'round', 'ShowName', 'off', ...
        'Position', [360, 185, 390, 215]);
    add_block('simulink/Math Operations/Gain', [mdl '/Kp_vel'], ...
        'Gain', '1.4', 'NamePlacement', 'alternate', 'Position', [435, 95, 495, 135]);
    add_block('simulink/Math Operations/Gain', [mdl '/Ki_vel'], ...
        'Gain', '0.95', 'NamePlacement', 'alternate', 'Position', [425, 180, 485, 220]);
    add_block('simulink/Continuous/Integrator', [mdl '/Int_Vel'], ...
        'NamePlacement', 'alternate', 'Position', [520, 180, 560, 220]);

    add_block('simulink/Math Operations/Sum', [mdl '/Ctrl'], ...
        'Inputs', '+++', 'IconShape', 'round', 'ShowName', 'off', ...
        'Position', [595, 185, 625, 215]);
    add_block('simulink/Discontinuities/Saturation', [mdl '/24V Limit'], ...
        'UpperLimit', '24', 'LowerLimit', '-24', 'NamePlacement', 'alternate', ...
        'Position', [655, 180, 695, 220]);

    add_block('simulink/Math Operations/Sum', [mdl '/KVL'], ...
        'Inputs', '-+|', 'IconShape', 'round', 'ShowName', 'off', ...
        'Position', [735, 185, 765, 215]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Armature'], ...
        'Numerator', '[1]', 'Denominator', '[0.0025 8]', 'NamePlacement', 'alternate', ...
        'Position', [800, 175, 920, 225]);
    add_block('simulink/Math Operations/Gain', [mdl '/Kt'], ...
        'Gain', '0.0226', 'NamePlacement', 'alternate', 'Position', [960, 180, 1025, 220]);
    add_block('simulink/Math Operations/Sum', [mdl '/Load'], ...
        'Inputs', '|+-', 'IconShape', 'round', 'ShowName', 'off', ...
        'Position', [1065, 185, 1095, 215]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Motor & Wrist'], ...
        'Numerator', '[10649]', 'Denominator', '[1 0.0234]', 'NamePlacement', 'alternate', ...
        'Position', [1130, 175, 1250, 225]);
    add_block('simulink/Math Operations/Gain', [mdl '/Belt Ratio'], ...
        'Gain', '0.278', 'NamePlacement', 'alternate', 'Position', [1285, 180, 1350, 220]);
    add_block('simulink/Continuous/Integrator', [mdl '/Wrist Angle'], ...
        'LimitOutput', 'on', 'UpperSaturationLimit', '80', 'LowerSaturationLimit', '-70', ...
        'NamePlacement', 'alternate', 'Position', [1385, 178, 1437, 222]);
    add_block('simulink/Sinks/Scope', [mdl '/Scope'], ...
        'NamePlacement', 'alternate', 'Position', [1475, 178, 1525, 222]);

    % Non-Crossing Loops (Ke above, Load Observer below, Load Step below-right)
    add_block('simulink/Math Operations/Gain', [mdl '/Ke'], ...
        'Gain', '0.0226', 'Orientation', 'left', 'NamePlacement', 'alternate', ...
        'Position', [960, 95, 1025, 135]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Current Filter'], ...
        'Numerator', '[1]', 'Denominator', '[0.00723 1]', 'Orientation', 'left', 'NamePlacement', 'alternate', ...
        'Position', [800, 267, 920, 313]);
    add_block('simulink/Math Operations/Gain', [mdl '/Load FF'], ...
        'Gain', '6.8', 'Orientation', 'left', 'NamePlacement', 'alternate', ...
        'Position', [680, 270, 745, 310]);
    add_block('simulink/Math Operations/Gain', [mdl '/Gear & Belt'], ...
        'Gain', '0.00718', 'Orientation', 'up', 'NamePlacement', 'alternate', ...
        'Position', [1057, 250, 1103, 305]);
    add_block('simulink/Sources/Step', [mdl '/Wrist Load (Nm)'], ...
        'Time', '4', 'Before', '0', 'After', '2.2', 'NamePlacement', 'alternate', ...
        'Position', [975, 325, 1015, 365]);

    % --- Exact Port-Aligned Straight Wires ---
    align_and_wire(mdl, 'Target (45 deg)/1', 'Pos Err/1');
    align_and_wire(mdl, 'Pos Err/1', 'Kp_pos/1');
    align_and_wire(mdl, 'Kp_pos/1', 'Speed Limit/1');
    align_and_wire(mdl, 'Speed Limit/1', 'Vel Err/2');
    align_and_wire(mdl, 'Vel Err/1', 'Ki_vel/1');
    align_and_wire(mdl, 'Ki_vel/1', 'Int_Vel/1');
    align_and_wire(mdl, 'Int_Vel/1', 'Ctrl/2');
    align_and_wire(mdl, 'Ctrl/1', '24V Limit/1');
    align_and_wire(mdl, '24V Limit/1', 'KVL/2');
    align_and_wire(mdl, 'KVL/1', 'Armature/1');
    align_and_wire(mdl, 'Armature/1', 'Kt/1');
    align_and_wire(mdl, 'Kt/1', 'Load/1');
    align_and_wire(mdl, 'Load/1', 'Motor & Wrist/1');
    align_and_wire(mdl, 'Motor & Wrist/1', 'Belt Ratio/1');
    align_and_wire(mdl, 'Belt Ratio/1', 'Wrist Angle/1');
    align_and_wire(mdl, 'Wrist Angle/1', 'Scope/1');

    % Vertical Load column aligned to Load bottom port
    align_and_wire(mdl, 'Gear & Belt/1', 'Load/2');
    connect_L(mdl, 'Wrist Load (Nm)/1', 'Gear & Belt/1', 'hv');

    % Clean Orthogonal Auxiliary Loops
    connect_step_L(mdl, 'Vel Err/1', 'Kp_vel/1', 408);
    connect_L(mdl, 'Kp_vel/1', 'Ctrl/1', 'hv');

    h_cf = add_line(mdl, 'Armature/1', 'Current Filter/1', 'autorouting', 'off');
    pts_cf = get_param(h_cf, 'Points');
    set_param(h_cf, 'Points', [pts_cf(1,:); pts_cf(1,1)+18, pts_cf(1,2); pts_cf(1,1)+18, pts_cf(end,2); pts_cf(end,:)]);
    align_and_wire(mdl, 'Current Filter/1', 'Load FF/1');
    connect_L(mdl, 'Load FF/1', 'Ctrl/3', 'hv');

    h_ke = add_line(mdl, 'Motor & Wrist/1', 'Ke/1', 'autorouting', 'off');
    pts_ke = get_param(h_ke, 'Points');
    set_param(h_ke, 'Points', [pts_ke(1,:); pts_ke(1,1)+18, pts_ke(1,2); pts_ke(1,1)+18, pts_ke(end,2); pts_ke(end,:)]);
    connect_L(mdl, 'Ke/1', 'KVL/1', 'hv');

    connect_rail(mdl, 'Belt Ratio/1', 'Vel Err/1', 18, 45);
    connect_rail(mdl, 'Wrist Angle/1', 'Pos Err/2', 18, 395);

    set_param(mdl, 'ZoomFactor', '95');
    set_param(mdl, 'ScrollbarOffset', [-15 -15]);
    save_system(mdl);
    close_system(mdl, 0);
end
