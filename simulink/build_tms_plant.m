function build_tms_plant()
%BUILD_TMS_PLANT  Build tms_plant.slx: the battery + e-motor coolant-loop plant.
%
%   NOT RUN YET. Written without MATLAB/Simulink access; the equations match
%   model/plant.py and src/plant/plant.c, which are tested against each other.
%   Run simulink/run_plant_equivalence.m after building to compare the
%   Simulink model with the C plant (see simulink/README.md).
%
%   Structure (top level):
%     From Workspace "u_in" (8 inputs) --> MATLAB Function "plant_deriv"
%       --> Integrator (8 states, initial state from p) --> back to plant_deriv
%       --> To Workspace "x_out"
%   Inputs, in order: q_cmd [W], mdot_b_cmd [kg/s], mdot_m_cmd [kg/s],
%   fan [0..1], p_batt [W], p_loss_m [W], v [m/s], t_amb [degC].
%   States: T_b, T_cb, Q_act, mdot_b, T_m, T_cm, mdot_m, soc.

    here = fileparts(mfilename('fullpath'));
    run(fullfile(here, 'tms_params.m'));   % defines struct p (generated)
    mdl = 'tms_plant';
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    new_system(mdl);
    open_system(mdl);

    % Fixed-step RK4 at 0.1 s, the same integrator and step as the C plant,
    % so the equivalence check compares like with like.
    set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
              'FixedStep', num2str(p.TS_PLANT), 'StopTime', '900');

    add_block('simulink/Sources/From Workspace', [mdl '/u_in'], ...
              'VariableName', 'u_in', 'Interpolate', 'off', ...
              'OutputAfterFinalValue', 'Holding final value', ...
              'Position', [40 100 140 130]);
    add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/plant_deriv'], ...
              'Position', [220 80 360 150]);
    add_block('simulink/Continuous/Integrator', [mdl '/x'], ...
              'InitialCondition', 'x0', 'Position', [420 95 460 135]);
    add_block('simulink/Sinks/To Workspace', [mdl '/x_out'], ...
              'VariableName', 'x_out', 'SaveFormat', 'Timeseries', ...
              'Position', [540 100 620 130]);
    add_block('simulink/Sources/Constant', [mdl '/params'], ...
              'Value', 'pvec', 'Position', [40 170 140 200]);

    % Body of the MATLAB Function block (same equations as plant.c).
    code = strjoin({ ...
        'function dx = plant_deriv(x, u, pv)'
        '%#codegen'
        'q_cmd=u(1); mdot_b_cmd=u(2); mdot_m_cmd=u(3); fan=u(4);'
        'p_batt=u(5); p_loss_m=u(6); v=u(7); t_amb=u(8);'
        'C_BATT=pv(1); R25=pv(2); RK=pv(3); RMAX=pv(4); V_NOM=pv(5); CAP_KWH=pv(6);'
        'UA_PA=pv(7); UA_BW=pv(8); H0_B=pv(9); MREF=pv(10); C_CB=pv(11); UA_CA=pv(12);'
        'CP=pv(13); QCH25=pv(14); QCHK=pv(15); T_EVAP=pv(16); EPS=pv(17); QHEAT=pv(18);'
        'TAU_ACT=pv(19); MB_MIN=pv(20); MB_MAX=pv(21); MM_MIN=pv(22); MM_MAX=pv(23);'
        'TAU_P=pv(24); C_M=pv(25); UA_MW=pv(26); H0_M=pv(27); C_CM=pv(28);'
        'UA_R0=pv(29); UA_RF=pv(30); UA_RV=pv(31);'
        'i = p_batt / V_NOM;'
        'R = R25 * min(exp(RK * (25 - x(1))), RMAX);'
        'q_gen = i*i*R;'
        'mb = max(x(4), 1e-4); ua_b = 1 / (1/UA_BW + 1/(H0_B * (mb/MREF)^0.8));'
        'cap = max(0, min(QCH25 * (1 - QCHK * max(t_amb - 25, 0)), EPS * x(4) * CP * (x(2) - T_EVAP)));'
        'q_app = min(max(x(3), -QHEAT), cap);'
        'q_tgt = min(max(q_cmd, -QHEAT), cap);'
        'mm = max(x(7), 1e-4); ua_m = 1 / (1/UA_MW + 1/(H0_M * (mm/MREF)^0.8));'
        'ua_r = UA_R0 + UA_RF * fan + UA_RV * v;'
        'cdot = mm * CP;'
        'q_rad = cdot * (1 - exp(-ua_r / cdot)) * (x(6) - t_amb);'
        'dx = zeros(8,1);'
        'dx(1) = (q_gen - ua_b*(x(1)-x(2)) - UA_PA*(x(1)-t_amb)) / C_BATT;'
        'dx(2) = (ua_b*(x(1)-x(2)) - q_app + UA_CA*(t_amb-x(2))) / C_CB;'
        'dx(3) = (q_tgt - x(3)) / TAU_ACT;'
        'dx(4) = (min(max(mdot_b_cmd, MB_MIN), MB_MAX) - x(4)) / TAU_P;'
        'dx(5) = (p_loss_m - ua_m*(x(5)-x(6))) / C_M;'
        'dx(6) = (ua_m*(x(5)-x(6)) - q_rad) / C_CM;'
        'dx(7) = (min(max(mdot_m_cmd, MM_MIN), MM_MAX) - x(7)) / TAU_P;'
        'dx(8) = -p_batt / (CAP_KWH * 3.6e6);'
        }, newline);
    rt = sfroot;
    chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/plant_deriv']);
    chart.Script = code;

    add_line(mdl, 'x/1', 'plant_deriv/1', 'autorouting', 'on');
    add_line(mdl, 'u_in/1', 'plant_deriv/2', 'autorouting', 'on');
    add_line(mdl, 'params/1', 'plant_deriv/3', 'autorouting', 'on');
    add_line(mdl, 'plant_deriv/1', 'x/1', 'autorouting', 'on');
    add_line(mdl, 'x/1', 'x_out/1', 'autorouting', 'on');

    % Workspace values the model needs.
    pvec = [p.C_BATT p.R25_PACK p.R_TEMP_COEF p.R_MAX_FACTOR p.V_NOM p.CAP_KWH ...
            p.UA_PACK_AMB p.UA_B_WALL p.H0_B p.MDOT_REF p.C_COOL_B p.UA_COOL_B_AMB ...
            p.CP_COOLANT p.Q_CHILL_MAX_25 p.Q_CHILL_AMB_COEF p.T_EVAP p.EPS_CHILLER p.Q_HEAT_MAX ...
            p.TAU_THERMAL_ACT p.MDOT_B_MIN p.MDOT_B_MAX p.MDOT_M_MIN p.MDOT_M_MAX ...
            p.TAU_PUMP p.C_MOTOR p.UA_M_WALL p.H0_M p.C_COOL_M ...
            p.UA_RAD_0 p.UA_RAD_FAN p.UA_RAD_SPEED]';
    assignin('base', 'pvec', pvec);
    assignin('base', 'p', p);

    save_system(mdl, fullfile(here, [mdl '.slx']));
    fprintf('built %s.slx\n', mdl);
end
