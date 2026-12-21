function run_plant_equivalence(c_trace_csv)
%RUN_PLANT_EQUIVALENCE  Simulink plant vs the C plant on the same input profile.
%
%   NOT RUN YET (written without MATLAB access).
%
%   1. In a shell:   ./build/plant_trace > plant_trace.csv
%   2. In MATLAB:    cd simulink; build_tms_plant; run_plant_equivalence('../plant_trace.csv')
%
%   Passes when every temperature agrees within 0.01 K at every 5 s sample,
%   the same bound tests/check_plant_equivalence.py applies to Python vs C.

    here = fileparts(mfilename('fullpath'));
    run(fullfile(here, 'tms_params.m'));
    dt = p.TS_PLANT;
    t = (0:dt:900)';
    % The profile in src/tools/plant_trace.c (keep the two in step).
    u = zeros(numel(t), 8);
    u(:,8) = 35;
    u(:,5) = 120000 .* (t < 300) + -60000 .* (t >= 300 & t < 600) + 20000 .* (t >= 600);
    u(:,1) = 0 .* (t < 100) + 6500 .* (t >= 100 & t < 500) + -3000 .* (t >= 500);
    u(:,2) = 0.05 .* (t < 200) + 0.25 .* (t >= 200);
    u(:,3) = 0.1 .* (t < 400) + 0.3 .* (t >= 400);
    u(:,4) = 0.2 .* (t < 350) + 0.9 .* (t >= 350);
    u(:,6) = 9000 .* (t < 300) + 1500 .* (t >= 300);
    u(:,7) = 30 .* (t < 300) + 10 .* (t >= 300);
    u_in = [t u];                                   %#ok<NASGU> used by From Workspace
    x0 = [30; 30; 0; p.MDOT_B_MIN; 30; 30; p.MDOT_M_MIN; 0.6];   %#ok<NASGU>
    assignin('base', 'u_in', u_in);
    assignin('base', 'x0', x0);
    out = sim('tms_plant', 'ReturnWorkspaceOutputs', 'on');
    xs = out.x_out;

    c = readmatrix(c_trace_csv);                    % t, x0..x7 every 5 s
    worst = 0;
    for k = 1:size(c, 1)
        xk = squeeze(interp1(xs.Time, squeeze(xs.Data), c(k,1), 'nearest'));
        d = abs(xk([1 2 5 6]) - c(k, [2 3 6 7])');
        worst = max(worst, max(d));
    end
    fprintf('max |dT| Simulink vs C = %.3g K\n', worst);
    if worst < 0.01
        fprintf('PASS\n');
    else
        fprintf('FAIL\n');
    end
end
