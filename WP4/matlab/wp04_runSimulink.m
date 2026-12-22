function T = wp04_runSimulink(tasks)
%WP04_RUNSIMULINK Run AMR_C1.slx for Task 1 and 2 and compare it with wp04_sim (same settings).
%   Builds the model if it is missing. Writes WP4/results/logs/simulink_task<n>.csv (10 ms rows)
%   for tools/make_plots.py and prints a comparison table:
%   finish time T [s] (x crosses 10 m, interpolated on the 10 ms log); peak |e_y| [mm] seen by
%   the controller (estimated pose) and saturation time [s], both up to the finish; and the
%   largest trajectory [mm] and voltage [V] differences between the two simulations.
if nargin < 1, tasks = [1 2]; end
here = fileparts(mfilename('fullpath'));  addpath(here, fullfile(here, 'wp04_lib'));
if ~isfile(fullfile(here, 'AMR_C1.slx')), wp04_buildSimulink(here); end
load_system(fullfile(here, 'AMR_C1.slx'));
opt = struct('cam_delay', 0.05, 'cam_rate', 30, 'enc_delay', 0.01, 'act_delay', 0.01);
logDir = fullfile(here, '..', 'results', 'logs');
T = zeros(0, 7);
for task = tasks
    S = scenarioDef(task);
    assignin('base', 'sl_task', task);  assignin('base', 'sl_opt', opt);
    assignin('base', 'sl_X0', [S.start(:); 0; 0; 0; 0]);  assignin('base', 'sl_tstop', 10);
    out = sim('AMR_C1');
    t = rows(out.get('t_log'));  X = rows(out.get('X_log'));  U = rows(out.get('U_log'));
    e = rows(out.get('e_log'));  sat = rows(out.get('sat_log'));
    [ref, M] = wp04_sim(task, opt);                                      %#ok<ASGLU>
    Ts = finishTime(t, X(:,1), S.finish_x);  Tr = finishTime(ref.t, ref.X(:,1), S.finish_x);
    n = min(numel(t), numel(ref.t));
    dXY = max(hypot(X(1:n,1) - ref.X(1:n,1), X(1:n,2) - ref.X(1:n,2)));
    dU = max(abs(U(1:n,:) - ref.U(1:n,:)), [], 'all');
    race = t <= Ts + 1e-9;                                              % as in metrics.m
    T(end+1, :) = [task, Ts, Tr, 1000*max(abs(e(race,1))), 1000*dXY, dU, 0.01*nnz(sat(race) > 0.5)]; %#ok<AGROW>
    fid = fopen(fullfile(logDir, sprintf('simulink_task%d.csv', task)), 'w');
    fprintf(fid, 't_s,x_m,y_m,psi_rad,v_mps,omega_radps,V_R_V,V_L_V,e_y_m,e_psi_rad,sat\n');
    fprintf(fid, '%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.6f,%.6f,%d\n', ...
        [t, X(:,1:5), U, e(:,1:2), sat > 0.5].');
    fclose(fid);
end
close_system('AMR_C1', 0);
fprintf('\nSimulink AMR_C1 vs wp04_sim (cam 50 ms, enc 10 ms, act 10 ms)\n');
fprintf('%-5s %10s %10s %16s %12s %10s %9s\n', 'task', 'T_sl [s]', 'T_sim [s]', ...
    'peak e_y sl [mm]', 'max dXY [mm]', 'max dU [V]', 'sat [s]');
fprintf('%-5d %10.3f %10.3f %16.2f %12.3f %10.4f %9.2f\n', T.');
end

function T = finishTime(t, x, xf)
% First time x reaches xf [m], linearly interpolated between samples; NaN if never.
k = find(x >= xf, 1);
if isempty(k) || k == 1, T = NaN; return; end
T = t(k-1) + (xf - x(k-1))*(t(k) - t(k-1))/(x(k) - x(k-1));
end

function a = rows(a)
% To Workspace arrays of column-vector signals come as [n x 1 x N]; return one row per sample.
if ndims(a) == 3, a = reshape(permute(a, [3 1 2]), size(a, 3), []); end
end
