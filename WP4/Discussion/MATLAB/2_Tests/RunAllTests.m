function RunAllTests(which)
%RUNALLTESTS Run every MATLAB test and save its numbers as CSV in Discussion/Results/MATLAB.
%   RunAllTests            all tests
%   RunAllTests('gear')    one test: 'simscape', 'controllertest', 'compare' or 'gear'
%   The PNG plots are made from these CSV files by Results/MATLAB/make_plots.py (see Results/README.md).
if nargin < 1, which = 'all'; end
here = fileparts(mfilename('fullpath'));  addpath(here);
res = fullfile(here, '..', '..', 'Results', 'MATLAB');
on = @(n) any(strcmp(which, {'all', n}));
if on('simscape'),       simscapeTest(here, fullfile(res, '1_Simscape_Robot_Model', 'data')); end
if on('controllertest'), controllerTest(fullfile(res, '2_Controller_Test', 'data')); end
if on('compare'),        compareTest(fullfile(res, '3_Controller_Comparison', 'data')); end
if on('gear'),           gearTest(fullfile(res, '4_Gear_Ratio_Test', 'data')); end
end

function simscapeTest(here, out)
% AMR_RobotModel.slx on both tasks.
root = fullfile(here, '..', '1_Robot_Model_and_Controller');  mdl = 'AMR_RobotModel';
addpath(root);  load_system(fullfile(root, [mdl '.slx']));   % loading also runs RobotParameters.mlx
in = Simulink.SimulationInput(mdl);                          % changes only this run, not the saved model
if batchStartupOptionUsed, in = in.setModelParameter('SimMechanicsOpenEditorOnUpdate', 'off'); end
for task = 1:2
    assignin('base', 'task', task);
    o = sim(in);  sq = @(n) squeeze(o.(n)).';
    t = o.t_log(:);  sat = o.sat_log(:);
    save_csv(out, sprintf('simscape_task%d.csv', task), ...
        't_s,x_m,y_m,psi_rad,v_mps,omega_radps,V_R_V,V_L_V,e_y_m,e_psi_rad,v_ref_mps,saturated,e_y_true_m', ...
        [t, sq('X_log'), sq('U_log'), cols(sq('e_log'), 1:2), cols(sq('ref_log'), 1), sat, trueError(sq('X_log'))]);
end
close_system(mdl, 0);
end

function ey = trueError(X)
% Sideways distance of the true axle centre from the path that the controller planned.
C = wp04_slBlocks('state');  p = C.path;  ey = zeros(size(X, 1), 1);
for k = 1:size(X, 1)
    [~, i] = min((p.x - X(k,1)).^2 + (p.y - X(k,2)).^2);
    ey(k) = -sin(p.psi(i))*(X(k,1) - p.x(i)) + cos(p.psi(i))*(X(k,2) - p.y(i));
end
end

function controllerTest(out)
% ControllerTest.m with the gear ratio the team built (1:10.65) and 1.4 m/s.
for n = 1:2
    R = runControllerTest(sprintf('task%d', n));
    save_csv(out, sprintf('controllertest_task%d.csv', n), ['time_s,x_m,y_m,psi_rad,v_mps,omega_radps,x_ref_m,y_ref_m,v_ref_mps,' ...
        'omega_ref_radps,e_y_m,e_psi_rad,e_v_mps,e_omega_radps,V_R_V,V_L_V,T_R_Nm,T_L_Nm,w_R_radps,w_L_radps,I_R_A,I_L_A'], R);
end
end
function res = runControllerTest(name)
OVR = struct('scenario', name, 'gear_ratio', 10.65, 'v_max', 1.4, 'animate', false, 'showPlots', false); %#ok<NASGU>
ControllerTest;
end

function compareTest(out)
C = runCompare();
h = 'task,controller,camera_delay_ms,T_finish_s,ey_rms_mm,ey_peak_mm,epsi_peak_deg,tape_contacts,collisions';
save_csv(out, 'comparison_summary.csv', h, C.rows);  save_csv(out, 'camera_delay_test.csv', h, C.sweep);
for i = 1:2
    for c = 1:4
        G = C.logs{c, i};
        save_csv(out, sprintf('task%d_controller%d.csv', i, c), 't_s,x_m,y_m,v_mps,v_ref_mps,e_y_m,V_R_V,V_L_V', ...
            [G.t, G.X(:, [1 2 4]), G.ref(:,1), G.e_true(:,1), G.U]);
    end
end
end
function CMP = runCompare()
CompareControllers;
end

function gearTest(out)
S = runGear();
save_csv(out, 'gear_ratio_sweep.csv', ['total_gear_ratio,T_task1_s,T_task2_s,top_speed_mps,peak_torque_kgcm,rms_current_A,' ...
    'peak_current_A,peak_ey_mm,time_above_current_limit,valid,recommended'], S);
end
function A = runGear()
GearSweep;
A = [SW.ratios(:), SW.T, SW.vtop, max(SW.Tpk, [], 2), max(SW.Irms, [], 2), max(SW.Ipk, [], 2), max(SW.eypk, [], 2), max(SW.over, [], 2), ok, (1:nR).' == ib];
end

function a = cols(a, k), a = a(:, k); end
function save_csv(folder, name, header, M)
if ~isfolder(folder), mkdir(folder); end
f = fullfile(folder, name);  fid = fopen(f, 'w');  fprintf(fid, '%s\n', header);  fclose(fid);
writematrix(M, f, 'WriteMode', 'append');  fprintf('saved %s\n', name);
end
