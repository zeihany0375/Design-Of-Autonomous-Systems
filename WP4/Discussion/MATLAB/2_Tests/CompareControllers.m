%% CompareControllers.m - what does each part of the controller add?
% Same robot, same path and same delays (camera 50 ms, encoders 10 ms, motors 10 ms) for four controllers:
%   1  LQR only                          one fixed gain, no feed-forward, no latency compensator
%   2  FF + fixed LQR                    feed-forward added
%   3  FF + scheduled LQR                the gain now changes with the speed
%   4  FF + scheduled LQR + latency compensator    = the selected controller (the one in AMR_RobotModel.slx)
% Then the camera delay is changed from 50 to 200 ms, with and without the latency compensator.
% Parameters come from ../1_Robot_Model_and_Controller/RobotParameters.mlx. Just press Run.
here = fileparts(mfilename('fullpath'));
run(fullfile(here, '..', '1_Robot_Model_and_Controller', 'RobotParameters.mlx'));
CMP.names = {'LQR only (fixed gain)', 'FF + fixed LQR', 'FF + scheduled LQR', 'FF + scheduled LQR + latency compensator'};
CMP.flags = [0 0 0; 1 0 0; 1 1 0; 1 1 1];              % [feed-forward, scheduled, compensator]
CMP.taskName = {'Task 1, straight lane', 'Task 2, lane changes around obstacles'};

%% 1. The four controllers on both tasks
CMP.rows = zeros(0, 9);  CMP.logs = cell(4, 2);
for iT = 1:2
    fprintf('\n%s (camera delay 50 ms)\n%-42s %8s %10s %10s %9s %10s\n', CMP.taskName{iT}, 'controller', 'T [s]', ...
            'RMS [mm]', 'peak [mm]', 'contacts', 'collisions');
    for iC = 1:4
        [CMP.logs{iC, iT}, M] = wp04_sim(iT, variantOptions(raw, CMP.flags(iC,:), 0.05));
        fprintf('%-42s %8.2f %10.2f %10.2f %9d %10d\n', CMP.names{iC}, M.T_finish, M.ey_rms_mm, M.ey_peak_mm, M.contacts, M.collisions);
        CMP.rows(end+1, :) = [iT iC 50 M.T_finish M.ey_rms_mm M.ey_peak_mm M.epsi_peak_deg M.contacts M.collisions];
    end
end

%% 2. Camera delay 50 to 200 ms, compensator on and off
CMP.sweep = zeros(0, 9);  CMP.onoff = {'off', 'on'};
fprintf('\nCamera delay test\n%-6s %-13s %12s %8s %10s %9s %10s\n', 'task', 'compensator', 'delay [ms]', 'T [s]', 'peak [mm]', 'contacts', 'collisions');
for iT = 1:2
    for iC = 3:4
        for dly = [50 100 150 200]
            [~, M] = wp04_sim(iT, variantOptions(raw, CMP.flags(iC,:), dly/1000));
            CMP.sweep(end+1, :) = [iT iC dly M.T_finish M.ey_rms_mm M.ey_peak_mm M.epsi_peak_deg M.contacts M.collisions];
            fprintf('%-6d %-13s %12d %8.2f %10.2f %9d %10d\n', iT, CMP.onoff{iC-2}, dly, M.T_finish, M.ey_peak_mm, M.contacts, M.collisions);
        end
    end
end

%% 3. Plots
for iT = find([1 2]*~batchStartupOptionUsed)          % no windows when MATLAB runs in batch mode
    figure('Name', ['Controller comparison: ' CMP.taskName{iT}], 'Position', [80 80 1100 750]);
    yl = {'y [m]', 'e_y [mm]', 'v [m/s]'};
    for p = 1:3
        subplot(3,1,p); hold on; grid on; ylabel(yl{p});
        for iC = 1:4
            G = CMP.logs{iC, iT};
            if p == 1, plot(G.X(:,1), G.X(:,2)); elseif p == 2, plot(G.t, 1e3*G.e_true(:,1)); else, plot(G.t, G.X(:,4)); end
        end
        if p == 1, title(['CONTROLLER COMPARISON - ' CMP.taskName{iT} ' (MATLAB)']); legend(CMP.names, 'Location', 'best'); xlabel('x [m]'); else, xlabel('t [s]'); end
    end
end

function o = variantOptions(raw, f, cam_delay)
o = struct('params', raw, 'cam_delay', cam_delay, 'useFF', f(1) > 0, 'scheduled', f(2) > 0, 'compensate', f(3) > 0);
end
