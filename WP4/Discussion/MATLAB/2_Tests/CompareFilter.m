%% CompareFilter.m - what does the Kalman filter add to controller C1, and does the lane check work?
% Simulation only, these are not results of the real robot.
% Sensor errors and lost pictures are on (lib/localizationSettings.m). Every variant sees the same noise:
%   1  no filter                       the latency compensator starts from the raw picture
%   2  filter, team values             settings of the team's ROS 2 filter (localization.yaml)
%   3  filter, heading noise matched   heading_noise = 0: here the wheels do not slip, so the gyro noise
%                                      (heading_drift) is the only heading error of the simulated robot
% The collision check uses the real robot width, 0.287 m.
% Then the lane check (Task 2) with a box in both lanes. Just press Run.
here = fileparts(mfilename('fullpath'));
run(fullfile(here, '..', '1_Robot_Model_and_Controller', 'RobotParameters.mlx'));
CF.names = {'no filter', 'filter, team values', 'filter, heading noise matched'};
CF.seeds = 1:20;  CF.rows = zeros(0, 14);  CF.logs = cell(3, 2);
matched = localizationSettings().filter;  matched.heading_noise = 0;

%% 1. Same noise, with and without the filter
for iT = 1:2
    for iV = 1:3
        for s = CF.seeds
            o = struct('params', raw, 'sensor_errors', true, 'camera_loss', true, 'ekf', iV > 1, 'seed', s, 'body_width', 0.287);
            if iV == 3, o.filter = matched; end
            [G, M] = wp04_sim(iT, o);
            if s == 1, CF.logs{iV, iT} = G; end
            CF.rows(end+1, :) = [iT iV s M.T_finish M.ey_rms_mm M.ey_peak_mm M.contacts M.collisions M.sat_time_s runExtras(G, M)];
        end
    end
    fprintf('\nTask %d, mean of %d seeds (worst seed in brackets)\n%-31s %15s %13s %13s %9s %10s %13s %12s %13s %10s\n', iT, numel(CF.seeds), 'variant', ...
            'T [s]', 'RMS e_y [mm]', 'max e_y [mm]', 'contacts', 'collisions', 'saturated [s]', 'y err [mm]', 'psi err [deg]', 'x err [mm]');
    for iV = 1:3
        A = CF.rows(CF.rows(:,1) == iT & CF.rows(:,2) == iV, 4:end);  m = mean(A, 1);  w = max(A, [], 1);
        fprintf('%-31s %6.3f (%6.3f) %5.2f (%5.2f) %5.2f (%5.2f) %9d %10d %6.2f (%4.2f) %12.2f %13.2f %10.1f\n', CF.names{iV}, m(1), w(1), m(2), w(2), ...
                m(3), w(3), sum(A(:,4)), sum(A(:,5)), m(6), w(6), m(7), m(8), m(9));
    end
end

%% 2. Is the other lane free? (Task 2)
B = @(x, y) [x y 0.2 0.2];
CF.cases = {'normal course',                        B(4,-0.2), B(8,0.2),  []
            'box in both lanes at 4 m',             B(4,-0.2), B(4,0.2),  []
            'both lanes at 8 m, after one change',  B(4,-0.2), B(8,-0.2), B(8,0.2)
            'left box only 1 m behind the right',   B(4,-0.2), B(5,0.2),  []};
CF.lane = zeros(0, 8);  CF.laneLogs = cell(size(CF.cases, 1), 2);
fprintf('\nLane check (sensor errors, lost pictures and filter on, seed 1)\n%-38s %-6s %8s %10s %12s %13s\n', 'boxes', 'check', 'T [s]', 'collisions', 'stops at [m]', 'gap ahead [m]');
for iB = 1:size(CF.cases, 1)
    for on = 0:1
        o = struct('params', raw, 'sensor_errors', true, 'camera_loss', true, 'ekf', true, 'lane_check', on > 0, ...
                   'obstacles', vertcat(CF.cases{iB, 2:4}), 'body_width', 0.287, 't_max', 15);
        [G, M] = wp04_sim(2, o);  CF.laneLogs{iB, on+1} = G;
        xe = G.X(end, 1);  ahead = G.S.obstacles(:,1) - 0.1 - (xe + G.S.geom.body_front);
        gap = min([ahead(ahead > -0.4); NaN]);  if xe > 10, xe = NaN;  gap = NaN; end
        CF.lane(end+1, :) = [iB on M.T_finish M.collisions xe gap M.ey_peak_mm M.contacts];
        onoff = {'off', 'on'};
        fprintf('%-38s %-6s %8.3f %10d %12.2f %13.2f\n', CF.cases{iB, 1}, onoff{on+1}, M.T_finish, M.collisions, xe, gap);
    end
end

%% 3. Plots of seed 1, Task 2
if ~batchStartupOptionUsed
    figure('Name', 'Kalman filter, Task 2, seed 1', 'Position', [80 80 1100 750]);
    F = CF.logs{2, 2};  F3 = CF.logs{3, 2};  off = localizationSettings().noise.gyro_offset;
    subplot(2,1,1); hold on; grid on; ylabel('gyro offset [rad/s]'); title('KALMAN FILTER - Task 2 (MATLAB simulation)');
    plot(F.t, F.ekf.offset, F3.t, F3.ekf.offset); yline(off, 'k--'); legend([CF.names(2:3), {'true offset'}], 'Location', 'best');
    subplot(2,1,2); hold on; grid on; xlabel('t [s]'); ylabel('y error [mm]');
    ey = 1e3*[NaN; F.ekf.y(2:end) - F.X(1:end-1, 2)];                                     % estimate is one sample old
    plot(F.t, ey, F.t, 2e3*F.ekf.sigma(:,2), 'k--', F.t, -2e3*F.ekf.sigma(:,2), 'k--'); legend('estimated y - true y', '2 sigma of the filter');
end

function r = runExtras(G, M)
% Error of the robot's own estimate against the truth (average size): y [mm], heading [deg], x [mm]; final x
% error [mm] and filtered gyro offset at the finish [rad/s]. The estimate belongs to the previous 10 ms sample.
k = find(G.t > 0.1 & G.t <= M.T_finish + 1e-9);
d = G.est(k, 2:4) - G.X(k-1, 1:3);
r = [1e3*sqrt(mean(d(:,2).^2)), rad2deg(sqrt(mean(d(:,3).^2))), 1e3*sqrt(mean(d(:,1).^2)), 1e3*d(end,1), G.ekf.offset(k(end))];
end
