%% GearSweep.m - which gear ratio gives the fastest finish?
% Runs ControllerTest.m (same robot, motor, controller) for many total gear ratios on Task 1 and
% Task 2 and checks, for each ratio, whether the GA25-370 can deliver the torque.
%   lower ratio  -> higher top speed, but less torque (slower acceleration)
%   higher ratio -> more torque, but lower top speed
% A ratio is valid if both tasks are completed with peak lateral error <= 25 mm and the motor
% current never exceeds the stall current (the controller limits it like a motor driver).
% Top speed is capped at the camera limit (WP02: 5 cm per frame x 30 fps = 1.5 m/s).
% Choice: among valid ratios within 1 % of the fastest total time, take the HIGHEST ratio
% (same time, more torque reserve and less current).
clear; close all; clc

SW.ratios   = [5 6 7 8 9 10 11 12 13 14 16 18 21.3 25 30];  % total gear ratios to test (21.3 = original)
SW.a_grip   = 3.0;      % acceleration/braking limit = tyre grip (WP02: 4.7 accel, 3.2 brake) [m/s^2]
SW.v_camera = 1.5;      % camera speed limit [m/s]
SW.capSpeed = true;     % true: never drive faster than the camera limit

nR = numel(SW.ratios);
SW.T = nan(nR, 2);  SW.vtop = nan(nR, 1);  SW.Tpk = nan(nR, 2);  SW.Trms = nan(nR, 2);
SW.over = nan(nR, 2);  SW.eypk = nan(nR, 2);  SW.Ipk = nan(nR, 2);  SW.Irms = nan(nR, 2);
for iiR = 1:nR
    for jjS = 1:2
        OVR = struct('scenario', SW_scn(jjS), 'gear_ratio', SW.ratios(iiR), 'a_max', SW.a_grip, ...
                     'animate', false, 'showPlots', false);
        if SW.capSpeed, OVR.v_max = SW.v_camera; end
        ControllerTest;                                   % runs in this workspace
        SW.T(iiR, jjS)    = T_finish;
        SW.vtop(iiR)      = min(w_max*r, OVR_vmax(OVR));
        SW.Tpk(iiR, jjS)  = max(abs(Tsh))/0.0980665;     % at the GA25-370 shaft [kgf cm]
        SW.Trms(iiR, jjS) = sqrt(mean(Tsh.^2))/0.0980665;
        SW.over(iiR, jjS) = over;
        SW.eypk(iiR, jjS) = 1e3*max(abs(ey));
        SW.Ipk(iiR, jjS)  = max(abs(Ic(:)));
        SW.Irms(iiR, jjS) = sqrt(mean(Ic(:).^2));
    end
    fprintf('ratio 1:%5.1f  top %.2f m/s  Task1 %6.2f s  Task2 %6.2f s  peak torque %.2f kgf cm  RMS current %.2f A\n', ...
        SW.ratios(iiR), SW.vtop(iiR), SW.T(iiR,1), SW.T(iiR,2), max(SW.Tpk(iiR,:)), max(SW.Irms(iiR,:)));
end
clear OVR                                                 % so ControllerTest runs normally afterwards

% ---- pick the ratio ----
ok = all(isfinite(SW.T), 2) & all(SW.over < 1e-3, 2) & all(SW.eypk <= 25, 2);
total = sum(SW.T, 2);  total(~ok) = inf;
Tfast = min(total);
cand = find(total <= 1.01*Tfast);
[~, k2] = max(SW.ratios(cand));  ib = cand(k2);               % highest ratio within 1 % of the fastest
fprintf('\nfastest total time: %.2f s\n', Tfast);
fprintf('=== Recommended ratio: 1:%.1f  (extra stage G = %.2f, top speed %.2f m/s) ===\n', ...
        SW.ratios(ib), 21.3/SW.ratios(ib), SW.vtop(ib));
fprintf('Task 1 %.2f s + Task 2 %.2f s = %.2f s;  peak torque %.2f kgf cm, peak current %.2f A, RMS current %.2f A\n', ...
    SW.T(ib,1), SW.T(ib,2), total(ib), max(SW.Tpk(ib,:)), max(SW.Ipk(ib,:)), max(SW.Irms(ib,:)));
fprintf('original gearbox 1:21.3: %.2f s total\n', sum(SW.T(SW.ratios == 21.3, :)));

% ---- plots ----
if ~batchStartupOptionUsed                                % no windows when MATLAB runs in batch mode
figure('Name', 'Gear sweep', 'Position', [100 80 1100 750]);
subplot(2,2,1); plot(SW.ratios, SW.T(:,1), 'o-', SW.ratios, SW.T(:,2), 's-', SW.ratios, sum(SW.T,2), 'k^-'); grid on
hold on; xline(SW.ratios(ib), 'g', 'best'); xline(21.3, ':', 'original');
xlabel('total gear ratio 1:N'); ylabel('finish time [s]'); legend('Task 1', 'Task 2', 'Task 1 + 2'); title('Finish time');
subplot(2,2,2); plot(SW.ratios, SW.vtop, 'o-'); grid on; hold on; yline(SW.v_camera, 'r--', 'camera limit');
xlabel('total gear ratio 1:N'); ylabel('top speed [m/s]'); title('Top speed');
subplot(2,2,3); plot(SW.ratios, max(SW.Tpk,[],2), 'o-'); grid on; hold on
yline(mot.T_stall*Vbat/mot.V/0.0980665, 'r--', 'stall at Vbat');
xlabel('total gear ratio 1:N'); ylabel('kgf cm at GA25-370 shaft'); title('Peak torque needed');
subplot(2,2,4); plot(SW.ratios, max(SW.Irms,[],2), 'o-'); grid on; hold on; yline(0.35, 'r--', 'datasheet loaded current');
xlabel('total gear ratio 1:N'); ylabel('A'); title('RMS motor current over the run (heating)');
end

function s = SW_scn(j)
if j == 1, s = 'task1'; else, s = 'task2'; end
end

function v = OVR_vmax(O)
if isfield(O, 'v_max'), v = O.v_max; else, v = inf; end
end
