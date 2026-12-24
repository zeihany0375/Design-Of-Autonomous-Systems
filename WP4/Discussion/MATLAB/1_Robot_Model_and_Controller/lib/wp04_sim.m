function [log, M] = wp04_sim(task, opt)
%WP04_SIM Closed-loop run of controller C1 on the robot model (reconstructed amrSim main loop).
%   [log, M] = wp04_sim(task, opt) with task = 1 or 2. opt fields (all optional):
%     cam_delay [s] 0.05, cam_rate [Hz] 30, enc_delay [s] 0.01, act_delay [s] 0.01,
%     y0 [m] 0 (offset from the start lane), psi0 [rad] 0, t_max [s] 30,
%     params: REQUIRED, the raw parameter struct from RobotParameters.mlx (or a robot_params.yaml path),
%     useFF, scheduled, compensate: controller parts on/off, all true = full controller C1
%     (switched off one by one in CompareControllers.m).
%     sensor_errors, camera_loss, ekf, lane_check, seed, obstacles, body_width: see localizationSettings.m
%     (sensor errors, Kalman filter and lane check, all off by default).
%   Plant: robot() with RK4 at 1 ms. Sensors: camera (lateral offset and heading to the nearest lane,
%   stamped at capture), encoder+IMU (v, Omega) every 10 ms, LiDAR rule every 100 ms (Task 2).
%   All timing runs on an integer millisecond clock, so MATLAB and Python see identical events.
%   log = per-step signals (10 ms); M = metrics() of the run.
d = struct('cam_delay', 0.05, 'cam_rate', 30, 'enc_delay', 0.01, 'act_delay', 0.01, 'y0', 0, ...
           'psi0', 0, 't_max', 30, 'useFF', true, 'scheduled', true, 'compensate', true);
if nargin < 2, opt = struct(); end
for f = fieldnames(d).', if ~isfield(opt, f{1}), opt.(f{1}) = d.(f{1}); end, end
P = amrParams(opt.params);  S = scenarioDef(task, P.b);
Loc = localizationSettings(opt);  noise = sensorNoise(Loc);  E = ekfInit(S.start, Loc);
if ~isempty(Loc.obstacles) && task == 2, S.obstacles = Loc.obstacles; end
if ~isempty(Loc.body_width), S.geom.body_width = Loc.body_width; end
cfg = struct('T_act', opt.act_delay, 'cam_timeout_dr', 0.3, 'cam_timeout_stop', 0.6, 'ds', 0.005, ...
             'useFF', opt.useFF, 'scheduled', opt.scheduled, 'compensate', opt.compensate);
C = controllerInit(P, S.segs, S.lanes);
ms_cam = round(1000*opt.cam_delay);  ms_enc = round(1000*opt.enc_delay);  ms_act = round(1000*opt.act_delay);
X = [S.start(1); S.start(2) + opt.y0; S.start(3) + opt.psi0; 0; 0; 0; 0];
frames = zeros(0, 4);  jCam = 0;  encPend = zeros(0, 4);  cmdPlant = zeros(0, 3);
R = [];  truthIdx = 1;  truthPath = [];  T_finish = NaN;
N = round(opt.t_max/P.Ts);  L = nan(N, 30);  Lest = nan(N, 11);
[~, oldLane] = min(abs(S.lanes - S.start(2)));
[frames, jCam, oldLane] = camCapture(frames, jCam, 0, X, S, opt, ms_cam, Loc, noise, oldLane);
for k = 0:N-1
    ms = 10*k;  t = ms/1000;
    % ---- sensors delivered by now ----
    encPend = [encPend; t, X(4)*noise.enc(k+1), X(5) + noise.gyro(k+1), ms + ms_enc]; %#ok<AGROW>
    ready = encPend(:,4) <= ms;
    newEnc = encPend(ready, 1:3);  encPend = encPend(~ready, :);
    kc = find(frames(:,2) <= ms, 1, 'last');  cam = [];
    if ~isempty(kc), cam = [frames(kc,1)/1000, frames(kc,3), frames(kc,4), 0]; end
    if Loc.ekf                                       % filtered pose instead of the raw picture, gyro without offset
        E = ekfStep(E, newEnc, cam, S.lanes, Loc);
        cam = E.cam;  newEnc(:,3) = newEnc(:,3) - E.s_now(4);
    end
    C.enc = [C.enc; newEnc];  C.enc = C.enc(C.enc(:,1) >= t - 1.0, :);
    if ~isempty(cam), C.cam = cam; end
    % ---- Task 2: LiDAR rule every 100 ms with the robot's own estimate ----
    if task == 2 && mod(ms, round(1000*S.lidar.period)) == 0
        est = S.start;  if ~isempty(C.Xp_last), est = C.Xp_last(1:3); end
        det = lidarDetect(X, est, S, R);  other = 'free';
        if Loc.lane_check, other = otherLaneFree(X, est, det, S, R); end
        [R, segs] = laneChangeRule(R, det, est(1), S, other);
        if ~isempty(segs), C.pendingSegs = segs; end
    end
    % ---- controller ----
    [C, o] = controllerStep(C, t, P, cfg);
    cmdPlant = [cmdPlant; ms o.U.']; %#ok<AGROW>
    % ---- log (true errors against the path the controller is following) ----
    if ~isequal(truthPath, C.path), truthPath = C.path;  [~, truthIdx] = min((C.path.x - X(1)).^2 + (C.path.y - X(2)).^2); end
    [truthIdx, ~, eT] = pathReference(C.path, C.v, C.dvds, truthIdx, X(1:5).');
    Ua = plantCommand(cmdPlant, ms, ms_act);
    w = [X(4) + P.b*X(5)/2; X(4) - P.b*X(5)/2]/P.r;
    I = (Ua - P.ke*w)/P.Ra;
    L(k+1,:) = [t, X(1:5).', o.Xp, eT, o.ref, o.U.', o.sat, I.', o.cam_age, o.idx, ...
                modeCode(o.mode), C.path.y(min(o.idx, end)), Ua.'];
    if ~isempty(C.hist), Lest(k+1, 1:4) = C.hist(end, :); end
    if Loc.ekf, Lest(k+1, 5:11) = [E.s_now(2), E.s_now(4), sqrt(diag(E.Pc_now)).', E.rejected]; end
    if C.done && abs(X(4)) < 0.01, L = L(1:k+1, :); break; end
    % ---- plant: 10 RK4 steps of 1 ms ----
    for m = ms+1:ms+10
        U = plantCommand(cmdPlant, m - 1, ms_act);  h = 1e-3;
        k1 = robot(X, U, P);  k2 = robot(X + h/2*k1, U, P);
        k3 = robot(X + h/2*k2, U, P);  k4 = robot(X + h*k3, U, P);
        X = X + h/6*(k1 + 2*k2 + 2*k3 + k4);
        [frames, jCam, oldLane] = camCapture(frames, jCam, m, X, S, opt, ms_cam, Loc, noise, oldLane);
        if isnan(T_finish) && X(1) >= S.finish_x, T_finish = m/1000; end
    end
end
L = L(~isnan(L(:,1)), :);  Lest = Lest(1:size(L, 1), :);
log = struct('t', L(:,1), 'X', L(:,2:6), 'Xp', L(:,7:11), 'e_true', L(:,12:15), 'ref', L(:,16:19), ...
             'U', L(:,20:21), 'sat', L(:,22) > 0.5, 'I', L(:,23:24), 'cam_age', L(:,25), 'idx', L(:,26), ...
             'mode', L(:,27), 'y_path', L(:,28), 'U_applied', L(:,29:30), 'T_finish', T_finish, ...
             'path', C.path, 'lc', zeros(0,3));
if ~isempty(R), log.lc = R.lc; end
log.est = Lest(:, 1:4);                              % the robot's own estimate [t x y psi] at its newest encoder sample
log.ekf = struct('y', Lest(:,5), 'offset', Lest(:,6), 'sigma', Lest(:,7:10), 'rejected', Lest(:,11));
log.S = S;
M = metrics(log, S, P);
end

function [frames, j, oldLane] = camCapture(frames, j, ms, X, S, opt, ms_cam, Loc, noise, oldLane)
% Camera frame j is captured at round(1000 j / rate) ms: offset to the nearest lane centre and heading,
% with the noise of this picture. No frame is added when the camera loses the lane.
if ms ~= round(1000*j/opt.cam_rate), return; end
j = j + 1;
[seen, oldLane] = cameraSeesLane(X(2), S.lanes, oldLane, Loc);
if ~seen, return; end
[~, i] = min(abs(S.lanes - X(2)));
frames = [frames; ms, ms + ms_cam, X(2) - S.lanes(i) + noise.cam(j,1), X(3) + noise.cam(j,2)];
end

function U = plantCommand(cmd, ms, ms_act)
% Voltage acting on the motors at time ms: the newest command issued at least ms_act earlier.
k = find(cmd(:,1) + ms_act <= ms, 1, 'last');
if isempty(k), U = [0; 0]; else, U = cmd(k, 2:3).'; end
end

function c = modeCode(mode)
% Numeric mode for the log: 0 WAIT, 1 TRACK, 2 DEAD_RECKON, 3 STOPPING, 4 DONE.
c = find(strcmp(mode, {'WAIT', 'TRACK', 'DEAD_RECKON', 'STOPPING', 'DONE'})) - 1;
end
