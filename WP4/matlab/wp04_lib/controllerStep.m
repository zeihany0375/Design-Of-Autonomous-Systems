function [C, out] = controllerStep(C, t, P, cfg)
%CONTROLLERSTEP One 10 ms step of controller C1 (MATLAB twin of amr_control/core.py).
%   buffers -> latency compensator -> nearest path point -> reference -> FF - K(v_r) e -> protect.
%   C   = controller state (see controllerInit). t = time now [s].
%   cfg = timing: T_act [s], cam_timeout_dr [s], cam_timeout_stop [s], ds [m].
%   out = struct with U [V], sat, Xp, e, ref, idx, cam_age [s], mode.
out = struct('U', [0;0], 'sat', false, 'Xp', nan(1,5), 'e', nan(1,4), 'ref', nan(1,4), ...
             'idx', C.idx, 'cam_age', NaN, 'mode', 'WAIT');
if ~isempty(C.pendingSegs), C = setPath(C, C.pendingSegs, P, cfg); C.pendingSegs = []; end
if C.done || ~C.running || isempty(C.enc) || isempty(C.cam) || isempty(C.path)
    if C.done, out.mode = 'DONE'; end
    C = logCommand(C, t, out.U);  return
end
% ---- 1) latency compensator: anchor at the camera, or at the last estimate if it is too old ----
out.cam_age = t - C.cam(1);
if out.cam_age <= cfg.cam_timeout_dr
    [x_c, y_pred] = historyAt(C, C.cam(1));
    y_rel = C.cam(2) - C.cam(4)*sin(C.cam(3));                % look-ahead offset -> axle offset
    [~, j] = min(abs(C.lanes + y_rel - y_pred));              % lane giving the measurement nearest the prediction
    anchor = [C.cam(1), x_c, C.lanes(j) + y_rel, C.cam(3)];
    out.mode = 'TRACK';
else
    anchor = C.hist(end, :);
    out.mode = 'DEAD_RECKON';
end
[Xp, poseEnc] = predictState(anchor, C.enc, C.cmd, P, t, cfg.T_act);
if isempty(C.hist) || poseEnc(1) > C.hist(end,1) + 1e-9, C.hist = [C.hist; poseEnc];
else, C.hist(end,:) = poseEnc; end
C.hist = C.hist(C.hist(:,1) >= t - 1.0, :);
if out.cam_age > cfg.cam_timeout_stop && ~C.stopping
    C.stopping = true;  C.stop_v0 = C.v_r_last;  C.stop_t0 = t;
end
% ---- 2) reference at the nearest path point ----
[C.idx, ref, e] = pathReference(C.path, C.v, C.dvds, C.idx, Xp);
if C.stopping                                                 % controlled stop at a_max/2
    a_s = P.a_max/2;  v_r = max(0, C.stop_v0 - a_s*(t - C.stop_t0));
    a_r = -a_s*(v_r > 0);  kap = C.path.kap(C.idx);
    ref = [v_r, a_r, v_r*kap, a_r*kap + v_r^2*C.path.dkds(C.idx)];
    e(3) = Xp(4) - ref(1);  e(4) = Xp(5) - ref(3);
    out.mode = 'STOPPING';
end
% ---- 3) control law and protection ----
U = lqrLaw(P, C.vG, C.Kg, ref, e);
w = [Xp(4) + P.b*Xp(5)/2; Xp(4) - P.b*Xp(5)/2]/P.r;
[U, sat] = protect(U, w, P);
n = numel(C.path.x);
if (C.idx >= n - 3 || (C.stopping && ref(1) == 0)) && abs(Xp(4)) < 0.01
    C.done = true;  U = [0; 0];  sat = false;  out.mode = 'DONE';
end
C.v_r_last = ref(1);  C.Xp_last = Xp;
C = logCommand(C, t, U);
out.U = U;  out.sat = sat;  out.Xp = Xp;  out.e = e;  out.ref = ref;  out.idx = C.idx;
end

function C = setPath(C, segs, P, cfg)
% New path from the planner: rebuild, find the robot on it, replan the speed from there.
C.path = buildPath(segs, cfg.ds);
if isempty(C.Xp_last)
    C.idx = 1;  v0 = 0;
else
    [~, C.idx] = min((C.path.x - C.Xp_last(1)).^2 + (C.path.y - C.Xp_last(2)).^2);
    v0 = C.v_r_last;
end
[C.v, C.dvds] = profileGen(C.path, P, C.idx, v0);
end

function [x, y] = historyAt(C, tq)
% Estimated x and y at time tq, linear in the pose history; before any history: path start.
if isempty(C.hist), x = C.path.x(1); y = C.path.y(1); return; end
h = C.hist;
if tq <= h(1,1), x = h(1,2); y = h(1,3); return; end
if tq >= h(end,1), x = h(end,2); y = h(end,3); return; end
k = find(h(:,1) <= tq, 1, 'last');
f = (tq - h(k,1))/(h(k+1,1) - h(k,1));
x = h(k,2) + f*(h(k+1,2) - h(k,2));  y = h(k,3) + f*(h(k+1,3) - h(k,3));
end

function C = logCommand(C, t, U)
% Every command sent is remembered: the predictor needs those still in the actuation pipeline.
C.cmd = [C.cmd; t U(:).'];
C.cmd = C.cmd(C.cmd(:,1) >= t - 0.5, :);
end
