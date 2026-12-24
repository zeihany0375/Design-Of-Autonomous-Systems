function [C, Xp, ok, mode, cam_age] = c1Predict(C, t, P, cfg)
%C1PREDICT Stage 1 of controller C1: new path, readiness check and latency compensator.
%   Anchors at the camera pose (or at the last estimate when the camera is older than
%   cfg.cam_timeout_dr [s]) and calls predictState. Xp = predicted [x y psi v Om] at t + T_act.
%   ok = false when the controller must output zero (not running, no data, or done).
Xp = nan(1, 5);  cam_age = NaN;  mode = 'WAIT';  ok = false;
if ~isempty(C.pendingSegs), C = c1SetPath(C, C.pendingSegs, P, cfg); C.pendingSegs = []; end
if C.done, mode = 'DONE'; end
if C.done || ~C.running || isempty(C.enc) || isempty(C.cam) || isempty(C.path), return; end
cam_age = t - C.cam(1);
if cam_age <= cfg.cam_timeout_dr
    [x_c, y_pred] = historyAt(C, C.cam(1));
    y_rel = C.cam(2) - C.cam(4)*sin(C.cam(3));                % look-ahead offset -> axle offset
    [~, j] = min(abs(C.lanes + y_rel - y_pred));              % lane giving the measurement nearest the prediction
    anchor = [C.cam(1), x_c, C.lanes(j) + y_rel, C.cam(3)];
    mode = 'TRACK';
else
    anchor = C.hist(end, :);
    mode = 'DEAD_RECKON';
end
C.anchor = anchor;
[Xp, poseEnc] = predictState(anchor, C.enc, C.cmd, P, t, cfg.T_act);
if isempty(C.hist) || poseEnc(1) > C.hist(end,1) + 1e-9, C.hist = [C.hist; poseEnc];
else, C.hist(end,:) = poseEnc; end
C.hist = C.hist(C.hist(:,1) >= t - 1.0, :);
if cam_age > cfg.cam_timeout_stop && ~C.stopping
    C.stopping = true;  C.stop_v0 = C.v_r_last;  C.stop_t0 = t;
end
ok = true;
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
