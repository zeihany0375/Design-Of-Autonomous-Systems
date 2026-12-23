function answer = otherLaneFree(X, est, det, S, R)
%OTHERLANEFREE Is the lane next to us free for a lane change around the box det = [x_front y]?
%   Uses the simulated LiDAR (X = true state, only inside lidarDetect) and the estimated pose est.
%   'blocked' = a box is there, 'free' = the LiDAR sees far enough and nothing is there,
%   'unknown' = part of the needed length is still outside the LiDAR range: wait, do not guess.
%   Needed length: from the start of the lane change until there is room to come back behind the box.
answer = 'free';
if isempty(det), return; end
L = S.lidar;
if isempty(R), target = S.start(2);  clear_x = -inf; else, target = R.target;  clear_x = R.clear_x; end
other = S.lanes(abs(S.lanes - target) > 1e-6);
x_start = max(est(1) + L.lc_lead, clear_x);
x_need = det(1) + L.obstacle_depth + L.clearance + L.lc_min + L.lc_margin;
look = struct('target', other(1), 'last_x', x_start - L.obstacle_depth - 0.3);   % skip boxes already behind
box = lidarDetect(X, est, S, look);
if ~isempty(box) && box(1) < x_need
    answer = 'blocked';
elseif est(1) + L.x_offset + L.range < min(x_need, S.finish_x)
    answer = 'unknown';
end
end
