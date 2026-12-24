function det = lidarDetect(X, est, S, R)
%LIDARDETECT Simulated LiDAR for the Task 2 rule: nearest obstacle front face ahead in the target
% lane, seen from the TRUE LiDAR position (X = true state) and converted to the track frame with
% the robot's ESTIMATED pose est = [x y psi]. det = [x_front y_centre] [m] or [].
L = S.lidar;  det = [];  best = inf;
target = S.start(2);  last_x = -inf;
if ~isempty(R), target = R.target;  last_x = R.last_x; end
pl = X(1:2) + L.x_offset*[cos(X(3)); sin(X(3))];
pe = est(1:2).' + L.x_offset*[cos(est(3)); sin(est(3))];
for o = 1:size(S.obstacles, 1)
    xf = S.obstacles(o,1) - S.obstacles(o,3)/2;  yc = S.obstacles(o,2);
    rel = [cos(X(3)) sin(X(3)); -sin(X(3)) cos(X(3))]*([xf; yc] - pl);   % robot frame
    if rel(1) <= 0 || norm(rel) > L.range, continue; end
    wpt = pe + [cos(est(3)) -sin(est(3)); sin(est(3)) cos(est(3))]*rel;   % track frame (estimate)
    if wpt(1) > last_x + 0.3 && abs(wpt(2) - target) < L.corridor && rel(1) < best, best = rel(1); det = wpt.'; end
end
end
