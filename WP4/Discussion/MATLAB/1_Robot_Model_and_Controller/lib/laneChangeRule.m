function [R, segs] = laneChangeRule(R, det, x_robot, S, other_lane)
%LANECHANGERULE amrSim Task 2 LiDAR rule: plan a quintic lane change after 2 confirmations.
%   R    = rule state (fields lc, target, count, cand, clear_x, last_x); start with R = [].
%   det  = [x_front y_centre] of the nearest obstacle in the target lane [m], or [] if none.
%   x_robot = estimated axle x [m]. segs = new buildPath segments, or [] when nothing changes.
%   The lane change starts lc_lead ahead of the robot (and after the last obstacle is cleared) and
%   ends lc_margin before the obstacle; its length is clamped to [lc_min, lc_max].
%   other_lane (optional, from otherLaneFree): 'free' (default) = change lane, 'unknown' = wait,
%   'blocked' in 2 scans in a row = the path now ends lc_margin before the obstacle, so the robot stops.
if nargin < 5, other_lane = 'free'; end
L = S.lidar;  segs = [];
if isempty(R), R = struct('lc', zeros(0, 3), 'target', S.start(2), 'count', 0, 'cand', NaN, 'clear_x', -inf, 'last_x', -inf); end
if ~isempty(det) && det(1) <= R.last_x + 0.3, det = []; end   % already handled (passed) obstacle
if isempty(det), R.count = 0; return; end
if R.count > 0 && abs(det(1) - R.cand) < 0.3, R.count = R.count + 1; else, R.count = 1; end
R.cand = det(1);
if ~strcmp(other_lane, 'free')
    if ~isfield(R, 'n_blocked'), R.n_blocked = 0;  R.stop_x = NaN; end
    if strcmp(other_lane, 'blocked'), R.n_blocked = R.n_blocked + 1; else, R.n_blocked = 0; end
    if min(R.count, R.n_blocked) >= L.confirmations && isnan(R.stop_x)
        R.stop_x = det(1) - L.lc_margin;
        segs = lcSegs(S.start(1), S.start(2), R.lc, R.stop_x);
    end
    return;
end
if isfield(R, 'stop_x') && ~isnan(R.stop_x), return; end     % already stopping for good
if R.count < L.confirmations, return; end
x_s = max(x_robot + L.lc_lead, R.clear_x);
len = min(max(det(1) - L.lc_margin - x_s, L.lc_min), L.lc_max);
other = S.lanes(abs(S.lanes - R.target) > 1e-6);
other = other(1);
R.lc = [R.lc; x_s len other - R.target];
R.target = other;  R.count = 0;
R.clear_x = det(1) + L.obstacle_depth + L.clearance;
R.last_x = det(1);
segs = lcSegs(S.start(1), S.start(2), R.lc, S.stop_x);
end
