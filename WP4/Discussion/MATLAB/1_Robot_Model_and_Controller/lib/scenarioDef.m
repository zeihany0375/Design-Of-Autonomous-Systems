function S = scenarioDef(task, track_width)
%SCENARIODEF Course geometry in the track frame (amrSim scenarioDef).
%   x [m] along the road from the start line, y [m] lateral (left +). Task 1: y = 0 is the lane
%   centre. Task 2: y = 0 is the road centre line, right lane at -0.2 m, left lane at +0.2 m.
%   Obstacles [x_centre y_centre length width] (m) match the team Gazebo world (0.20 m boxes).
S.task = task;
S.finish_x = 10.0;          % finish line [m]
S.stop_x = 10.8;            % the path ends here; the robot brakes to 0 before it [m]
S.tape_width = 0.019;       % electrical tape width [m]
if task == 1
    S.lanes = 0;  S.tapes = [-0.2 0.2];  S.outer_tapes = [-0.2 0.2];  S.obstacles = zeros(0, 4);
    S.start = [0 0 0];
else
    S.lanes = [-0.2 0.2];  S.tapes = [-0.4 0 0.4];  S.outer_tapes = [-0.4 0.4];
    S.obstacles = [4 -0.2 0.2 0.2; 8 0.2 0.2 0.2];
    S.start = [0 -0.2 0];
end
S.segs = lcSegs(S.start(1), S.start(2), zeros(0, 3), S.stop_x);
% Robot footprint around the axle centre (estimates from the team URDF; robot width <= 0.30 m)
S.geom = struct('track_width', track_width, 'wheel_width', 0.026, 'body_front', 0.20, 'body_rear', 0.06, 'body_width', 0.21);
% Task 2 LiDAR lane-change rule (test stub for WP03; values are WP04 assumptions)
S.lidar = struct('period', 0.1, 'x_offset', 0.135, 'range', 4.5, 'corridor', 0.2, ...
                 'confirmations', 2, 'lc_lead', 0.1, 'lc_margin', 0.4, 'lc_min', 0.6, 'lc_max', 3.0, ...
                 'obstacle_depth', 0.2, 'clearance', 0.15);
end
