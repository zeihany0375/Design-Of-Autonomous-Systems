function L = localizationSettings(opt)
%LOCALIZATIONSETTINGS Sensor errors, Kalman filter and lane check: all settings and on/off switches.
%   Everything is OFF by default, so the model and CompareControllers give the same results as before.
%   L = localizationSettings(opt): any field of L that also exists in opt is taken from opt. wp04_sim passes
%   its opt here and AMR_RobotModel.slx passes sl_opt, so for example sl_opt.ekf = true also works.

% ---- switches ----
L.sensor_errors = false;   % noise on camera, encoders and gyro, and the gyro offset
L.camera_loss   = false;   % the camera loses the lane while the robot leaves it
L.ekf           = false;   % extended Kalman filter before the latency compensator
L.lane_check    = false;   % Task 2: change lane only if the other lane is free, otherwise stop
L.seed          = 1;       % random seed: the same seed gives the same noise
L.obstacles     = [];      % Task 2 boxes [x y length width; ...] [m], [] = the course.
                           % Box in both lanes: [4 -0.2 0.2 0.2; 4 0.2 0.2 0.2]
L.body_width    = [];      % robot width for the collision check [m], [] = value in scenarioDef.m

% ---- sensor errors ----
L.noise.gyro_offset   = 0.018;       % [rad/s], team Gazebo "nominal" (sensor_noise.yaml)
L.noise.gyro_sigma    = 0.01;        % [rad/s], team Gazebo "nominal"
L.noise.enc_sigma     = 0.01;        % part of the speed [-], ASSUMED
L.noise.cam_y_sigma   = 0.01;        % sideways, per picture [m], ASSUMED
L.noise.cam_psi_sigma = 1*pi/180;    % heading, per picture [rad], ASSUMED
L.noise.loss_from     = 0.07;        % the lane is lost between these distances from the centre of the old
L.noise.loss_to       = 0.15;        % lane [m], from a simulation of the real camera, NOT measured

% ---- Kalman filter (team values: localization.yaml and track_filter.py) ----
L.filter.start_sigma    = [0.01 0.06 0.09 0.01];  % start uncertainty of [x y psi offset] [m m rad rad/s]
L.filter.distance_noise = 0.0009;    % along the road [m^2 per m]
L.filter.slip_noise     = 0.0001;    % sideways [m^2 per m]
L.filter.heading_noise  = 0.0012;    % [rad^2 per m]
L.filter.heading_drift  = 1e-5;      % [rad^2 per s]
L.filter.bias_drift     = 1e-7;      % [(rad/s)^2 per s]
L.filter.gate           = 13.8;      % reject less likely pictures (chi-square, 2 values, 0.1 %)
L.filter.recover_after  = 15;        % rejected pictures in a row before the filter trusts itself less

if nargin > 0
    for f = fieldnames(L).', if isfield(opt, f{1}), L.(f{1}) = opt.(f{1}); end, end
end
% The camera noise in the filter is always the simulated one.
L.filter.cam_sigma = [L.noise.cam_y_sigma, L.noise.cam_psi_sigma];
end
