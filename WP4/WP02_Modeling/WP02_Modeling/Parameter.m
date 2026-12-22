function P = Parameter()
%PARAMETER  Robot parameters for WP02 - Mathematical modeling (MCT443s AMR).
%   P = Parameter() returns the parameter struct used by RobotModel.m.
%   Units: SI (m, kg, s, N, N*m, rad).

P.g = 9.81;                         % gravity [m/s^2]

%% ---------------- Robot --------------------------------------------------
% Source key:  [URDF] taken from the robot URDF - verify on the physical robot
%              [meas] measured
P.b  = 0.1885;      % [URDF] track width: wheel centre to wheel centre [m]   (b = W)
                    %        (was 0.195 - verify on the robot)
P.L  = 0.1253;      % [meas] wheelbase: rear axle -> front caster [m]
P.r  = 0.0325;      % [URDF] drive wheel radius [m] (65 mm wheel)
P.L1 = 0.044607;    % [URDF] signed COM offset d from the rear axle [m], positive forward
P.m  = 1.457;       % [meas] total mass incl. wheels [kg] - verify; count the wheels only once
P.h  = 0.039467;    % [URDF] COM height above the GROUND [m] (URDF origin offset included)
P.I_A = 0.005405;   % [URDF] yaw moment of inertia about the COM [kg*m^2]
P.J_A = 0.008304;   % [URDF] yaw moment of inertia about the axle midpoint [kg*m^2]
                    %        check only: should equal I_A + m*L1^2

%% ---------------- Motor (one per rear wheel) -----------------------------
P.motor.V   = 12;                 % rated voltage [V]
P.motor.rpm = 280;                % no-load speed at the output [rpm]
P.motor.T   = 2*0.0980665;        % torque 2 kg*cm = 0.196 N*m (used as max torque per wheel)

%% ---------------- Wheel inertia and friction -----------------------------------
P.I0 = 2.5786e-5;   % [URDF] axial moment of inertia of ONE drive wheel [kg*m^2]
                    %        (motor rotor/gearbox reflected inertia not included yet)
P.K  = 1e-5;        % viscous friction at each wheel [N*m*s/rad] (estimate, very small)

%% ---------------- Tyre friction ---------------------------------------------
P.mu = 0.6;         % rubber on dry ceramic tiles (tests report 0.47-0.82)

%% ---------------- Sensors: reading rates -------------------------------------
P.sensor.names = {'IMU (BMI160)', 'Camera (Raspberry Pi)', 'LiDAR (LD06)'};
P.sensor.rates = [100, 30, 10];   % [Hz] TODO check IMU rate and camera fps.
                                  % LD06: 5-13 Hz, 10 Hz default (motor PWM pin not driven)
% Camera and IMU: the robot may move at most this far between two readings
P.sensor.dPerReading = 0.05;      % [m]  -> v_max = dPerReading x rate
% LiDAR: it must SEE the obstacle and the robot must STOP in time
%   v*t_lag + v^2/(2*a_brake) <= lidarRange - stopDistance
%   t_lag = lidarConfirm/rate + lidarDelay   (worst case: obstacle appears just after a scan)
P.sensor.lidarRange   = 8.0;      % [m] distance at which the LD06 reliably sees a bag/box (team value)
                                  %     (datasheet: 12 m on bright targets)
P.sensor.lidarConfirm = 2;        % scans needed to confirm the obstacle
P.sensor.lidarDelay   = 0.05;     % [s] processing: scan -> ROS2 node -> controller -> motors

%% ---------------- Track & mission (project description) ----------------------
P.track.length    = 10;      % [m]
P.track.laneWidth = 0.40;    % [m]
P.track.obsX      = [4 8];   % obstacles: right lane at 4 m, left lane at 8 m
P.mission.stopDistance = 0.20;  % TODO rear axle -> obstacle when the robot stops [m]
                                % (must leave room to turn 90 deg in place)

%% ---------------- Lane-change simulation (LaneChangeSim.m) --------------------
% Robot outline. [STEP] = measured from URDFHandOFF/Body.stp - verify.
P.body.rearOverhang = 0.0797;   % [STEP] rear edge -> rear axle [m]
P.body.front        = 0.1723;   % [STEP] rear axle -> front edge [m]
P.body.width        = 0.152;    % TODO chassis width between the wheels [m]
P.body.height       = 0.138;    % [STEP] overall height incl. LiDAR [m]
P.wheel.width       = 0.026;    % TODO drive tyre width [m]
P.sensor.lidarX     = 0.10;     % TODO LiDAR centre ahead of the rear axle [m]
% Track details
P.track.tapeWidth   = 0.019;    % black electrical tape width [m]
P.track.obsDepth    = 0.25;     % TODO obstacle length along the track [m]
P.track.obsWidth    = 0.30;     % TODO obstacle width across the lane [m]
P.track.obsHeight   = 0.30;     % obstacle height (drawing only) [m]
% Lane-change rules
P.lane.strategy     = 'early';  % 'early': start as soon as the LiDAR confirms the obstacle
                                % 'late' : start only when the obstacle is lateTrigger away
P.lane.lateTrigger  = 1.0;      % [m] LiDAR distance that triggers the late lane change
P.lane.margin       = 0.05;     % [m] clearance: body front to obstacle at the end of a lane change,
                                %     and body rear to obstacle before the return lane change
% 3D view: path to the robot URDF (STL meshes). Empty = search the project folder;
% if none is found, a simple 3D model built from the dimensions above is shown.
P.vis.urdf = '';

%% ---------------- Simulation ----------------------------------------------------
P.sim.dt   = 1e-3;   % [s]
P.sim.tMax = 60;     % [s]

if nargout == 0, assignin('base', 'P', P); end
end
