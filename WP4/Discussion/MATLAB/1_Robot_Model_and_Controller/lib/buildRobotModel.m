function buildRobotModel()
%BUILDROBOTMODEL Create AMR_RobotModel.slx from scratch (only needed if the model is lost or changed here).
%   Kalman filter (10 ms, passes the sensors through when it is off), then
%   Controller C1 (10 ms): Latency compensator -> Reference -> Feed-forward + Scheduled LQR -> Actuator protection.
%   Robot: DC motors + Simscape Multibody (free chassis, two driven wheels and a caster in contact with the
%   floor), shown in Mechanics Explorer. Sensors: camera, wheel encoders and gyro with their delays.
root = fileparts(fileparts(mfilename('fullpath')));  mdl = 'AMR_RobotModel';
if bdIsLoaded(mdl), close_system(mdl, 0); end
evalin('base', sprintf('run(''%s'');', fullfile(root, 'RobotParameters.mlx')));
load_system('sm_lib');  load_system('nesl_utility');
new_system(mdl);
set_param(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode23t', 'MaxStep', '1e-3', 'RelTol', '1e-4', 'StopTime', '10', ...
    'SolverMode', 'SingleTasking', 'AutoInsertRateTranBlk', 'on', 'ReturnWorkspaceOutputs', 'on', ...
    'SaveTime', 'off', 'SaveOutput', 'off', 'SaveState', 'off', ...
    'PreLoadFcn', 'run(fullfile(fileparts(which(''AMR_RobotModel.slx'')), ''RobotParameters.mlx''));', ...
    'InitFcn', 'sm = simscapeParams(raw, P, task); wp04_slBlocks(''reset'', task, sl_opt, P);');

% ================= Kalman filter =================
fcn(mdl, 'Kalman filter', [30 250 125 340], '0.01', '[0.80 1.00 0.90]', { ...
    'function [cam_f, enc_f, est] = kalman(t, cam, enc)', ...
    '% Predict with encoders and gyro, correct with every new picture (lib/ekfStep.m).', ...
    '% Off (localizationSettings.m): camera, encoders and gyro pass through unchanged.', ...
    '% est = [y; gyro offset; sigma of y; sigma of the offset]', ...
    'coder.extrinsic(''wp04_slBlocks'');', 'cam_f = zeros(3, 1);  enc_f = zeros(2, 1);  est = zeros(4, 1);', ...
    '[cam_f, enc_f, est] = wp04_slBlocks(''ekf'', t, cam, enc);'});
blk(mdl, 'Filter [y offset sigma_y sigma_offset]', 'simulink/Sinks/Scope', [250 300 290 330]);

% ================= controller =================
blk(mdl, 'Clock 10 ms', 'simulink/Sources/Digital Clock', [30 45 80 75], 'SampleTime', '0.01');
fcn(mdl, 'Latency compensator', [180 40 330 190], '0.01', '[0.80 0.90 1.00]', { ...
    'function [Xp, ok] = predict(t, cam, enc, X)', ...
    '% Start from the (old) camera pose, add the encoder + gyro motion since the picture was taken,', ...
    '% then predict through the motor command delay. Xp = [x y psi v Omega] when the command acts.', ...
    'coder.extrinsic(''wp04_slBlocks'');', 'Xp = zeros(5, 1);  ok = 0;', '[Xp, ok] = wp04_slBlocks(''predict'', t, cam, enc, X);'});
fcn(mdl, 'Reference', [410 40 540 140], '0.01', '[0.85 1.00 0.85]', { ...
    'function [ref, e] = reference(t, Xp, ok)', '% Nearest path point: ref = [v a Omega dOmega], e = [e_y e_psi e_v e_Omega]', ...
    'coder.extrinsic(''wp04_slBlocks'');', 'ref = zeros(4, 1);  e = zeros(4, 1);', '[ref, e] = wp04_slBlocks(''reference'', t, Xp, ok);'});
fcn(mdl, 'Feed-forward', [630 30 760 90], '0.01', '[1.00 0.95 0.75]', { ...
    'function U = ff(ref, ok)', '% Inverse robot model: voltages [V_R; V_L] that the planned motion needs', ...
    'coder.extrinsic(''wp04_slBlocks'');', 'U = zeros(2, 1);', 'U = wp04_slBlocks(''ff'', ref, ok);'});
fcn(mdl, 'Scheduled LQR', [630 120 760 200], '0.01', '[1.00 0.88 0.70]', { ...
    'function U = lqr(ref, e, ok)', '% U = -K(v) e, the gain K changes with the speed', ...
    'coder.extrinsic(''wp04_slBlocks'');', 'U = zeros(2, 1);', 'U = wp04_slBlocks(''lqr'', ref, e, ok);'});
blk(mdl, 'FF + LQR', 'simulink/Math Operations/Sum', [810 100 835 125], 'Inputs', '++', 'IconShape', 'round');
fcn(mdl, 'Actuator protection', [890 60 1030 190], '0.01', '[1.00 0.85 0.85]', { ...
    'function [U, sat] = protect(t, Uin, Xp, ref, ok)', '% Battery voltage and motor current limits, steering first; stop at the path end', ...
    'coder.extrinsic(''wp04_slBlocks'');', 'U = zeros(2, 1);  sat = 0;', '[U, sat] = wp04_slBlocks(''protect'', t, Uin, Xp, ref, ok);'});
L(mdl, {'Clock 10 ms/1','Latency compensator/1'; 'Clock 10 ms/1','Reference/1'; 'Clock 10 ms/1','Actuator protection/1'
        'Latency compensator/1','Reference/2'; 'Latency compensator/1','Actuator protection/3'
        'Latency compensator/2','Reference/3'; 'Latency compensator/2','Feed-forward/2'; 'Latency compensator/2','Scheduled LQR/3'
        'Latency compensator/2','Actuator protection/5'; 'Reference/1','Feed-forward/1'; 'Reference/1','Scheduled LQR/1'
        'Reference/1','Actuator protection/4'; 'Reference/2','Scheduled LQR/2'
        'Feed-forward/1','FF + LQR/1'; 'Scheduled LQR/1','FF + LQR/2'; 'FF + LQR/1','Actuator protection/2'});

% ================= robot =================
R = [mdl '/Robot (Simscape Multibody)'];
sub(R, [1130 60 1330 190], 'lightBlue');
io(R, 'U [V_R V_L]', 'In1', [30 100 60 114]);
blk(R, 'Command hold', 'simulink/Signal Attributes/Rate Transition', [90 90 130 124], 'OutPortSampleTime', '1e-3', 'Integrity', 'off', 'Deterministic', 'off');
blk(R, 'Actuation delay', 'simulink/Discrete/Delay', [160 90 200 124], 'DelayLength', 'max(1, round(1000*sl_opt.act_delay))', 'InitialCondition', '0', 'SampleTime', '1e-3');
fcn(R, 'DC motors', [240 80 360 160], '-1', '[0.95 0.90 1.00]', { ...
    'function M = motors(U, w, P)', '% Wheel torque [R; L] = motor torque - motor friction - rolling resistance', ...
    'M = P.kt*((U - P.ke*w)/P.Ra - P.Inl*tanh(w/0.5)) - P.Trr*tanh(w/0.5);'});
paramP(R, 'DC motors');
blk(R, 'Split', 'simulink/Signal Routing/Demux', [390 90 395 150], 'Outputs', '2');
% --- world, floor, scene ---
sm(R, 'World', 'Frames and Transforms/World Frame', [430 330 460 360]);
sm(R, 'Gravity', 'Utilities/Mechanism Configuration', [430 270 460 300], 'GravityVector', '[0 0 -sm.g]');
add_block(['nesl_utility/Solver' newline 'Configuration'], [R '/Solver'], 'Position', [430 390 460 420]);
sm(R, 'Floor contact plane', 'Curves and Surfaces/Infinite Plane', [430 450 470 490], 'GraphicType', 'None');
sm(R, 'Free motion', 'Joints/6-DOF Joint', [530 320 570 370], 'PxPositionTargetSpecify', 'on', 'PxPositionTargetValue', 'sm.start(1)', ...
    'PyPositionTargetSpecify', 'on', 'PyPositionTargetValue', 'sm.start(2)', 'PzPositionTargetSpecify', 'on', 'PzPositionTargetValue', 'sm.z0');
C(R, 'World', 'R', 1, 'Gravity', 'R', 1);  C(R, 'World', 'R', 1, 'Solver', 'R', 1);
C(R, 'World', 'R', 1, 'Free motion', 'L', 1);  C(R, 'World', 'R', 1, 'Floor contact plane', 'L', 1);
% --- chassis ---
tf(R, 'Axle to base_link', [640 230 680 270], 'sm.base_offset');
sm(R, 'Chassis', 'Body Elements/File Solid', [740 230 790 280], 'ExtGeomFileName', 'meshes/base_link.STL', 'UnitType', 'Custom', 'ExtGeomFileUnits', 'm', ...
    'InertiaType', 'Custom', 'Mass', 'sm.m_chassis', 'CenterOfMass', 'sm.com', 'CenterOfMassUnits', 'm', 'MomentsOfInertia', 'sm.I_chassis', ...
    'GraphicDiffuseColor', '[0.53 0.82 0.99]');
C(R, 'Free motion', 'R', 1, 'Axle to base_link', 'L', 1);  C(R, 'Axle to base_link', 'R', 1, 'Chassis', 'R', 1);
% --- caster ---
tf(R, 'Axle to caster', [640 560 680 600], '[sm.Lw 0 sm.r_caster - sm.r]');
ball(R, 'Caster', [740 560 790 610], 'sm.r_caster', '1e-3', '1e-7*[1 1 1]', 'FromGeometry');
C(R, 'Free motion', 'R', 1, 'Axle to caster', 'L', 1);  C(R, 'Axle to caster', 'R', 1, 'Caster', 'R', 1);
contact(R, 'Caster', '1e-3', [860 560 900 600]);
% --- wheels ---
side = {'Right', '-', 330; 'Left', '', 440};
for i = 1:2
    s = side{i, 1};  y = side{i, 3};
    tf(R, [s ' axle end'], [640 y 680 y+40], ['[0 ' side{i, 2} 'sm.b/2 0]'], '-90');        % joint axis z -> chassis +y
    sm(R, [s ' wheel joint'], 'Joints/Revolute Joint', [740 y 780 y+50], 'TorqueActuationMode', 'InputTorque', 'SenseVelocity', 'on');
    ball(R, [s ' tyre'], [840 y 890 y+40], 'sm.r', 'sm.m_wheel', 'sm.I_wheel', 'None');
    contact(R, [s ' tyre'], 'sm.mu', [940 y 980 y+40]);
    tf(R, [s ' mesh frame'], [840 y+55 880 y+85], '[0 0 0]', '90');
    sm(R, [s ' wheel'], 'Body Elements/File Solid', [940 y+55 990 y+95], 'ExtGeomFileName', ['meshes/' s '_Wheel_Link.STL'], 'UnitType', 'Custom', ...
        'ExtGeomFileUnits', 'm', 'InertiaType', 'Custom', 'Mass', '1e-6', 'MomentsOfInertia', '1e-10*[1 1 1]', 'GraphicDiffuseColor', '[0.18 0.23 0.62]');
    blk(R, [s ' torque'], ['nesl_utility/Simulink-PS' newline 'Converter'], [560 y+10 590 y+30], 'Unit', 'N*m');
    blk(R, [s ' speed'], ['nesl_utility/PS-Simulink' newline 'Converter'], [840 y-35 870 y-15], 'Unit', 'rad/s');
    C(R, 'Free motion', 'R', 1, [s ' axle end'], 'L', 1);  C(R, [s ' axle end'], 'R', 1, [s ' wheel joint'], 'L', 1);
    C(R, [s ' wheel joint'], 'R', 1, [s ' tyre'], 'R', 1);  C(R, [s ' wheel joint'], 'R', 1, [s ' mesh frame'], 'L', 1);
    C(R, [s ' mesh frame'], 'R', 1, [s ' wheel'], 'R', 1);
    add_line(R, sprintf('Split/%d', i), [s ' torque/1']);
    C(R, [s ' torque'], 'R', 1, [s ' wheel joint'], 'L', 2);  C(R, [s ' wheel joint'], 'R', 2, [s ' speed'], 'L', 1);
end
blk(R, 'Wheel speeds', 'simulink/Signal Routing/Mux', [920 280 925 320], 'Inputs', '2');
L(R, {'U [V_R V_L]/1','Command hold/1'; 'Command hold/1','Actuation delay/1'; 'Actuation delay/1','DC motors/1'; 'Wheel speeds/1','DC motors/2'
      'DC motors/1','Split/1'; 'Right speed/1','Wheel speeds/1'; 'Left speed/1','Wheel speeds/2'});
% --- true motion of the axle centre ---
sm(R, 'True motion', 'Frames and Transforms/Transform Sensor', [640 100 700 200], 'SenseR', 'on', 'SenseOmegaZ', 'on', 'SenseX', 'on', 'SenseY', 'on', 'SenseXDot', 'on', 'SenseYDot', 'on');
C(R, 'World', 'R', 1, 'True motion', 'L', 1);  C(R, 'Free motion', 'R', 1, 'True motion', 'R', 1);
sig = {'R', '1'; 'Omega', 'rad/s'; 'x', 'm'; 'y', 'm'; 'vx', 'm/s'; 'vy', 'm/s'};
fcn(R, 'State', [900 80 1000 220], '-1', '[0.90 0.90 0.90]', { ...
    'function X = state(R, Om, x, y, vx, vy)', '% X = [x y psi v Omega] of the axle centre', ...
    'psi = atan2(R(2,1), R(1,1));', 'X = [x; y; psi; vx*cos(psi) + vy*sin(psi); Om];'});
for i = 1:6
    blk(R, sig{i, 1}, ['nesl_utility/PS-Simulink' newline 'Converter'], [780 60+27*i 805 75+27*i], 'Unit', sig{i, 2});
    C(R, 'True motion', 'R', i + 1, sig{i, 1}, 'L', 1);  add_line(R, [sig{i, 1} '/1'], sprintf('State/%d', i));
end
io(R, 'X true', 'Out1', [1060 140 1090 154]);  io(R, 'wheel speeds', 'Out1', [1060 290 1090 304]);
L(R, {'State/1','X true/1'; 'Wheel speeds/1','wheel speeds/1'});
scene(R);

% ================= sensors =================
N = [mdl '/Sensors with delays'];
sub(N, [760 290 940 380], '[0.90 0.90 0.90]');
io(N, 'X true', 'In1', [30 60 60 74]);  io(N, 'wheel speeds', 'In1', [30 180 60 194]);
blk(N, 'Clock 1 ms', 'simulink/Sources/Digital Clock', [30 20 60 40], 'SampleTime', '1e-3');
fcn(N, 'Camera 30 Hz', [120 20 220 80], '1e-3', '[0.90 0.90 0.90]', { ...
    'function cam = camera(t, X)', '% latest frame [t_capture; y_rel; psi]', ...
    'coder.extrinsic(''wp04_slBlocks'');', 'cam = zeros(3, 1);', 'cam = wp04_slBlocks(''camera'', t, X);'});
blk(N, 'Camera delay', 'simulink/Discrete/Delay', [260 30 310 70], 'DelayLength', 'max(1, round(1000*sl_opt.cam_delay))', 'SampleTime', '1e-3', ...
    'InitialCondition', 'repmat([-1;0;0], [1 1 max(1, round(1000*sl_opt.cam_delay))])');
blk(N, 'Camera to 10 ms', 'simulink/Signal Attributes/Rate Transition', [350 30 390 70], 'OutPortSampleTime', '0.01');
fcn(N, 'Encoders and gyro', [120 150 220 210], '0.01', '[0.90 0.90 0.90]', { ...
    'function enc = encoders(X, w, t, P)', '% forward speed from the two wheel encoders, turn rate from the gyro, plus sensor errors if switched on', ...
    'coder.extrinsic(''wp04_slBlocks'');', 'enc = [P.r*(w(1) + w(2))/2; X(5)];', 'enc = wp04_slBlocks(''encoders'', t, enc);'});
paramP(N, 'Encoders and gyro');
blk(N, 'Encoder delay', 'simulink/Discrete/Delay', [260 160 310 200], 'DelayLength', 'max(1, round(sl_opt.enc_delay/0.01))', 'InitialCondition', '0', 'SampleTime', '0.01');
blk(N, 'State 10 ms', 'simulink/Discrete/Zero-Order Hold', [260 100 310 130], 'SampleTime', '0.01');
io(N, 'camera', 'Out1', [440 43 470 57]);  io(N, 'encoders and gyro', 'Out1', [440 173 470 187]);  io(N, 'X for LiDAR', 'Out1', [440 108 470 122]);
L(N, {'Clock 1 ms/1','Camera 30 Hz/1'; 'X true/1','Camera 30 Hz/2'; 'Camera 30 Hz/1','Camera delay/1'; 'Camera delay/1','Camera to 10 ms/1'
      'Camera to 10 ms/1','camera/1'; 'X true/1','Encoders and gyro/1'; 'wheel speeds/1','Encoders and gyro/2'; 'Clock 1 ms/1','Encoders and gyro/3'; 'Encoders and gyro/1','Encoder delay/1'
      'Encoder delay/1','encoders and gyro/1'; 'X true/1','State 10 ms/1'; 'State 10 ms/1','X for LiDAR/1'});
r = 'Robot (Simscape Multibody)';
L(mdl, {'Actuator protection/1',[r '/1']; [r '/1'],'Sensors with delays/1'; [r '/2'],'Sensors with delays/2'
        'Clock 10 ms/1','Kalman filter/1'; 'Sensors with delays/1','Kalman filter/2'; 'Sensors with delays/2','Kalman filter/3'
        'Kalman filter/1','Latency compensator/2'; 'Kalman filter/2','Latency compensator/3'; 'Sensors with delays/3','Latency compensator/4'
        'Kalman filter/3','Filter [y offset sigma_y sigma_offset]/1'});

% ================= logging =================
blk(mdl, 'Errors [e_y e_psi e_v e_Omega]', 'simulink/Sinks/Scope', [630 230 670 260]);
blk(mdl, 'Voltages [V_R V_L]', 'simulink/Sinks/Scope', [1130 220 1170 250]);
L(mdl, {'Reference/2','Errors [e_y e_psi e_v e_Omega]/1'; 'Actuator protection/1','Voltages [V_R V_L]/1'});
logs = {'t_log','Clock 10 ms/1'; 'X_log','Sensors with delays/3'; 'U_log','Actuator protection/1'; 'sat_log','Actuator protection/2'
        'e_log','Reference/2'; 'ref_log','Reference/1'; 'ekf_log','Kalman filter/3'};
for k = 1:size(logs, 1)
    blk(mdl, logs{k, 1}, 'simulink/Sinks/To Workspace', [1130 270+35*k 1190 290+35*k], 'VariableName', logs{k, 1}, 'SaveFormat', 'Array', 'SampleTime', '0.01');
    L(mdl, {logs{k, 2}, [logs{k, 1} '/1']});
end
add_block('built-in/Note', [mdl '/Set task = 1 (straight lane) or task = 2 (obstacles) in RobotParameters.mlx, then press Run. The robot moves in Mechanics Explorer.'], 'Position', [420 420]);
set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'on');               % open Mechanics Explorer on Run
save_system(mdl, fullfile(root, [mdl '.slx']));
fprintf('Saved %s\n', fullfile(root, [mdl '.slx']));
end

function scene(R)
% Floor, tapes, finish line and obstacles: drawn only, no contact.
box(R, 'Floor', '[11.6 1.3 0.01]', '[5.4 0 -0.0062]', '[0.85 0.85 0.82]', '1', 1);
for i = 1:3, box(R, sprintf('Tape %d', i), '[11.2 sm.tape_width 0.001]', sprintf('[5.4 sm.tape_y(%d) 0]', i), '[0.05 0.05 0.05]', '1', 1 + i); end
box(R, 'Finish line', '[0.03 0.8 0.001]', '[sm.finish_x 0 0.0003]', '[0.85 0.10 0.10]', '1', 5);
for i = 1:2, box(R, sprintf('Obstacle %d', i), sprintf('[sm.obs(%d,3) sm.obs(%d,4) 0.2]', i, i), sprintf('[sm.obs(%d,1) sm.obs(%d,2) 0.1]', i, i), '[0.77 0.61 0.42]', 'sm.obs_opacity', 5 + i); end
end
function box(R, name, dims, pos, color, opacity, k)
y = 680 + 55*k;
tf(R, [name ' place'], [640 y 680 y+35], pos);
sm(R, name, 'Body Elements/Brick Solid', [740 y 780 y+35], 'BrickDimensions', dims, 'GraphicDiffuseColor', color, 'GraphicOpacity', opacity);
C(R, 'World', 'R', 1, [name ' place'], 'L', 1);  C(R, [name ' place'], 'R', 1, name, 'R', 1);
end
function ball(R, name, pos, radius, mass, I, graphic)
sm(R, name, 'Body Elements/Spherical Solid', pos, 'SphereRadius', radius, 'ExportEntireGeometry', 'on', 'InertiaType', 'Custom', 'Mass', mass, 'MomentsOfInertia', I, 'GraphicType', graphic);
end
function contact(R, name, mu, pos)
% Tyre or caster on the floor: spring-damper normal force and stick-slip friction.
n = [name ' on floor'];
sm(R, n, 'Forces and Torques/Spatial Contact Force', pos, 'NormalStiffness', 'sm.k_contact', 'NormalDamping', 'sm.c_contact', ...
    'CoefficientOfStaticFriction', mu, 'CoefficientOfDynamicFriction', mu, 'FrictionalCriticalVelocity', '1e-3');
C(R, 'Floor contact plane', 'R', 1, n, 'L', 1);  C(R, name, 'L', 1, n, 'R', 1);
end
function tf(R, name, pos, offset, rotX)
a = {'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', offset};
if nargin > 4, a = [a, {'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+X', 'RotationAngle', rotX}]; end
sm(R, name, 'Frames and Transforms/Rigid Transform', pos, a{:});
end
function sm(R, name, lib, pos, varargin)
% Add a Simscape Multibody block; library names contain line breaks, so match them without.
persistent all plain
if isempty(all), all = find_system('sm_lib', 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Type', 'Block'); plain = regexprep(all, '\s+', ' '); end
add_block(all{strcmp(plain, ['sm_lib/' lib])}, [R '/' name], 'Position', pos, varargin{:});
end
function C(R, a, sa, i, b, sb, j)
% Connect two physical ports: side 'L' or 'R' and port number.
pa = get_param([R '/' a], 'PortHandles');  pb = get_param([R '/' b], 'PortHandles');
add_line(R, pa.([sa 'Conn'])(min(i, end)), pb.([sb 'Conn'])(min(j, end)), 'autorouting', 'smart');
end
function sub(path, pos, color)
add_block('built-in/Subsystem', path, 'Position', pos, 'BackgroundColor', color);
end
function io(R, name, type, pos)
if strcmp(type, 'In1'), lib = 'simulink/Sources/In1'; else, lib = 'simulink/Sinks/Out1'; end
add_block(lib, [R '/' name], 'Position', pos);
end
function blk(R, name, lib, pos, varargin)
add_block(lib, [R '/' name], 'Position', pos, varargin{:});
end
function ch = chart(R, name)
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [R '/' name]);
end
function paramP(R, name)
% Input P of a MATLAB Function block is the parameter struct from the workspace, not a signal.
d = find(chart(R, name), '-isa', 'Stateflow.Data', 'Name', 'P');
d.Scope = 'Parameter';  d.Tunable = false;
end
function fcn(R, name, pos, ts, color, code)
add_block('simulink/User-Defined Functions/MATLAB Function', [R '/' name], 'Position', pos, 'BackgroundColor', color);
ch = chart(R, name);  ch.Script = strjoin(code, newline);
if ~strcmp(ts, '-1'), ch.ChartUpdate = 'DISCRETE';  ch.SampleTime = ts; end
end
function L(R, pairs)
for k = 1:size(pairs, 1), add_line(R, pairs{k, 1}, pairs{k, 2}, 'autorouting', 'smart'); end
end
