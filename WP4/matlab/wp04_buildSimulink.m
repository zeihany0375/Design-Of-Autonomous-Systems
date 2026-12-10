function mdl = wp04_buildSimulink(outDir)
%WP04_BUILDSIMULINK Build the Simulink model AMR_C1.slx of controller C1 + robot programmatically.
%   The model is a block-diagram view of wp04_sim: same plant, sensor timing and controller stages.
%   Controller blocks (10 ms, coloured): Latency compensator -> Reference -> FF + scheduled LQR ->
%   Actuator protection. They are MATLAB Function blocks that call wp04_slBlocks (extrinsic),
%   which calls the wp04_lib stages c1Predict / c1Reference / lqrLaw / c1Protect.
%   "Plant with delays" (grey subsystem, 1 ms, ode4 = RK4): robot() + integrator, camera capture
%   at 30 Hz + cam_delay, encoder ZOH 10 ms + enc_delay, actuation delay.
%   Base-workspace variables used by the model: sl_task, sl_opt, sl_X0, sl_tstop (wp04_runSimulink).
if nargin < 1, outDir = fileparts(mfilename('fullpath')); end
mdl = 'AMR_C1';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if isfile(fullfile(outDir, [mdl '.slx'])), delete(fullfile(outDir, [mdl '.slx'])); end
new_system(mdl);
set_param(mdl, 'Solver', 'ode4', 'FixedStep', '1e-3', 'StopTime', 'sl_tstop', 'SolverMode', 'SingleTasking', ...
    'InitFcn', 'wp04_slBlocks(''reset'', sl_task, sl_opt);', 'AutoInsertRateTranBlk', 'on', ...
    'ReturnWorkspaceOutputs', 'on', 'SaveTime', 'off', 'SaveOutput', 'off', 'SaveState', 'off');
ctrlColor = {'[0.80 0.90 1.00]', '[0.85 1.00 0.85]', '[1.00 0.95 0.75]', '[1.00 0.85 0.85]'};

% ---- clocks ----
blk(mdl, 'Clock 10 ms', 'simulink/Sources/Digital Clock', [30 40 70 70], 'SampleTime', '0.01');
blk(mdl, 'Clock 1 ms', 'simulink/Sources/Digital Clock', [30 330 70 360], 'SampleTime', '1e-3');

% ---- controller C1 (10 ms) ----
fcnBlock(mdl, 'Latency compensator', [200 100 330 200], '0.01', ctrlColor{1}, ...
    {'function [Xp, ok] = predict(t, cam, enc, X)', ...
     '% c1Predict: dead-reckon from the camera pose to t + T_act (also runs the Task 2 LiDAR rule)', ...
     'coder.extrinsic(''wp04_slBlocks'');', 'Xp = zeros(5, 1);  ok = 0;', ...
     '[Xp, ok] = wp04_slBlocks(''predict'', t, cam, enc, X);'});
fcnBlock(mdl, 'Reference', [400 100 510 180], '0.01', ctrlColor{2}, ...
    {'function [ref, e] = reference(t, Xp, ok)', ...
     '% c1Reference: nearest path point -> ref = [v_r a_r Om_r al_r], e = [e_y e_psi e_v e_Om]', ...
     'coder.extrinsic(''wp04_slBlocks'');', 'ref = zeros(4, 1);  e = zeros(4, 1);', ...
     '[ref, e] = wp04_slBlocks(''reference'', t, Xp, ok);'});
fcnBlock(mdl, 'FF + scheduled LQR', [580 100 700 180], '0.01', ctrlColor{3}, ...
    {'function U = law(ref, e, ok)', '% U = U_ff(ref) - K(v_r) e   [V_R; V_L] in volts', ...
     'coder.extrinsic(''wp04_slBlocks'');', 'U = zeros(2, 1);', ...
     'U = wp04_slBlocks(''law'', ref, e, ok);'});
fcnBlock(mdl, 'Actuator protection', [770 100 900 200], '0.01', ctrlColor{4}, ...
    {'function [U, sat] = protect(t, Uin, Xp, ref, ok)', ...
     '% c1Protect: voltage/current/speed limits, stop at the path end', ...
     'coder.extrinsic(''wp04_slBlocks'');', 'U = zeros(2, 1);  sat = 0;', ...
     '[U, sat] = wp04_slBlocks(''protect'', t, Uin, Xp, ref, ok);'});
wire(mdl, 'Clock 10 ms/1', {'Latency compensator/1', 'Reference/1', 'Actuator protection/1'});
wire(mdl, 'Latency compensator/1', {'Reference/2', 'Actuator protection/3'});
wire(mdl, 'Latency compensator/2', {'Reference/3', 'FF + scheduled LQR/3', 'Actuator protection/5'});
wire(mdl, 'Reference/1', {'FF + scheduled LQR/1', 'Actuator protection/4'});
wire(mdl, 'Reference/2', {'FF + scheduled LQR/2'});
wire(mdl, 'FF + scheduled LQR/1', {'Actuator protection/2'});

% ---- plant with delays (1 ms) ----
blk(mdl, 'Command ZOH', 'simulink/Signal Attributes/Rate Transition', [960 300 1000 340], 'OutPortSampleTime', '1e-3', ...
    'Integrity', 'off', 'Deterministic', 'off');   % plain hold (single-tasking), no extra 10 ms
blk(mdl, 'Actuation delay', 'simulink/Discrete/Delay', [1040 300 1090 340], ...
    'DelayLength', 'max(1, round(1000*sl_opt.act_delay))', 'InitialCondition', '0', 'SampleTime', '1e-3');
fcnBlock(mdl, 'Robot dynamics', [1130 290 1240 350], '-1', '[0.90 0.90 0.90]', ...
    {'function Xd = plant(X, U)', '% robot(): X = [x y psi v Om ...], U = [V_R; V_L] applied to the motors', ...
     'coder.extrinsic(''wp04_slBlocks'');', 'Xd = zeros(7, 1);', 'Xd = wp04_slBlocks(''plant'', X, U);'});
blk(mdl, 'Integrator', 'simulink/Continuous/Integrator', [1280 300 1310 340], 'InitialCondition', 'sl_X0');
fcnBlock(mdl, 'Camera 30 Hz', [130 320 230 370], '1e-3', '[0.90 0.90 0.90]', ...
    {'function cam = camera(t, X)', '% latest frame [t_capture; y_rel; psi]; new frame at round(1000 j/30) ms', ...
     'coder.extrinsic(''wp04_slBlocks'');', 'cam = zeros(3, 1);', 'cam = wp04_slBlocks(''camera'', t, X);'});
blk(mdl, 'Camera delay', 'simulink/Discrete/Delay', [270 325 320 365], ...
    'DelayLength', 'max(1, round(1000*sl_opt.cam_delay))', 'SampleTime', '1e-3', ...
    'InitialCondition', 'repmat([-1;0;0], [1 1 max(1, round(1000*sl_opt.cam_delay))])');  % -1 = no frame
blk(mdl, 'Camera to 10 ms', 'simulink/Signal Attributes/Rate Transition', [350 325 390 365], 'OutPortSampleTime', '0.01');
blk(mdl, 'Encoder ZOH', 'simulink/Discrete/Zero-Order Hold', [130 420 170 450], 'SampleTime', '0.01');
blk(mdl, 'v, Omega', 'simulink/Signal Routing/Selector', [200 420 240 450], ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5]', 'InputPortWidth', '7');
blk(mdl, 'Encoder delay', 'simulink/Discrete/Delay', [270 420 320 450], ...
    'DelayLength', 'max(1, round(sl_opt.enc_delay/0.01))', 'InitialCondition', '0', 'SampleTime', '0.01');
wire(mdl, 'Actuator protection/1', {'Command ZOH/1'});
wire(mdl, 'Command ZOH/1', {'Actuation delay/1'});
wire(mdl, 'Actuation delay/1', {'Robot dynamics/2'});
wire(mdl, 'Robot dynamics/1', {'Integrator/1'});
wire(mdl, 'Integrator/1', {'Robot dynamics/1', 'Camera 30 Hz/2', 'Encoder ZOH/1', 'Latency compensator/4'});
wire(mdl, 'Clock 1 ms/1', {'Camera 30 Hz/1'});
wire(mdl, 'Camera 30 Hz/1', {'Camera delay/1'});
wire(mdl, 'Camera delay/1', {'Camera to 10 ms/1'});
wire(mdl, 'Camera to 10 ms/1', {'Latency compensator/2'});
wire(mdl, 'Encoder ZOH/1', {'v, Omega/1'});
wire(mdl, 'v, Omega/1', {'Encoder delay/1'});
wire(mdl, 'Encoder delay/1', {'Latency compensator/3'});

% ---- logging (10 ms) and scopes ----
logs = {'t_log', 'Clock 10 ms/1'; 'X_log', 'Encoder ZOH/1'; 'U_log', 'Actuator protection/1'; ...
        'sat_log', 'Actuator protection/2'; 'e_log', 'Reference/2'; 'Xp_log', 'Latency compensator/1'};
for k = 1:size(logs, 1)
    blk(mdl, logs{k, 1}, 'simulink/Sinks/To Workspace', [1000 420 + 40*k 1060 445 + 40*k], ...
        'VariableName', logs{k, 1}, 'SaveFormat', 'Array', 'SampleTime', '0.01');
    wire(mdl, logs{k, 2}, {[logs{k, 1} '/1']});
end
blk(mdl, 'Errors e (scope)', 'simulink/Sinks/Scope', [580 220 620 250]);
blk(mdl, 'Voltages U (scope)', 'simulink/Sinks/Scope', [960 140 1000 170]);
wire(mdl, 'Reference/2', {'Errors e (scope)/1'});
wire(mdl, 'Actuator protection/1', {'Voltages U (scope)/1'});

% ---- group the plant and its sensor/actuator delays into one subsystem ----
plantBlocks = {'Clock 1 ms', 'Command ZOH', 'Actuation delay', 'Robot dynamics', 'Integrator', ...
               'Camera 30 Hz', 'Camera delay', 'Camera to 10 ms', 'Encoder ZOH', 'v, Omega', 'Encoder delay'};
before = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
Simulink.BlockDiagram.createSubsystem(cellfun(@(b) get_param([mdl '/' b], 'Handle'), plantBlocks));
sub = setdiff(find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem'), before);
set_param(sub{1}, 'Name', 'Plant with delays', 'BackgroundColor', 'lightBlue');
set_param([mdl '/Plant with delays'], 'Position', [400 300 600 420]);
Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl, fullfile(outDir, [mdl '.slx']));
fprintf('Saved %s\n', fullfile(outDir, [mdl '.slx']));
end

function blk(mdl, name, lib, pos, varargin)
% Add a library block at position pos = [left top right bottom] with parameters.
add_block(lib, [mdl '/' name], 'Position', pos, varargin{:});
end

function fcnBlock(mdl, name, pos, ts, color, code)
% Add a MATLAB Function block with the given code lines, sample time [s] and background colour.
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/' name], 'Position', pos);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/' name]);
ch.Script = strjoin(code, newline);
if ~strcmp(ts, '-1'), ch.ChartUpdate = 'DISCRETE';  ch.SampleTime = ts; end
set_param([mdl '/' name], 'BackgroundColor', color);
end

function wire(mdl, src, dsts)
% Connect output port src ('Block/1') to each input port in dsts.
for k = 1:numel(dsts)
    add_line(mdl, src, dsts{k}, 'autorouting', 'smart');
end
end
