function varargout = wp04_slBlocks(action, varargin)
%WP04_SLBLOCKS State holder for the Simulink model AMR_RobotModel (called by its MATLAB Function blocks).
%   The blocks call the same wp04_lib stages as wp04_sim / controllerStep, in the same order:
%     wp04_slBlocks('reset', task, opt, P)               model InitFcn (P from RobotParameters.mlx)
%     cam = wp04_slBlocks('camera', t, X)                1 ms: latest frame [t_capture; y_rel; psi]
%     [Xp, ok] = wp04_slBlocks('predict', t, cam, enc, X)  10 ms: LiDAR rule + c1Predict
%     [ref, e] = wp04_slBlocks('reference', t, Xp, ok)   c1Reference
%     U = wp04_slBlocks('ff', ref, ok)                   feed-forward voltages
%     U = wp04_slBlocks('lqr', ref, e, ok)               scheduled LQR: -K(v_ref) e
%     [U, sat] = wp04_slBlocks('protect', t, U, Xp, ref, ok)  c1Protect (protection, end stop)
%   The robot itself is the Simscape Multibody part of the model, not this file.
%   cam(1) = -1 means "no frame delivered yet"; ok = 0 means "output zero volts".
persistent C P S R cfg opt mode frame jCam
switch action
    case 'reset'
        opt = varargin{2};
        P = varargin{3};
        S = scenarioDef(varargin{1}, P.b);  R = [];  mode = 'WAIT';  frame = [-1; 0; 0];  jCam = 0;
        cfg = struct('T_act', opt.act_delay, 'cam_timeout_dr', 0.3, 'cam_timeout_stop', 0.6, 'ds', 0.005);
        C = controllerInit(P, S.segs, S.lanes);
        varargout = {P, S};
    case 'camera'
        [t, X] = varargin{:};  ms = round(1000*t);
        if ms == round(1000*jCam/opt.cam_rate)                       % frame j captured now
            [~, i] = min(abs(S.lanes - X(2)));  frame = [ms/1000; X(2) - S.lanes(i); X(3)];
            jCam = jCam + 1;
        end
        varargout = {frame};
    case 'predict'
        [t, cam, enc, X] = varargin{:};  ms = round(1000*t);
        if t >= opt.enc_delay - 1e-9                                 % sample taken enc_delay ago
            C.enc = [C.enc; t - opt.enc_delay, enc(1), enc(2)];  C.enc = C.enc(C.enc(:,1) >= t - 1.0, :);
        end
        if cam(1) >= 0, C.cam = [cam(1), cam(2), cam(3), 0]; end
        if S.task == 2 && mod(ms, round(1000*S.lidar.period)) == 0   % LiDAR rule every 100 ms
            est = S.start;  if ~isempty(C.Xp_last), est = C.Xp_last(1:3); end
            [R, segs] = laneChangeRule(R, lidarDetect(X(:), est, S, R), est(1), S);
            if ~isempty(segs), C.pendingSegs = segs; end
        end
        [C, Xp, ok, mode] = c1Predict(C, t, P, cfg);
        if ~ok, C = c1LogCommand(C, t, [0; 0]); Xp = zeros(1, 5); end
        varargout = {Xp(:), double(ok)};
    case 'reference'
        [t, Xp, ok] = varargin{:};  ref = zeros(4, 1);  e = zeros(4, 1);
        if ok, [C, r, ee, mode] = c1Reference(C, t, P, Xp(:).', mode); ref = r(:); e = ee(:); end
        varargout = {ref, e};
    case 'ff'
        [ref, ok] = varargin{:};  U = zeros(2, 1);
        if ok, U = feedforward(P, ref(1), ref(2), ref(3), ref(4)); end
        varargout = {U(:)};
    case 'lqr'
        [ref, e, ok] = varargin{:};  U = zeros(2, 1);
        if ok, U = -interpK(C.vG, C.Kg, ref(1))*e(:); end
        varargout = {U(:)};
    case 'protect'
        [t, U, Xp, ref, ok] = varargin{:};  sat = 0;
        if ok, [C, U, s, mode] = c1Protect(C, t, P, U(:), Xp(:).', ref(:).', mode); sat = double(s); end
        varargout = {U(:), sat};
    case 'state'
        varargout = {C, R};
end
end
