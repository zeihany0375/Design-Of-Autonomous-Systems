function [C, out] = controllerStep(C, t, P, cfg)
%CONTROLLERSTEP One 10 ms step of controller C1 (MATLAB twin of amr_control/core.py).
%   c1Predict (latency compensator) -> c1Reference (nearest point, errors) -> lqrLaw (FF - K(v_r) e)
%   -> c1Protect (protection, end stop). The Simulink model AMR_C1 calls the same four stages.
%   C   = controller state (see controllerInit). t = time now [s].
%   cfg = timing: T_act [s], cam_timeout_dr [s], cam_timeout_stop [s], ds [m].
%   out = struct with U [V], sat, Xp, e, ref, idx, cam_age [s], mode.
out = struct('U', [0;0], 'sat', false, 'Xp', nan(1,5), 'e', nan(1,4), 'ref', nan(1,4), ...
             'idx', C.idx, 'cam_age', NaN, 'mode', 'WAIT');
[C, Xp, ok, out.mode, out.cam_age] = c1Predict(C, t, P, cfg);
if ~ok, C = c1LogCommand(C, t, out.U); out.idx = C.idx; return; end
if ~cfg.compensate                                   % comparison only: use the measurements as they arrive (old)
    Xp = [C.anchor(2:4), C.enc(end, 2:3)];
end
[C, ref, e, mode] = c1Reference(C, t, P, Xp, out.mode);
if cfg.scheduled, K = interpK(C.vG, C.Kg, ref(1)); else, K = C.Kfix; end   % comparison only: one fixed gain
U = -K*e(:);
if cfg.useFF, U = U + feedforward(P, ref(1), ref(2), ref(3), ref(4)); end
[C, U, sat, mode] = c1Protect(C, t, P, U, Xp, ref, mode);
out.U = U;  out.sat = sat;  out.Xp = Xp;  out.e = e;  out.ref = ref;  out.idx = C.idx;  out.mode = mode;
end
