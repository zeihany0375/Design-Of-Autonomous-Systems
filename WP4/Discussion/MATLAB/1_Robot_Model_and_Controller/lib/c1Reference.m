function [C, ref, e, mode] = c1Reference(C, t, P, Xp, mode)
%C1REFERENCE Stage 2 of controller C1: reference at the nearest path point, errors, controlled stop.
%   ref = [v_r a_r Om_r al_r], e = [e_y e_psi e_v e_Om]. During a controlled stop the speed
%   reference falls at a_max/2 from the last reference speed.
[C.idx, ref, e] = pathReference(C.path, C.v, C.dvds, C.idx, Xp);
if C.stopping
    a_s = P.a_max/2;  v_r = max(0, C.stop_v0 - a_s*(t - C.stop_t0));
    a_r = -a_s*(v_r > 0);  kap = C.path.kap(C.idx);
    ref = [v_r, a_r, v_r*kap, a_r*kap + v_r^2*C.path.dkds(C.idx)];
    e(3) = Xp(4) - ref(1);  e(4) = Xp(5) - ref(3);
    mode = 'STOPPING';
end
end
