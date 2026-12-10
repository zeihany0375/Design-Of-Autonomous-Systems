function [C, U, sat, mode] = c1Protect(C, t, P, U, Xp, ref, mode)
%C1PROTECT Stage 4 of controller C1: actuator protection, stop at the path end, command log.
%   U [V] from lqrLaw -> protect (wheel speeds from the prediction) -> zero when stopped at the end.
w = [Xp(4) + P.b*Xp(5)/2; Xp(4) - P.b*Xp(5)/2]/P.r;
[U, sat] = protect(U, w, P);
n = numel(C.path.x);
if (C.idx >= n - 3 || (C.stopping && ref(1) == 0)) && abs(Xp(4)) < 0.01
    C.done = true;  U = [0; 0];  sat = false;  mode = 'DONE';
end
C.v_r_last = ref(1);  C.Xp_last = Xp;
C = c1LogCommand(C, t, U);
end
