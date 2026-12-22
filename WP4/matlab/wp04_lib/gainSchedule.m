function [vG, Kg] = gainSchedule(P)
%GAINSCHEDULE LQR gains at the scheduling speeds vG [m/s] (amrSim main-loop gain design).
%   Kg(:,:,i) is the 2x4 gain at vG(i): rows [V_R; V_L], columns [e_y e_psi e_v e_Omega],
%   units V/m, V/rad, V/(m/s), V/(rad/s). Weights are Bryson weights scaled by Ts.
vG = P.vG;
Q = diag(P.Qdiag)*P.Ts;  R = diag(P.Rdiag)*P.Ts;
Kg = zeros(2, 4, numel(vG));
for i = 1:numel(vG)
    [A, B] = linModel(P, vG(i));
    [Ad, Bd] = zohd(A, B, P.Ts);
    Kg(:,:,i) = dlqrOwn(Ad, Bd, Q, R);
end
end
