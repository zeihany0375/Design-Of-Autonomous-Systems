function [A, B] = linModel(P, v)
% Linearised error dynamics on a straight path at speed v
% e = [e_y e_psi e_v e_Omega] (m, rad, m/s, rad/s), u = [V_R V_L] [V]; v [m/s].
% Verbatim copy of ControllerTest.m / amrSim linModel().
c = 2*P.kt*P.ke/P.Ra;                                    % back-EMF damping (both wheels)
A = [0 v 0 0;  0 0 0 1;  0 0 -c/(P.r^2*P.m_eq) 0;  0 0 0 -(c*(P.b/(2*P.r))^2 + P.m*P.d*v)/P.J_eq];
bv = P.kt/(P.Ra*P.r*P.m_eq);  bo = P.b*P.kt/(2*P.r*P.Ra*P.J_eq);
B = [0 0; 0 0; bv bv; bo -bo];
end
