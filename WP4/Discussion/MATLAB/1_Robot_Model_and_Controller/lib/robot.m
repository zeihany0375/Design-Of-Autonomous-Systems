function Xd = robot(X, U, P)
% Differential-drive dynamics (WP02 Newton-Euler about the axle midpoint, COM offset d)
% X = [x y psi v Omega phiR phiL] (m, rad, m/s, rad/s, rad), U = [V_R; V_L] [V].
% Verbatim copy of ControllerTest.m / amrSim robot().
v = X(4);  Om = X(5);
w = [v + P.b*Om/2; v - P.b*Om/2]/P.r;                    % wheel speeds [rad/s]
M = P.kt*((U - P.ke*w)/P.Ra - P.Inl*tanh(w/0.5)) - P.Trr*tanh(w/0.5);  % motor output - rolling resistance
vd  = ((M(1) + M(2))/P.r + P.m*P.d*Om^2)/P.m_eq;
Omd = (P.b/(2*P.r)*(M(1) - M(2)) - P.m*P.d*v*Om)/P.J_eq;
Xd = [v*cos(X(3)); v*sin(X(3)); Om; vd; Omd; w];
end
