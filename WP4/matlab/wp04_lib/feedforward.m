function V = feedforward(P, v, a, Om, al)
% Inverse dynamics: voltages that produce v, a, Omega, dOmega/dt on the nominal model
% Inputs v [m/s], a [m/s^2], Om [rad/s], al [rad/s^2]; output V = [V_R; V_L] [V].
% Verbatim copy of ControllerTest.m / amrSim feedforward().
w = [v + P.b*Om/2; v - P.b*Om/2]/P.r;
S = P.r*(P.m_eq*a - P.m*P.d*Om^2);
D = 2*P.r/P.b*(P.J_eq*al + P.m*P.d*v*Om);
M = [S + D; S - D]/2 + P.Trr*tanh(w/0.5);                % required motor output torque
V = P.Ra*(M/P.kt + P.Inl*tanh(w/0.5)) + P.ke*w;
end
