function [v, dvds] = profileGen(path, P, i0, v0)
%PROFILEGEN Velocity profile along the path (amrSim profileGen).
%   v_lim = min(v_max, r w_max/(1 + b|kap|/2), sqrt(a_lat/|kap|)); forward pass from sample i0
%   with speed v0 [m/s] and acceleration <= min(a_max, 0.9 x motor limit at the current speed);
%   backward pass with a_max; v = 0 at the path end. dvds [1/s] by central differences.
x = path.x;  n = numel(x);  ds = diff(path.s);
vlim = min([P.v_max*ones(n,1), P.r*P.w_max./(1 + P.b*abs(path.kap)/2), sqrt(P.a_lat./max(abs(path.kap), 1e-9))], [], 2);
v = vlim;  v(i0) = v0;  v(end) = 0;
for i = i0:n-1                                                            % forward pass
    a_motor = 2*(P.kt*((P.Vbat - P.ke*v(i)/P.r)/P.Ra - P.Inl) - P.Trr)/(P.r*P.m_eq);
    v(i+1) = min(v(i+1), sqrt(v(i)^2 + 2*max(min(P.a_max, 0.9*a_motor), 0.05)*ds(i)));
end
for i = n-1:-1:i0, v(i) = min(v(i), sqrt(v(i+1)^2 + 2*P.a_max*ds(i))); end  % backward pass
v(1:i0-1) = v(i0);                                                        % behind the robot: unused
dvds = zeros(n, 1);
dvds(2:n-1) = (v(3:n) - v(1:n-2))./(path.s(3:n) - path.s(1:n-2));
dvds(1) = (v(2) - v(1))/(path.s(2) - path.s(1));
dvds(n) = (v(n) - v(n-1))/(path.s(n) - path.s(n-1));
end
