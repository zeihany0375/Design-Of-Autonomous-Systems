function E = ekfInit(start, L)
%EKFINIT Kalman filter at the start line. start = [x y psi] where the robot is placed.
%   State s = [x; y; psi; gyro offset], covariance Pc (its uncertainty), both valid at time t [s].
%   t is the time of the last picture. odo keeps the encoder and gyro samples [t v Omega] after it.
E = struct('t', 0, 's', [start(:); 0], 'Pc', diag(L.filter.start_sigma.^2), 'odo', zeros(0, 3), 't_odo', -1, ...
           'stamp', -1, 'cam', [], 's_now', [start(:); 0], 'Pc_now', diag(L.filter.start_sigma.^2), ...
           'accepted', 0, 'rejected', 0, 'in_a_row', 0);
end
