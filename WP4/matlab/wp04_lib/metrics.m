function M = metrics(log, S, P)
%METRICS Run results (amrSim metrics), over the race: start until the finish line (x = 10 m).
%   Errors use the TRUE pose against the path. Output fields: T_finish [s], ey_rms_mm, ey_peak_mm,
%   epsi_rms_deg, epsi_peak_deg, contacts, collisions, sat_time_s, I_peak_A, I_rms_A.
M.T_finish = log.T_finish;
race = log.t <= log.T_finish + 1e-9;
if isnan(log.T_finish), race = true(size(log.t)); end
ey = log.e_true(race, 1);  ep = log.e_true(race, 2);  I = log.I(race, :);
M.ey_rms_mm = 1e3*sqrt(mean(ey.^2));      M.ey_peak_mm = 1e3*max(abs(ey));
M.epsi_rms_deg = rad2deg(sqrt(mean(ep.^2)));  M.epsi_peak_deg = rad2deg(max(abs(ep)));
[M.contacts, M.collisions] = footprintChecks(log.X(race, 1:3), S);
M.sat_time_s = P.Ts*nnz(log.sat(race));
M.I_peak_A = max(abs(I(:)));  M.I_rms_A = sqrt(mean(I(:).^2));
end
