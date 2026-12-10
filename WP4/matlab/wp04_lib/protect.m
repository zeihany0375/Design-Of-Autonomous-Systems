function [U, sat] = protect(U, w, P)
%PROTECT Actuator protection (amrSim protect).
%   1) Steering priority: if a wheel needs more than V_bat, shift BOTH voltages by the excess,
%      so the steering difference V_R - V_L is kept and only speed is given up.
%   2) Clamp to +-V_bat.  3) Current band: keep |(U - k_e w)/R_a| <= I_stall (driver limit).
%   U = [V_R; V_L] [V], w = [w_R; w_L] wheel speeds [rad/s]. sat = true if U was changed.
U0 = U;
if max(U) > P.Vbat,  U = U - (max(U) - P.Vbat);  end
if min(U) < -P.Vbat, U = U + (-P.Vbat - min(U)); end
U = min(max(U, -P.Vbat), P.Vbat);
U = min(max(U, P.ke*w - P.Ra*P.I_stall), P.ke*w + P.Ra*P.I_stall);
sat = any(abs(U - U0) > 1e-9);
end
