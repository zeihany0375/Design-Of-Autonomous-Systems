function [idx, ref, e] = pathReference(path, v, dvds, idx, X)
%PATHREFERENCE Nearest path point, reference and tracking errors (amrSim main loop).
%   Searches samples idx-30 .. idx+150 for the point nearest to X = [x y psi v Om].
%   Speed and acceleration are taken 2 samples ahead (1 cm), so the robot starts from rest.
%   ref = [v_r a_r Om_r al_r] (m/s, m/s^2, rad/s, rad/s^2); e = [e_y e_psi e_v e_Om].
n = numel(path.x);
win = max(1, idx-30):min(n, idx+150);
[~, j] = min((path.x(win) - X(1)).^2 + (path.y(win) - X(2)).^2);  idx = win(j);
jv = min(idx + 2, n);
psi_r = path.psi(idx);  kap = path.kap(idx);  v_r = v(jv);
a_r = v_r*dvds(jv);  Om_r = v_r*kap;  al_r = a_r*kap + v_r^2*path.dkds(idx);
ref = [v_r a_r Om_r al_r];
e_y   = -sin(psi_r)*(X(1) - path.x(idx)) + cos(psi_r)*(X(2) - path.y(idx));
e_psi = atan2(sin(X(3) - psi_r), cos(X(3) - psi_r));
e = [e_y, e_psi, X(4) - v_r, X(5) - Om_r];
end
