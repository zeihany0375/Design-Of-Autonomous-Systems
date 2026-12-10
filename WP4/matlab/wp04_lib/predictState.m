function [Xp, poseEnc] = predictState(cam, enc, cmd, P, t_now, T_act)
%PREDICTSTATE Latency compensator (amrSim predictState). No ground truth is used.
%   1) Start from the camera pose cam = [t_c x_c y_c psi_c] at its own capture time t_c [s].
%   2) Dead-reckon to the newest encoder/IMU sample with the buffered samples enc = [t v Om; ...]
%      (each sample covers the interval that ends at its time), using the midpoint heading.
%   3) Euler-integrate the nominal model robot() through the actuation delay T_act [s] with the
%      voltage commands already sent, cmd = [t_issue V_R V_L; ...].
%   Xp = predicted [x y psi v Om] at t_now + T_act, when the new command starts to act.
%   poseEnc = [t x y psi] after step 2 (stored as pose history by the caller).
pose = cam(2:4);  t = cam(1);
for i = find(enc(:,1) > t + 1e-12).'
    h = enc(i,1) - t;
    psi_mid = pose(3) + enc(i,3)*h/2;
    pose = pose + [enc(i,2)*cos(psi_mid)*h, enc(i,2)*sin(psi_mid)*h, enc(i,3)*h];
    t = enc(i,1);
end
poseEnc = [t pose];
X = [pose(:); enc(end,2); enc(end,3); 0; 0];
t_end = t_now + T_act;
while t_end - t > 1e-9
    h = min(P.Ts, t_end - t);
    X = X + h*robot(X, appliedCommand(cmd, t, T_act), P);
    t = t + h;
end
Xp = X(1:5).';
end
