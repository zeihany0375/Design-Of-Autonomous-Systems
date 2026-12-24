function E = ekfStep(E, odo, cam, lanes, L)
%EKFSTEP Extended Kalman filter, one 10 ms step. It never sees the true position.
%   odo = new samples [t v Omega_gyro; ...], cam = newest picture [t_capture y_rel psi_rel] or [].
%   1) PREDICT from the last picture to the capture time of the new one, with encoders and gyro - offset.
%   2) CORRECT there with the picture, z = [lane centre + y_rel; psi_rel]. Each picture is used once.
%   3) REPLAY the samples since the capture time, which gives the state now (s_now, Pc_now).
%   E.cam = filtered pose at the capture time, in camera form [t y_rel psi 0]. The latency compensator
%   starts from it instead of the raw picture and does its own replay, so the delay is counted once.
F = L.filter;
E.odo = [E.odo; odo(odo(:,1) > E.t, :)];
if ~isempty(odo), E.t_odo = odo(end, 1); end
if ~isempty(cam) && cam(1) > E.stamp && cam(1) <= E.t_odo + 1e-9
    E.stamp = cam(1);
    [E.s, E.Pc, E.t, E.odo] = drive(E.s, E.Pc, E.t, E.odo, cam(1), F);
    [E, ok] = correct(E, cam, lanes, F);
    if ok
        [~, i] = min(abs(lanes - E.s(2)));
        E.cam = [cam(1), E.s(2) - lanes(i), E.s(3), 0];
    end
end
[E.s_now, E.Pc_now] = drive(E.s, E.Pc, E.t, E.odo, inf, F);
end

function [s, Pc, t, odo] = drive(s, Pc, t, odo, t_end, F)
% Predict step by step up to t_end. A sample covers the time that ends at its stamp, so a picture
% taken between two samples uses only a part of the sample.
for i = 1:size(odo, 1)
    te = min(odo(i,1), t_end);
    if te > t, [s, Pc] = predict(s, Pc, odo(i,2), odo(i,3), te - t, F); t = te; end
end
if isfinite(t_end), odo = odo(odo(:,1) > t_end + 1e-12, :); end
end

function [s, Pc] = predict(s, Pc, v, Om, h, F)
% Motion model: drive v*h along the middle heading, turn by (gyro - offset)*h.
D = v*h;  turn = (Om - s(4))*h;  c = cos(s(3) + turn/2);  sn = sin(s(3) + turn/2);
s = s + [D*c; D*sn; turn; 0];
A = eye(4);                                                  % derivative of the motion model
A(1:2, 3) = [-D*sn; D*c];  A(1:2, 4) = -A(1:2, 3)*h/2;  A(3, 4) = -h;
Rot = [c -sn; sn c];  Q = zeros(4);                          % added uncertainty: distance and time
Q(1:2, 1:2) = Rot*diag([F.distance_noise, F.slip_noise])*abs(D)*Rot.';
Q(3, 3) = F.heading_noise*abs(D) + F.heading_drift*h;
Q(4, 4) = F.bias_drift*h;
Pc = A*Pc*A.' + Q;
end

function [E, ok] = correct(E, cam, lanes, F)
% Kalman correction. H has no x column: straight tape looks the same everywhere, so x is not corrected.
[~, j] = min(abs(lanes + cam(2) - E.s(2)));                  % the lane that fits the prediction best
H = [0 1 0 0; 0 0 1 0];  R = diag(F.cam_sigma.^2);
nu = [lanes(j) + cam(2); cam(3)] - H*E.s;                    % picture minus prediction
S = H*E.Pc*H.' + R;
ok = nu.'*(S\nu) <= F.gate;
if ok
    K = E.Pc*H.'/S;                                          % gain: 0 = trust prediction, 1 = trust camera
    E.s = E.s + K*nu;
    B = eye(4) - K*H;  E.Pc = B*E.Pc*B.' + K*R*K.';          % Joseph form, stays symmetric and positive
    E.accepted = E.accepted + 1;  E.in_a_row = 0;
else
    E.rejected = E.rejected + 1;  E.in_a_row = E.in_a_row + 1;
    if E.in_a_row >= F.recover_after                         % camera keeps disagreeing: open up
        E.Pc = E.Pc + diag([0 0.05^2 0.1^2 0]);  E.in_a_row = 0;
    end
end
end
