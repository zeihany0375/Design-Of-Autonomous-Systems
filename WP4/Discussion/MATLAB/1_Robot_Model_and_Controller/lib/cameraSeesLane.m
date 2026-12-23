function [seen, old] = cameraSeesLane(y, lanes, old, L)
%CAMERASEESLANE Does this picture show a lane? y = true sideways position [m] (sensor simulation only).
%   old = number of the lane the robot was in last. While it leaves that lane, between loss_from and
%   loss_to from its centre, the camera finds no lane and there is no new measurement.
d = abs(y - lanes(old));
seen = ~(L.camera_loss && d >= L.noise.loss_from && d <= L.noise.loss_to);
[near, i] = min(abs(y - lanes));
if near < L.noise.loss_from, old = i; end
end
