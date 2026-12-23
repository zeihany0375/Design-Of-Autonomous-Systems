function N = sensorNoise(L)
%SENSORNOISE Errors of every sensor sample of one run, drawn in advance from the seed.
%   Sample k always gets the same error, so runs with and without the filter see the same noise.
%   N.enc = factor on the encoder speed, N.gyro = error added to the turn rate [rad/s] (offset + noise),
%   N.cam = error added to [y_rel psi_rel] of picture k [m rad]. All neutral when L.sensor_errors is off.
n = 6000;                                                    % 60 s at 100 Hz
N = struct('enc', ones(n, 1), 'gyro', zeros(n, 1), 'cam', zeros(n, 2));
if ~L.sensor_errors, return; end
s = RandStream('mt19937ar', 'Seed', L.seed);  q = L.noise;
N.enc  = 1 + q.enc_sigma*randn(s, n, 1);
N.gyro = q.gyro_offset + q.gyro_sigma*randn(s, n, 1);
N.cam  = randn(s, n, 2).*[q.cam_y_sigma, q.cam_psi_sigma];
end
