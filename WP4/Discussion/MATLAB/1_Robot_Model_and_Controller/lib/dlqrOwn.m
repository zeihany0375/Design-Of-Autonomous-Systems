function [K, S] = dlqrOwn(Ad, Bd, Q, R)
%DLQROWN Discrete LQR gain by Riccati iteration (no toolbox needed).
%   u = -K x minimises sum(x'Qx + u'Ru) for x(k+1) = Ad x + Bd u.
%   Iterates S <- Q + Ad'S(Ad - Bd K) until the relative change is below 1e-13.
S = Q;
for it = 1:200000
    K = (R + Bd'*S*Bd) \ (Bd'*S*Ad);
    Sn = Q + Ad'*S*(Ad - Bd*K);
    Sn = (Sn + Sn')/2;                         % keep S symmetric against round-off
    if norm(Sn - S, 'fro') <= 1e-13*norm(Sn, 'fro'), S = Sn; break; end
    S = Sn;
end
if it == 200000, error('dlqrOwn:noConvergence', 'Riccati iteration did not converge.'); end
K = (R + Bd'*S*Bd) \ (Bd'*S*Ad);
end
