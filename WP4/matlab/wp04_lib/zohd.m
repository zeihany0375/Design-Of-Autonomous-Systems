function [Ad, Bd] = zohd(A, B, Ts)
%ZOHD Zero-order-hold discretisation of x' = A x + B u with sample time Ts [s].
%   Uses the block matrix exponential expm([A B; 0 0] Ts) = [Ad Bd; 0 I] (same as c2d 'zoh').
nx = size(A, 1);  nu = size(B, 2);
M = expm([A B; zeros(nu, nx + nu)]*Ts);
Ad = M(1:nx, 1:nx);
Bd = M(1:nx, nx+1:end);
end
