function path = buildPath(seg, ds)
%BUILDPATH Sample a path from segments (amrSim buildPath format).
%   seg = [x0 y0 psi0, type L p1 p2, type L p1 p2, ...] (m, m, rad, then one row of 4 per segment):
%     type 1 straight (L = length), 2 arc (p1 = curvature [1/m]), 3 clothoid (curvature p1 -> p2),
%     4 quintic lane change (L = length along the start heading, p1 = lateral shift [m], left +).
%   ds = sample spacing [m]. path has columns x, y, psi, kap [1/m], dkds [1/m^2], s [m].
%   Curvature and its derivative are analytic, so no noisy numerical derivatives are needed.
x0 = seg(1);  y0 = seg(2);  psi0 = seg(3);
rows = reshape(seg(4:end), 4, []).';
X = x0;  Y = y0;  PSI = psi0;  KAP = 0;  DK = 0;
for i = 1:size(rows, 1)
    typ = rows(i,1);  L = rows(i,2);  p1 = rows(i,3);  p2 = rows(i,4);
    n = max(1, ceil(L/ds - 1e-9));  h = L/n;  j = (1:n).';
    if typ == 4
        Xl = j*h;  xi = Xl/L;
        Yl = p1*(10*xi.^3 - 15*xi.^4 + 6*xi.^5);
        y1 = p1*(30*xi.^2 - 60*xi.^3 + 30*xi.^4)/L;
        y2 = p1*(60*xi - 180*xi.^2 + 120*xi.^3)/L^2;
        y3 = p1*(60 - 360*xi + 360*xi.^2)/L^3;
        q = 1 + y1.^2;
        xs = X(end) + Xl*cos(PSI(end)) - Yl*sin(PSI(end));
        ys = Y(end) + Xl*sin(PSI(end)) + Yl*cos(PSI(end));
        ps = PSI(end) + atan(y1);
        ks = y2./q.^1.5;
        dks = (y3.*q - 3*y1.*y2.^2)./q.^3;            % d(curvature)/ds, not /dx
    else
        if typ == 1, k0 = 0; c = 0; elseif typ == 2, k0 = p1; c = 0; else, k0 = p1; c = (p2 - p1)/L; end
        sj = j*h;  pa = PSI(end);
        ps = pa + k0*sj + c*sj.^2/2;
        pm = pa + k0*(sj - h/2) + c*(sj - h/2).^2/2;  % heading at the middle of each step
        xs = X(end) + cumsum(h*cos(pm));
        ys = Y(end) + cumsum(h*sin(pm));
        ks = k0 + c*sj;  dks = c*ones(n, 1);
    end
    X = [X; xs];  Y = [Y; ys];  PSI = [PSI; ps];  KAP = [KAP; ks];  DK = [DK; dks]; %#ok<AGROW>
end
path.x = X;  path.y = Y;  path.psi = PSI;  path.kap = KAP;  path.dkds = DK;
path.s = [0; cumsum(hypot(diff(X), diff(Y)))];
end
