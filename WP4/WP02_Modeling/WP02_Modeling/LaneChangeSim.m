function varargout = LaneChangeSim(mode, Pin)
%LANECHANGESIM  Task 2 simulation: smooth lane changes around the two obstacles,
%   with a 3D animation of the robot and graphs that follow the animation.
%
%   LaneChangeSim               opens the GUI (MATLAB; also runs in Octave)
%   R = LaneChangeSim('run')    simulates both strategies and prints the results
%   R = LaneChangeSim('run', P) same, with a modified parameter struct
%
%   Uses Parameter.m and the same dynamic equations as RobotModel.m. Those
%   functions are copied unchanged at the end of this file - keep them in sync.
%
%   FRAME: A = rear-axle midpoint, x along the track, y to the left, z up.
%   Right lane centre y = -0.20 m, left lane centre y = +0.20 m.
%
%   LANE-CHANGE PATH (followed by A)
%     y(x) = y0 + dy*q(s),   q(s) = 10 s^3 - 15 s^4 + 6 s^5,   s = (x - xs)/X
%     dy = +-0.40 m (one lane), X = xe - xs (lane-change length)
%     heading    th_p = atan(y'),            y'  = dy*(30 s^2 - 60 s^3 + 30 s^4)/X
%     curvature  k = y''/(1 + y'^2)^(3/2),   y'' = dy*(60 s - 180 s^2 + 120 s^3)/X^2
%     It starts and ends straight with zero curvature, so the wheel speeds never
%     jump. Peak heading = atan(1.875 dy/X); peak curvature ~ 5.77 dy/X^2.
%   SPEED ALONG THE PATH
%     outer wheel  v (1 + 1.3 b|k|/2) <= v_top  (30 % headroom on the turning part for corrections)
%     grip         v |k| <= 0.9 w_max(v)        (steady turn: friction circles,
%                                                 3 wheel loads, COM-offset terms)
%     yaw accel    v^2 |dk/ds| <= alpha/2
%     then the acceleration / braking limits (forward and backward pass)
%   STRATEGIES
%     early: start as soon as the LiDAR confirms the obstacle (P.sensor.lidarRange)
%            -> longest, gentlest curve
%     late : start only when the obstacle is P.lane.lateTrigger away -> short, sharp
%     Both finish P.lane.margin before the obstacle (robot front). The return lane
%     change starts once the robot rear is P.lane.margin past obstacle 1.
%   PATH FOLLOWER (only so the dynamic model can follow the path; not WP04)
%     w_cmd = v k_p - kY v e_y - kTh sin(e_th),   v_cmd = planned speed

if nargin < 1, mode = 'gui'; end
switch lower(mode)
    case 'gui'
        fig = buildGUI();
        if nargout, varargout{1} = fig; end
    case 'run'
        if nargin > 1 && ~isempty(Pin), P = Pin; else, P = Parameter(); end
        R = runBoth(P);
        printSummary(R);
        if nargout, varargout{1} = R; end
    otherwise
        error('LaneChangeSim: use LaneChangeSim or LaneChangeSim(''run'').');
end
end

%% =====================================================================
%  SIMULATION
%  =====================================================================
function R = runBoth(P)
D = derived(P);
L = limits(P, D);
R.P = P;  R.D = D;  R.L = L;
R.W = omegaTable(P, L);
R.early = evaluateRun(P, L, simulateRun(P, D, L, R.W, 'early'));
R.late  = evaluateRun(P, L, simulateRun(P, D, L, R.W, 'late'));
end

function W = omegaTable(P, L)
% Largest steady yaw rate at each speed (grip, three wheel loads, COM offset).
W.v = linspace(0, L.v_top, 41);
W.w = zeros(size(W.v));
d = P.L1;  b = P.b;
for i = 1:numel(W.v)
    v = W.v(i);  lo = 0;  hi = 60;
    for k = 1:50
        w = (lo + hi)/2;
        Fx = P.m*d*(-w^2/2 + [1, -1]*v*w/b);
        if rollingContact(P, -d*w^2, v*w, Fx), lo = w; else, hi = w; end
    end
    W.w(i) = lo;
end
end

function [y, yp, ypp] = pathY(segs, y0, x)
% Lane-centre path: straight lines joined by quintic lane changes.
y = y0*ones(size(x));  yp = zeros(size(x));  ypp = zeros(size(x));
for i = 1:size(segs, 1)
    xs = segs(i,1);  xe = segs(i,2);  ya = segs(i,3);  dy = segs(i,4) - ya;  X = xe - xs;
    after = x > xe;
    y(after) = segs(i,4);  yp(after) = 0;  ypp(after) = 0;
    in = x >= xs & x <= xe;
    s = (x(in) - xs)/X;
    y(in)   = ya + dy*(10*s.^3 - 15*s.^4 + 6*s.^5);
    yp(in)  = dy*(30*s.^2 - 60*s.^3 + 30*s.^4)/X;
    ypp(in) = dy*(60*s - 180*s.^2 + 120*s.^3)/X^2;
end
end

function v = curveSpeed(P, L, W, kap, dkds)
v = L.v_top*ones(size(kap));
alphaLim = 0.5*L.alpha;
for i = 1:numel(kap)
    k = abs(kap(i));  dk = abs(dkds(i));
    if k < 1e-6 && dk < 1e-6, continue; end
    lo = 0;  hi = L.v_top;
    for it = 1:40
        vm = (lo + hi)/2;
        if vm*(1 + 1.3*P.b*k/2) <= L.v_top && vm*k <= 0.9*interp1(W.v, W.w, vm) && vm^2*dk <= alphaLim
            lo = vm;
        else
            hi = vm;
        end
    end
    v(i) = lo;
end
end

function PL = buildPlan(P, L, W, segs, y0, x0, v0)
PL.dx = 0.01;
x = (x0:PL.dx:P.track.length + 0.6)';
[y, yp, ypp] = pathY(segs, y0, x);
kap = ypp./(1 + yp.^2).^1.5;
s = [0; cumsum(sqrt(diff(x).^2 + diff(y).^2))];
dk = gradient(kap)./max(gradient(s), eps);
vlim = curveSpeed(P, L, W, kap, dk);
% accel/brake passes; grip used by the curve leaves less for braking/accelerating
latUse = @(vv, kk) min(1, vv*abs(kk)/max(interp1(W.v, W.w, min(vv, W.v(end))), eps));
v = vlim;  v(1) = v0;
for i = 2:numel(x)
    a = L.a_accCmd*sqrt(max(0.05, 1 - latUse(v(i-1), kap(i-1))^2));
    v(i) = min(vlim(i), sqrt(v(i-1)^2 + 2*a*(s(i) - s(i-1))));
end
for i = numel(x)-1:-1:1
    a = L.a_plan*sqrt(max(0.05, 1 - latUse(v(i+1), kap(i+1))^2));
    v(i) = min(v(i), sqrt(v(i+1)^2 + 2*a*(s(i+1) - s(i))));
end
PL.x = x;  PL.y = y;  PL.th = atan(yp);  PL.kap = kap;  PL.v = v;  PL.vlim = vlim;  PL.s = s;
end

function S = simulateRun(P, D, L, W, strategy)
r = P.r;  b = P.b;
dt = P.sim.dt;  n = ceil(P.sim.tMax/dt);
lane = P.track.laneWidth/2;  y0 = -lane;
nObs = numel(P.track.obsX);
obsY = -lane*(-1).^(0:nObs-1);                 % obstacle 1 right lane, 2 left lane, ...
trig = P.sensor.lidarRange;
if strcmpi(strategy, 'late'), trig = min(trig, P.lane.lateTrigger); end
segs = zeros(0, 4);
PL = buildPlan(P, L, W, segs, y0, 0, 0);
Kp = 0.15*min(D.A + D.B, D.A - D.B)/dt;        % wheel-speed loop (softer than RobotModel's 0.3)
kY = 60;  kTh = 10;
x = 0;  y = y0;  th = 0;  wheels = [0, 0];  phi = [0, 0];  v = 0;  thd = 0;
vRef = 0;  wRef = 0;
fL = P.sensor.rates(end);  tScan = 0;
hits = zeros(1, nObs);  tKnown = inf(1, nObs);  planned = false(1, nObs);
S.events = repmat(struct('tDet', NaN, 'dist', NaN, 'xDet', NaN, 'vDet', NaN, 'tPlan', NaN), 1, nObs);
S.warn = {};
nm = {'t','x','y','th','v','thd','wR','wL','phiR','phiL','MR','ML','NRight','NLeft','NF', ...
      'gripR','gripL','vref','yref','thref','ey','aX','aY'};
Lg = zeros(n, numel(nm));
S.T = NaN;
for k = 1:n
    t = (k-1)*dt;
    % ---------- LiDAR: one scan every 1/rate, confirm, then processing delay ----------
    if t >= tScan - 1e-12
        tScan = tScan + 1/fL;
        lx = x + P.sensor.lidarX*cos(th);  ly = y + P.sensor.lidarX*sin(th);
        for i = 1:nObs
            if isfinite(tKnown(i)), continue; end
            ox = P.track.obsX(i);
            dist = rectDistance(lx, ly, ox, ox + P.track.obsDepth, ...
                                obsY(i) - P.track.obsWidth/2, obsY(i) + P.track.obsWidth/2);
            if dist <= trig && ox > x, hits(i) = hits(i) + 1; else, hits(i) = 0; end
            if hits(i) >= P.sensor.lidarConfirm
                tKnown(i) = t + P.sensor.lidarDelay;
                S.events(i).tDet = t;  S.events(i).dist = dist;
                S.events(i).xDet = x;  S.events(i).vDet = v;
            end
        end
    end
    % ---------- plan the lane change for each confirmed obstacle, in order ----------
    for i = 1:nObs
        if ~planned(i) && t >= tKnown(i) && (i == 1 || planned(i-1))
            yFrom = y0;  if ~isempty(segs), yFrom = segs(end, 4); end
            xs = x;
            if i > 1
                xs = max([xs, P.track.obsX(i-1) + P.track.obsDepth + P.body.rearOverhang + P.lane.margin, ...
                          segs(end, 2)]);
            end
            xe = P.track.obsX(i) - P.body.front - P.lane.margin;
            if xe - xs < 0.10
                S.warn{end+1} = sprintf('Obstacle %d: only %.2f m left for the lane change.', i, xe - xs);
                xe = xs + 0.10;
            end
            segs(end+1, :) = [xs, xe, yFrom, -obsY(i)]; %#ok<AGROW>
            planned(i) = true;
            S.events(i).tPlan = t;
            PL = buildPlan(P, L, W, segs, y0, x, v);
        end
    end
    % ---------- path follower ----------
    j = min(max(floor((x - PL.x(1))/PL.dx) + 1, 1), numel(PL.x) - 1);
    f = min(max((x - PL.x(j))/PL.dx, 0), 1);
    yr  = PL.y(j)   + f*(PL.y(j+1)   - PL.y(j));
    thr = PL.th(j)  + f*(PL.th(j+1)  - PL.th(j));
    kr  = PL.kap(j) + f*(PL.kap(j+1) - PL.kap(j));
    jv  = min(j + 5, numel(PL.v));                % read the planned speed 5 cm ahead
    vr  = PL.v(jv);
    ey  = (y - yr)*cos(thr);
    eth = atan2(sin(th - thr), cos(th - thr));
    vS = vr;
    wS = v*kr - kY*max(v, 0.05)*ey - kTh*sin(eth);
    if vS > vRef, vRef = min(vS, vRef + L.a_accCmd*dt); else, vRef = vS; end
    if abs(wS) > abs(wRef), wRef = sign(wS)*min(abs(wS), abs(wRef) + L.alpha*dt); else, wRef = wS; end
    % keep turning: if the outer wheel would exceed its top speed, give up forward speed first
    vRef = min(vRef, L.v_top - abs(wRef)*b/2);
    % ---------- wheel speed control -> torque -> dynamics (RobotModel equations) ----------
    wheelRef = (vRef + wRef*b/2*[1, -1])/r;
    St = tractionStep(P, D, wheels, v, thd, Kp*(wheelRef - wheels));
    wheels = wheels + dt*St.wheelAccel;
    phi = phi + dt*wheels;
    v   = r*sum(wheels)/2;
    thd = r*(wheels(1) - wheels(2))/b;
    xPrev = x;
    x = x + v*cos(th)*dt;  y = y + v*sin(th)*dt;  th = th + thd*dt;
    grip = hypot(St.Fx, St.Fy)./max(P.mu*St.N(1:2), eps(P.m*P.g));
    Lg(k,:) = [t+dt, x, y, th, v, thd, wheels, phi, St.torque, St.N, grip, vr, yr, thr, ey, St.aX, St.aY];
    if x >= P.track.length && all(planned)
        S.T = t + dt*(P.track.length - xPrev)/max(x - xPrev, eps);
        break
    end
end
Lg = Lg(1:k, :);
for i = 1:numel(nm), S.log.(nm{i}) = Lg(:, i); end
S.segs = segs;  S.strategy = strategy;  S.trig = trig;  S.obsY = obsY;  S.y0 = y0;
S.plan = PL;
end

function d = rectDistance(px, py, x1, x2, y1, y2)
d = hypot(max([x1 - px, 0, px - x2]), max([y1 - py, 0, py - y2]));
end

%% =====================================================================
%  EVALUATION
%  =====================================================================
function S = evaluateRun(P, L, S)
Lg = S.log;  lane = P.track.laneWidth/2;
% ---------- lane changes ----------
S.lc = struct('xs', {}, 'xe', {}, 'X', {}, 'dy', {}, 'tStart', {}, 'tEnd', {}, 'headPeak', {}, ...
              'kapPeak', {}, 'vMin', {}, 'extra', {}, 'eq', {});
xg = (0:0.002:P.track.length)';
[~, yp, ypp] = pathY(S.segs, S.y0, xg);
kap = ypp./(1 + yp.^2).^1.5;
for i = 1:size(S.segs, 1)
    xs = S.segs(i,1);  xe = S.segs(i,2);  ya = S.segs(i,3);  dy = S.segs(i,4) - ya;
    in = Lg.x >= xs & Lg.x <= xe;
    g = xg >= xs & xg <= xe;
    c.xs = xs;  c.xe = xe;  c.X = xe - xs;  c.dy = dy;
    if any(in)
        c.tStart = Lg.t(find(in, 1));  c.tEnd = Lg.t(find(in, 1, 'last'));
        c.vMin = min(Lg.v(in));
    else
        c.tStart = NaN;  c.tEnd = NaN;  c.vMin = NaN;
    end
    c.headPeak = max(abs(atan(yp(g))))*180/pi;
    c.kapPeak = max(abs(kap(g)));
    c.extra = (c.tEnd - c.tStart) - (straightTime(L, xe) - straightTime(L, xs));   % vs a straight run
    c.eq = sprintf('y(x) = %+.2f %+.2f*(10s^3 - 15s^4 + 6s^5),  s = (x - %.3f)/%.3f', ya, dy, xs, c.X);
    S.lc(i) = c;
end
% ---------- tape touches (wheel contact patch vs tape) ----------
c = cos(Lg.th);  s = sin(Lg.th);
yWheel = [Lg.y - (P.b/2)*c, Lg.y + (P.b/2)*c];        % right, left wheel centres
hw = (P.wheel.width/2)*abs(c);
tapes = [-2*lane, 0, 2*lane];  ht = P.track.tapeWidth/2;
S.touch = zeros(2, 3);                                % rows: right/left wheel, cols: tapes
for w = 1:2
    for k = 1:3
        on = abs(yWheel(:,w) - tapes(k)) <= ht + hw;
        S.touch(w,k) = sum(diff([0; on]) == 1);
    end
end
S.touchOuter = sum(sum(S.touch(:, [1 3])));
S.touchMiddle = sum(S.touch(:, 2));
edge = max(abs(yWheel) + [hw, hw], [], 2);
S.outerGap = (2*lane - ht) - max(edge);               % closest wheel edge to an outer tape
% ---------- clearance to the obstacles ----------
hwBody = max(P.body.width/2, P.b/2 + P.wheel.width/2);
nObs = numel(P.track.obsX);
S.minClear = inf(1, nObs);  S.collision = false;
for k = 1:5:numel(Lg.t)
    Rb = robotCorners(P, Lg.x(k), Lg.y(k), Lg.th(k), hwBody);
    for i = 1:nObs
        ox = P.track.obsX(i);  oy = S.obsY(i);
        Ob = [ox, oy - P.track.obsWidth/2; ox + P.track.obsDepth, oy - P.track.obsWidth/2; ...
              ox + P.track.obsDepth, oy + P.track.obsWidth/2; ox, oy + P.track.obsWidth/2];
        dd = polyDistance(Rb, Ob);
        S.minClear(i) = min(S.minClear(i), dd);
        if dd <= 0, S.collision = true; end
    end
end
S.peakGrip = max([Lg.gripR; Lg.gripL]);
S.minLoad = min([Lg.NRight; Lg.NLeft; Lg.NF])/(P.m*P.g);
S.peakEy = max(abs(Lg.ey));
S.peakTorque = max(abs([Lg.MR; Lg.ML]))/P.motor.T;
end

function t = straightTime(L, x)
% Time to reach x driving straight from rest (accelerate, then top speed).
a = L.a_accCmd;  xa = L.v_top^2/(2*a);
if x <= xa, t = sqrt(2*x/a); else, t = L.v_top/a + (x - xa)/L.v_top; end
end

function C = robotCorners(P, x, y, th, hw)
xs = [-P.body.rearOverhang, P.body.front, P.body.front, -P.body.rearOverhang];
ys = [-hw, -hw, hw, hw];
C = [x + cos(th)*xs - sin(th)*ys; y + sin(th)*xs + cos(th)*ys]';
end

function d = polyDistance(A, B)
% Distance between two convex quadrilaterals (0 if they overlap).
if polysOverlap(A, B), d = 0; return; end
d = inf;
for i = 1:4
    for j = 1:4
        d = min([d, pointSegment(A(i,:), B(j,:), B(mod(j,4)+1,:)), ...
                    pointSegment(B(i,:), A(j,:), A(mod(j,4)+1,:))]);
    end
end
end

function ov = polysOverlap(A, B)
ov = true;
for Q = {A, B}
    Pq = Q{1};
    for i = 1:4
        e = Pq(mod(i,4)+1,:) - Pq(i,:);  nrm = [-e(2), e(1)];
        pa = A*nrm';  pb = B*nrm';
        if max(pa) < min(pb) || max(pb) < min(pa), ov = false; return; end
    end
end
end

function d = pointSegment(p, a, b)
ab = b - a;  t = max(0, min(1, dot(p - a, ab)/max(dot(ab, ab), eps)));
d = norm(p - (a + t*ab));
end

function lines = summaryLines(R, which)
P = R.P;  S = R.(which);
names = struct('early', 'EARLY (gentle)', 'late', sprintf('LATE (trigger %.1f m)', P.lane.lateTrigger));
lines = {sprintf('%s:  completion time %.2f s', names.(which), S.T)};
for i = 1:numel(S.lc)
    c = S.lc(i);  e = S.events(i);
    lines{end+1} = sprintf(' Lane change %d: obstacle seen %.2f m away at t = %.2f s', i, e.dist, e.tDet); %#ok<AGROW>
    lines{end+1} = sprintf('   %s', c.eq); %#ok<AGROW>
    lines{end+1} = sprintf('   x %.2f -> %.2f m (X = %.2f m), peak heading %.1f deg, peak curvature %.2f 1/m', ...
        c.xs, c.xe, c.X, c.headPeak, c.kapPeak); %#ok<AGROW>
    lines{end+1} = sprintf('   lowest speed %.2f m/s, extra time vs straight %.3f s', c.vMin, c.extra); %#ok<AGROW>
end
lines{end+1} = sprintf(' Tape touches: outer %d, middle line %d (during lane changes); closest outer gap %.0f mm', ...
    S.touchOuter, S.touchMiddle, 1e3*S.outerGap);
lines{end+1} = sprintf(' Closest approach to obstacles: %s mm;  collision: %s', ...
    strjoin(arrayfun(@(v) sprintf('%.0f', 1e3*v), S.minClear, 'UniformOutput', false), ' / '), yesno(S.collision));
lines{end+1} = sprintf(' Peak grip use %.0f %%, lowest wheel load %.2f mg, peak path error %.1f mm, peak torque %.0f %%', ...
    100*S.peakGrip, S.minLoad, 1e3*S.peakEy, 100*S.peakTorque);
for i = 1:numel(S.warn), lines{end+1} = [' WARNING: ' S.warn{i}]; end %#ok<AGROW>
end

function s = yesno(t)
if t, s = 'YES'; else, s = 'no'; end
end

function printSummary(R)
fprintf('\n===== Task 2 lane-change simulation =====\n');
fprintf('Top speed %.3f m/s, LiDAR range %.1f m\n\n', R.L.v_top, R.P.sensor.lidarRange);
for w = {'early', 'late'}
    ln = summaryLines(R, w{1});
    fprintf('%s\n', ln{:});
    fprintf('\n');
end
fprintf('Early is %.2f s faster than late.\n', R.late.T - R.early.T);
end

%% =====================================================================
%  GUI (classic figure: works in MATLAB and Octave)
%  =====================================================================
function fig = buildGUI()
fig = figure('Name', 'WP02 - Task 2 lane-change simulation', 'NumberTitle', 'off', ...
             'Color', [1 1 1], 'Units', 'pixels', 'Position', [20 40 1600 900], 'MenuBar', 'none');
p3 = uipanel('Parent', fig, 'Units', 'normalized', 'Position', [0.005 0.42 0.6 0.575], ...
             'BorderType', 'none', 'BackgroundColor', [1 1 1]);   % clips the 3D view
H.ax3   = axes('Parent', p3, 'Position', [0 0 1 0.95]);
H.axTop = axes('Parent', fig, 'Position', [0.045 0.205 0.555 0.17]);
step = (0.975 - 0.19)/6;
for i = 1:6
    H.ax(i) = axes('Parent', fig, 'Position', [0.655, 0.19 + (6 - i)*step + 0.025, 0.33, step - 0.04]);
end
pan = uipanel('Parent', fig, 'Units', 'normalized', 'Position', [0.005 0.005 0.6 0.15], 'Title', 'Controls', ...
              'BackgroundColor', [0.96 0.96 0.96]);
bg = [0.96 0.96 0.96];
uicontrol(pan, 'Style', 'text', 'Units', 'normalized', 'Position', [0.01 0.62 0.10 0.25], ...
          'String', 'Lane change', 'BackgroundColor', bg, 'HorizontalAlignment', 'left');
H.strategy = uicontrol(pan, 'Style', 'popupmenu', 'Units', 'normalized', 'Position', [0.11 0.62 0.20 0.28], ...
          'String', {'Early (gentle)', 'Late (sharp)'}, 'Callback', @(s, e) onStrategy(fig));
uicontrol(pan, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.33 0.60 0.14 0.32], ...
          'String', 'Run simulation', 'FontWeight', 'bold', 'Callback', @(s, e) onRun(fig));
H.play = uicontrol(pan, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.49 0.60 0.09 0.32], ...
          'String', 'Play', 'Callback', @(s, e) onPlay(fig));
uicontrol(pan, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.59 0.60 0.09 0.32], ...
          'String', 'Restart', 'Callback', @(s, e) onRestart(fig));
uicontrol(pan, 'Style', 'text', 'Units', 'normalized', 'Position', [0.70 0.62 0.06 0.25], ...
          'String', 'View', 'BackgroundColor', bg, 'HorizontalAlignment', 'left');
H.view = uicontrol(pan, 'Style', 'popupmenu', 'Units', 'normalized', 'Position', [0.76 0.62 0.23 0.28], ...
          'String', {'Chase camera', 'Overview 3D', 'Top view'}, 'Callback', @(s, e) onView(fig));
uicontrol(pan, 'Style', 'text', 'Units', 'normalized', 'Position', [0.01 0.12 0.10 0.25], ...
          'String', 'Playback speed', 'BackgroundColor', bg, 'HorizontalAlignment', 'left');
H.speed = uicontrol(pan, 'Style', 'slider', 'Units', 'normalized', 'Position', [0.11 0.15 0.20 0.22], ...
          'Min', 0.1, 'Max', 4, 'Value', 1, 'Callback', @(s, e) onSpeed(fig));
H.speedTxt = uicontrol(pan, 'Style', 'text', 'Units', 'normalized', 'Position', [0.32 0.12 0.07 0.25], ...
          'String', '1.0x', 'BackgroundColor', bg);
uicontrol(pan, 'Style', 'text', 'Units', 'normalized', 'Position', [0.40 0.12 0.05 0.25], ...
          'String', 'Time', 'BackgroundColor', bg, 'HorizontalAlignment', 'left');
H.time = uicontrol(pan, 'Style', 'slider', 'Units', 'normalized', 'Position', [0.45 0.15 0.45 0.22], ...
          'Min', 0, 'Max', 1, 'Value', 0, 'Callback', @(s, e) onScrub(fig));
H.timeTxt = uicontrol(pan, 'Style', 'text', 'Units', 'normalized', 'Position', [0.91 0.12 0.08 0.25], ...
          'String', '0.00 s', 'BackgroundColor', bg);
H.results = uicontrol(fig, 'Style', 'edit', 'Max', 2, 'Min', 0, 'Units', 'normalized', ...
          'Position', [0.61 0.005 0.385 0.165], 'HorizontalAlignment', 'left', 'FontName', 'Monospaced', ...
          'FontSize', 8, 'Enable', 'inactive', 'String', {'Press "Run simulation".'});
G.R = [];  G.H = H;  G.t = 0;  G.playing = false;  G.speed = 1;  G.model = [];
setappdata(fig, 'G', G);
onRun(fig);
end

function onRun(fig)
G = getappdata(fig, 'G');
G.playing = false;
set(G.H.play, 'String', 'Play');
set(G.H.results, 'String', {'Simulating both strategies... (a few seconds)'});
drawnow;
try
    G.R = runBoth(Parameter());
catch err
    set(G.H.results, 'String', {['Model error: ' err.message]});
    setappdata(fig, 'G', G);
    return
end
[G.model, G.modelInfo] = robotModel3D(G.R.P);
setappdata(fig, 'G', G);
showRun(fig);
end

function onStrategy(fig)
G = getappdata(fig, 'G');
if isempty(G.R), return; end
G.playing = false;  set(G.H.play, 'String', 'Play');
setappdata(fig, 'G', G);
showRun(fig);
end

function S = currentRun(G)
if get(G.H.strategy, 'Value') == 1, S = G.R.early; else, S = G.R.late; end
end

function showRun(fig)
% Build the 3D scene, the top view and the graphs for the selected strategy.
G = getappdata(fig, 'G');  H = G.H;  P = G.R.P;  S = currentRun(G);
G.S = S;  G.t = 0;
set(H.time, 'Min', 0, 'Max', max(S.log.t(end), 0.01), 'Value', 0);
% ---------- 3D scene ----------
ax = H.ax3;  cla(ax);  hold(ax, 'on');
drawScene3D(ax, P, S);
xg = (0:0.02:P.track.length)';
yg = pathY(S.segs, S.y0, xg);
plot3(ax, xg, yg, 0.003*ones(size(xg)), '--', 'Color', [0.45 0.45 0.45], 'LineWidth', 1);
G.h3.trail = plot3(ax, NaN, NaN, NaN, '-', 'Color', [0 0.45 0.9], 'LineWidth', 2.5);
G.h3.ray = plot3(ax, NaN, NaN, NaN, '-', 'Color', [0.9 0 0], 'LineWidth', 1.5);
G.h3.parts = zeros(1, numel(G.model));
for i = 1:numel(G.model)
    G.h3.parts(i) = patch('Parent', ax, 'Vertices', G.model(i).V, 'Faces', G.model(i).F, ...
        'FaceColor', G.model(i).C, 'EdgeColor', 'none', 'FaceLighting', 'gouraud');
end
try
    light('Parent', ax, 'Position', [5 -4 6], 'Style', 'infinite');
    light('Parent', ax, 'Position', [-3 4 3], 'Style', 'infinite');
catch
end
axis(ax, 'equal');  axis(ax, 'off');
set(ax, 'XLim', [-0.6 P.track.length + 0.6], 'YLim', [-0.7 0.7], 'ZLim', [0 0.45]);
% ---------- top view ----------
at = H.axTop;  cla(at);  hold(at, 'on');  box(at, 'on');
lane = P.track.laneWidth/2;
for yy = [-2*lane, 0, 2*lane]
    plot(at, [0 P.track.length], [yy yy], 'k-', 'LineWidth', 2);
end
for i = 1:numel(P.track.obsX)
    ox = P.track.obsX(i);  oy = S.obsY(i);
    patch('Parent', at, 'XData', ox + [0 P.track.obsDepth P.track.obsDepth 0], ...
          'YData', oy + P.track.obsWidth/2*[-1 -1 1 1], 'FaceColor', [0.72 0.52 0.30], 'EdgeColor', 'k');
end
plot(at, xg, yg, '--', 'Color', [0.45 0.45 0.45]);
plot(at, S.log.x, S.log.y, '-', 'Color', [0 0.45 0.9], 'LineWidth', 1.5);
for i = 1:numel(S.events)
    if ~isnan(S.events(i).xDet)
        plot(at, S.events(i).xDet, interp1q_safe(S.log.x, S.log.y, S.events(i).xDet), 'v', ...
             'Color', [0.85 0 0], 'MarkerFaceColor', [0.85 0 0]);
    end
end
G.hTop.robot = patch('Parent', at, 'XData', NaN(1,4), 'YData', NaN(1,4), 'FaceColor', [0.15 0.45 0.75], ...
                     'EdgeColor', 'k');
set(at, 'XLim', [-0.3 P.track.length + 0.3], 'YLim', [-0.5 0.5]);
title(at, 'Top view: planned path (dashed), driven path (blue), obstacle confirmed (red marker)');
xlabel(at, 'x [m]');  ylabel(at, 'y [m]');
% ---------- graphs ----------
G.cursor = zeros(1, 6);
Lg = S.log;  tE = Lg.t(end);
specs = {
  'Wheel torque [N m]',  {Lg.MR, Lg.ML},                      {'right', 'left'},   P.motor.T*[-1 1]
  'Speed [m/s]',         {Lg.v, Lg.vref, P.r*Lg.wR, P.r*Lg.wL}, {'v', 'planned', 'right wheel', 'left wheel'}, []
  'Heading [deg]',       {Lg.th*180/pi, Lg.thref*180/pi},     {'robot', 'path'},   []
  'Yaw rate [rad/s]',    {Lg.thd},                            {'\omega'},          []
  'Grip use [-]',        {Lg.gripR, Lg.gripL},                {'right', 'left'},   [1 1]
  'Path error [mm]',     {1e3*Lg.ey},                         {'e_y'},             []
  };
cols = [0 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19; 0.49 0.18 0.56];
for i = 1:6
    a = H.ax(i);  cla(a);  hold(a, 'on');  grid(a, 'on');  box(a, 'on');
    for q = 1:numel(S.lc)
        yl = [-1e3 1e3];
        patch('Parent', a, 'XData', [S.lc(q).tStart S.lc(q).tEnd S.lc(q).tEnd S.lc(q).tStart], ...
              'YData', yl([1 1 2 2]), 'FaceColor', [1 0.93 0.75], 'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
    data = specs{i,2};
    for q = 1:numel(data)
        plot(a, Lg.t, data{q}, '-', 'Color', cols(q,:), 'LineWidth', 1.2, 'DisplayName', specs{i,3}{q});
    end
    if ~isempty(specs{i,4})
        lim = specs{i,4};
        for q = 1:numel(lim), plot(a, [0 tE], lim(q)*[1 1], 'k--', 'HandleVisibility', 'off'); end
    end
    allv = cell2mat(cellfun(@(z) z(:), data(:), 'UniformOutput', false));
    lo = min([allv; specs{i,4}(:)]);  hi = max([allv; specs{i,4}(:)]);
    pad = 0.1*max(hi - lo, 1e-3);
    set(a, 'XLim', [0 tE], 'YLim', [lo - pad, hi + pad]);
    G.cursor(i) = plot(a, [0 0], [lo - pad, hi + pad], 'r-', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    ylabel(a, specs{i,1});
    if numel(data) > 1, legend(a, 'Location', 'eastoutside'); end
    if i == 6, xlabel(a, 't [s]  (shaded = lane change)'); end
end
% ---------- results ----------
lines = summaryLines(G.R, ternary(get(H.strategy, 'Value') == 1, 'early', 'late'));
other = ternary(get(H.strategy, 'Value') == 1, 'late', 'early');
lines{end+1} = sprintf(' Other strategy (%s): %.2f s', other, G.R.(other).T);
lines{end+1} = sprintf(' 3D model: %s', G.modelInfo);
set(H.results, 'String', lines);
setappdata(fig, 'G', G);
onView(fig);
drawFrame(fig, 0);
end

function y = interp1q_safe(x, v, xq)
[~, i] = min(abs(x - xq));  y = v(i);
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end

function drawScene3D(ax, P, S)
lane = P.track.laneWidth/2;  Lt = P.track.length;
patch('Parent', ax, 'XData', [-0.6 Lt+0.6 Lt+0.6 -0.6], 'YData', [-0.7 -0.7 0.7 0.7], 'ZData', [0 0 0 0], ...
      'FaceColor', [0.86 0.86 0.84], 'EdgeColor', 'none');
ht = P.track.tapeWidth/2;
for yy = [-2*lane, 0, 2*lane]
    patch('Parent', ax, 'XData', [0 Lt Lt 0], 'YData', yy + ht*[-1 -1 1 1], 'ZData', 0.001*[1 1 1 1], ...
          'FaceColor', [0.05 0.05 0.05], 'EdgeColor', 'none');
end
patch('Parent', ax, 'XData', [-0.01 0.01 0.01 -0.01], 'YData', 2*lane*[-1 -1 1 1], 'ZData', 0.0015*[1 1 1 1], ...
      'FaceColor', [0 0.7 0], 'EdgeColor', 'none');
patch('Parent', ax, 'XData', Lt + [-0.01 0.01 0.01 -0.01], 'YData', 2*lane*[-1 -1 1 1], 'ZData', 0.0015*[1 1 1 1], ...
      'FaceColor', [0.85 0 0], 'EdgeColor', 'none');
for i = 1:numel(P.track.obsX)
    ox = P.track.obsX(i);  oy = S.obsY(i);
    [V, F] = boxMesh(ox, ox + P.track.obsDepth, oy - P.track.obsWidth/2, oy + P.track.obsWidth/2, 0, P.track.obsHeight);
    patch('Parent', ax, 'Vertices', V, 'Faces', F, 'FaceColor', [0.72 0.52 0.30], 'EdgeColor', [0.4 0.28 0.15]);
    text(ox + P.track.obsDepth/2, oy, P.track.obsHeight + 0.04, sprintf('obstacle %d', i), 'Parent', ax, ...
         'HorizontalAlignment', 'center', 'FontSize', 8);
end
end

function onView(fig)
G = getappdata(fig, 'G');  ax = G.H.ax3;
switch get(G.H.view, 'Value')
    case 1  % chase: the camera follows the robot in drawFrame
        set(ax, 'CameraViewAngle', 30);
    case 2
        set(ax, 'CameraPositionMode', 'auto', 'CameraTargetMode', 'auto', ...
                'CameraUpVectorMode', 'auto', 'CameraViewAngleMode', 'auto');
        view(ax, [-30 28]);
    case 3
        set(ax, 'CameraPositionMode', 'auto', 'CameraTargetMode', 'auto', ...
                'CameraUpVectorMode', 'auto', 'CameraViewAngleMode', 'auto');
        view(ax, [0 90]);
end
drawFrame(fig, G.t);
end

function onSpeed(fig)
G = getappdata(fig, 'G');
G.speed = get(G.H.speed, 'Value');
set(G.H.speedTxt, 'String', sprintf('%.1fx', G.speed));
setappdata(fig, 'G', G);
end

function onScrub(fig)
G = getappdata(fig, 'G');
if isempty(G.R), return; end
G.t = get(G.H.time, 'Value');
setappdata(fig, 'G', G);
drawFrame(fig, G.t);
end

function onRestart(fig)
G = getappdata(fig, 'G');
if isempty(G.R), return; end
G.t = 0;
setappdata(fig, 'G', G);
drawFrame(fig, 0);
end

function onPlay(fig)
G = getappdata(fig, 'G');
if isempty(G.R), return; end
G.playing = ~G.playing;
if G.playing, set(G.H.play, 'String', 'Pause'); else, set(G.H.play, 'String', 'Play'); end
if G.playing && G.t >= G.S.log.t(end) - 1e-9, G.t = 0; end
setappdata(fig, 'G', G);
last = tic;
while G.playing && ishandle(fig)
    pause(0.02);
    if ~ishandle(fig), return; end
    G = getappdata(fig, 'G');
    if ~G.playing, break; end
    G.t = min(G.t + toc(last)*G.speed, G.S.log.t(end));
    last = tic;
    if G.t >= G.S.log.t(end)
        G.playing = false;
        set(G.H.play, 'String', 'Play');
    end
    setappdata(fig, 'G', G);
    drawFrame(fig, G.t);
end
end

function drawFrame(fig, t)
G = getappdata(fig, 'G');
if isempty(G.R) || ~isfield(G, 'S'), return; end
P = G.R.P;  S = G.S;  Lg = S.log;
k = min(numel(Lg.t), max(1, round(t/P.sim.dt)));
x = Lg.x(k);  y = Lg.y(k);  th = Lg.th(k);
% ---------- robot ----------
for i = 1:numel(G.model)
    V = G.model(i).V;
    if G.model(i).spin > 0
        a = Lg.phiR(k);  if G.model(i).spin == 2, a = Lg.phiL(k); end
        c0 = G.model(i).center;
        dX = V(:,1) - c0(1);  dZ = V(:,3) - c0(3);
        V = [c0(1) + dX*cos(a) + dZ*sin(a), V(:,2), c0(3) - dX*sin(a) + dZ*cos(a)];
    end
    W = [x + V(:,1)*cos(th) - V(:,2)*sin(th), y + V(:,1)*sin(th) + V(:,2)*cos(th), V(:,3)];
    set(G.h3.parts(i), 'Vertices', W);
end
st = max(1, floor(k/400));
set(G.h3.trail, 'XData', Lg.x(1:st:k), 'YData', Lg.y(1:st:k), 'ZData', 0.004*ones(size(Lg.x(1:st:k))));
% LiDAR ray to an obstacle that has been confirmed and not yet passed
lx = x + P.sensor.lidarX*cos(th);  ly = y + P.sensor.lidarX*sin(th);  rx = [NaN NaN];  ry = [NaN NaN];
for i = 1:numel(S.events)
    if Lg.t(k) >= S.events(i).tDet && x < P.track.obsX(i)
        rx = [lx, P.track.obsX(i)];  ry = [ly, S.obsY(i)];  break
    end
end
set(G.h3.ray, 'XData', rx, 'YData', ry, 'ZData', [P.body.height P.track.obsHeight/2]);
% ---------- camera ----------
ax = G.H.ax3;
if get(G.H.view, 'Value') == 1
    set(ax, 'CameraTarget', [x + 0.35*cos(th), y + 0.35*sin(th), 0.05], ...
            'CameraPosition', [x - 1.1*cos(th), y - 1.1*sin(th) - 0.15, 0.55], 'CameraUpVector', [0 0 1]);
end
title(ax, sprintf('t = %.2f s    v = %.2f m/s    heading = %.1f deg    x = %.2f m', Lg.t(k), Lg.v(k), th*180/pi, x));
% ---------- top view and cursors ----------
C = robotCorners(P, x, y, th, max(P.body.width/2, P.b/2 + P.wheel.width/2));
set(G.hTop.robot, 'XData', C(:,1), 'YData', C(:,2));
for i = 1:numel(G.cursor), set(G.cursor(i), 'XData', Lg.t(k)*[1 1]); end
set(G.H.time, 'Value', min(Lg.t(k), get(G.H.time, 'Max')));
set(G.H.timeTxt, 'String', sprintf('%.2f s', Lg.t(k)));
drawnow;
end

%% =====================================================================
%  3D ROBOT MODEL: URDF (STL meshes) if found, otherwise simple shapes
%  =====================================================================
function [M, info] = robotModel3D(P)
M = [];  info = '';
try
    [M, info] = loadURDF(P);
catch err
    info = ['URDF not used (' err.message ')'];
end
if isempty(M)
    M = primitiveRobot(P);
    if isempty(info), info = 'no URDF found in the project folder'; end
    info = [info ' -> showing simple shapes built from Parameter.m'];
end
end

function M = primitiveRobot(P)
r = P.r;  b = P.b;  ww = P.wheel.width;
M = struct('V', {}, 'F', {}, 'C', {}, 'spin', {}, 'center', {});
add = @(M, V, F, C, spin, c0) [M, struct('V', V, 'F', F, 'C', C, 'spin', spin, 'center', c0)];
[V, F] = boxMesh(-P.body.rearOverhang, P.body.front, -P.body.width/2, P.body.width/2, 0.022, 0.065);
M = add(M, V, F, [0.15 0.45 0.75], 0, [0 0 0]);                         % chassis plate
[V, F] = boxMesh(-0.04, 0.12, -0.045, 0.045, 0.065, 0.105);
M = add(M, V, F, [0.20 0.62 0.32], 0, [0 0 0]);                         % Raspberry Pi / electronics
[V, F] = cylZ(P.sensor.lidarX, 0, 0.105, max(P.body.height, 0.13), 0.019, 24);
M = add(M, V, F, [0.08 0.08 0.08], 0, [0 0 0]);                         % LiDAR
for sgn = [-1, 1]
    yi = sgn*(b/2 - ww/2 - 0.004);
    [V, F] = boxMesh(-0.035, 0.035, min(yi, yi - sgn*0.028), max(yi, yi - sgn*0.028), r - 0.012, r + 0.012);
    M = add(M, V, F, [0.75 0.75 0.78], 0, [0 0 0]);                     % motors
end
[V, F] = boxMesh(P.L - 0.012, P.L + 0.012, -0.012, 0.012, 0, 0.024);
M = add(M, V, F, [0.55 0.55 0.55], 0, [0 0 0]);                         % caster
for w = 1:2
    yc = (b/2)*(2*w - 3);                                               % right (-b/2), left (+b/2)
    c0 = [0, yc, r];
    [V, F] = cylY(0, yc, r, r, ww, 24);
    M = add(M, V, F, [0.12 0.12 0.12], w, c0);                          % tyre
    [V, F] = boxMesh(-0.004, 0.004, yc - sign(yc)*0.0005, yc + sign(yc)*(ww/2 + 0.001), r - 0.8*r, r + 0.8*r);
    M = add(M, V, F, [0.95 0.75 0.15], w, c0);                          % spoke (shows the wheel turning)
end
end

function [V, F] = boxMesh(x1, x2, y1, y2, z1, z2)
V = [x1 y1 z1; x2 y1 z1; x2 y2 z1; x1 y2 z1; x1 y1 z2; x2 y1 z2; x2 y2 z2; x1 y2 z2];
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
end

function [V, F] = cylY(xc, yc, zc, rad, width, n)
a = linspace(0, 2*pi, n + 1)';  a(end) = [];
ring = [xc + rad*cos(a), zeros(n, 1), zc + rad*sin(a)];
V = [ring; ring; xc, 0, zc; xc, 0, zc];
V(1:n, 2) = yc - width/2;  V(n+1:2*n, 2) = yc + width/2;
V(2*n+1, 2) = yc - width/2;  V(2*n+2, 2) = yc + width/2;
F = zeros(4*n, 3);
for i = 1:n
    j = mod(i, n) + 1;
    F(2*i-1, :) = [i, j, n + j];
    F(2*i, :)   = [i, n + j, n + i];
    F(2*n + i, :) = [2*n + 1, j, i];
    F(3*n + i, :) = [2*n + 2, n + i, n + j];
end
end

function [V, F] = cylZ(xc, yc, z1, z2, rad, n)
a = linspace(0, 2*pi, n + 1)';  a(end) = [];
ring = [xc + rad*cos(a), yc + rad*sin(a)];
V = [ring, z1*ones(n, 1); ring, z2*ones(n, 1); xc, yc, z1; xc, yc, z2];
F = zeros(4*n, 3);
for i = 1:n
    j = mod(i, n) + 1;
    F(2*i-1, :) = [i, j, n + j];
    F(2*i, :)   = [i, n + j, n + i];
    F(2*n + i, :) = [2*n + 1, j, i];
    F(3*n + i, :) = [2*n + 2, n + i, n + j];
end
end

function [M, info] = loadURDF(P)
% Read a URDF (links with STL visuals, joints) without any toolbox.
M = [];  info = '';
file = P.vis.urdf;
if isempty(file)
    here = fileparts(mfilename('fullpath'));
    roots = {here, fileparts(here)};
    for q = 1:numel(roots)
        hit = dir(fullfile(roots{q}, '**', '*.urdf'));
        if ~isempty(hit), file = fullfile(hit(1).folder, hit(1).name); break; end
    end
end
if isempty(file) || ~exist(file, 'file'), return; end
urdfDir = fileparts(file);
doc = xmlread(file);
% ---- joints: parent, child, origin, type ----
J = struct('child', {}, 'parent', {}, 'T', {}, 'type', {});
jl = doc.getElementsByTagName('joint');
for i = 0:jl.getLength - 1
    e = jl.item(i);
    if ~strcmp(char(e.getParentNode.getNodeName), 'robot'), continue; end
    J(end+1).child = attr(firstTag(e, 'child'), 'link'); %#ok<AGROW>
    J(end).parent = attr(firstTag(e, 'parent'), 'link');
    J(end).T = originT(firstTag(e, 'origin'));
    J(end).type = char(e.getAttribute('type'));
end
% ---- link transforms relative to the base (zero joint angles) ----
ll = doc.getElementsByTagName('link');
names = cell(1, ll.getLength);
for i = 0:ll.getLength - 1, names{i+1} = char(ll.item(i).getAttribute('name')); end
Tl = containers.Map();
base = names(~ismember(names, {J.child}));
Tl(base{1}) = eye(4);
for pass = 1:numel(names)
    for q = 1:numel(J)
        if isKey(Tl, J(q).parent) && ~isKey(Tl, J(q).child)
            Tl(J(q).child) = Tl(J(q).parent)*J(q).T;
        end
    end
end
% ---- the two drive wheels define A (rear-axle midpoint) ----
isWheel = arrayfun(@(q) any(strcmp(q.type, {'continuous', 'revolute'})) && ~isempty(regexpi(q.child, 'wheel', 'once')), J);
wj = J(isWheel);
if numel(wj) < 2, error('could not find two wheel joints'); end
p1 = Tl(wj(1).child);  p2 = Tl(wj(2).child);
A = (p1(1:3,4) + p2(1:3,4))/2;
shift = [A(1), A(2), A(3) - P.r];                  % our frame: A on the ground line, z = 0 at the floor
wheelSide = containers.Map();
for q = 1:2
    Tq = Tl(wj(q).child);
    if Tq(2,4) - A(2) < 0, wheelSide(wj(q).child) = 1; else, wheelSide(wj(q).child) = 2; end
end
% ---- visuals ----
M = struct('V', {}, 'F', {}, 'C', {}, 'spin', {}, 'center', {});
for i = 0:ll.getLength - 1
    e = ll.item(i);  name = names{i+1};
    vis = e.getElementsByTagName('visual');
    for v = 0:vis.getLength - 1
        ve = vis.item(v);
        me = firstTag(ve, 'mesh');
        if isempty(me), continue; end
        fn = resolveMesh(urdfDir, attr(me, 'filename'));
        TR = stlread(fn);
        Vm = TR.Points;  Fm = TR.ConnectivityList;
        sc = attr(me, 'scale');
        if ~isempty(sc), Vm = Vm.*str2num(sc); end %#ok<ST2NM>
        if size(Fm, 1) > 4000
            [Fm, Vm] = reducepatch(Fm, Vm, 4000);
        end
        T = Tl(name)*originT(firstTag(ve, 'origin'));
        Vb = (T(1:3,1:3)*Vm' + T(1:3,4))' - shift;
        col = [0.6 0.6 0.65];
        ce = firstTag(ve, 'color');
        if ~isempty(ce), rgba = str2num(attr(ce, 'rgba')); col = rgba(1:3); end %#ok<ST2NM>
        spin = 0;  c0 = [0 0 0];
        if isKey(wheelSide, name)
            spin = wheelSide(name);  Tw = Tl(name);  c0 = Tw(1:3,4)' - shift;
        end
        M(end+1) = struct('V', Vb, 'F', Fm, 'C', col, 'spin', spin, 'center', c0); %#ok<AGROW>
    end
end
info = sprintf('URDF %s (%d visual parts)', file, numel(M));
end

function e = firstTag(node, tag)
lst = node.getElementsByTagName(tag);
if lst.getLength > 0, e = lst.item(0); else, e = []; end
end

function s = attr(e, name)
if isempty(e), s = ''; else, s = char(e.getAttribute(name)); end
end

function T = originT(e)
xyz = [0 0 0];  rpy = [0 0 0];
if ~isempty(e)
    if ~isempty(attr(e, 'xyz')), xyz = str2num(attr(e, 'xyz')); end %#ok<ST2NM>
    if ~isempty(attr(e, 'rpy')), rpy = str2num(attr(e, 'rpy')); end %#ok<ST2NM>
end
cr = cos(rpy(1)); sr = sin(rpy(1)); cp = cos(rpy(2)); sp = sin(rpy(2)); cy = cos(rpy(3)); sy = sin(rpy(3));
Rz = [cy -sy 0; sy cy 0; 0 0 1];  Ry = [cp 0 sp; 0 1 0; -sp 0 cp];  Rx = [1 0 0; 0 cr -sr; 0 sr cr];
T = [Rz*Ry*Rx, xyz(:); 0 0 0 1];
end

function fn = resolveMesh(urdfDir, name)
fn = regexprep(name, '^(package|file)://', '');
if exist(fn, 'file'), return; end
[~, b, e] = fileparts(fn);
hit = dir(fullfile(urdfDir, '**', [b e]));
if isempty(hit), hit = dir(fullfile(fileparts(urdfDir), '**', [b e])); end
if isempty(hit), error('mesh %s not found', [b e]); end
fn = fullfile(hit(1).folder, hit(1).name);
end

%% =====================================================================
%  DYNAMICS - copied unchanged from RobotModel.m (keep both files in sync)
%  =====================================================================
function D = derived(P)
r = P.r;  b = P.b;
D.L2  = P.L - P.L1;                    % CG -> caster
if isfield(P, 'I_A') && ~isempty(P.I_A)
    D.I_A = P.I_A;                     % yaw inertia about the COM (URDF)
else
    D.I_A = P.m*(b^2 + P.L^2)/12;      % fallback: plate b x L
end
D.J   = D.I_A + P.m*P.L1^2;            % I_A + m d^2 = yaw inertia about the axle midpoint
if isfield(P, 'J_A') && ~isempty(P.J_A) && abs(D.J - P.J_A) > 0.01*P.J_A
    warning('RobotModel:inertia', 'I_A + m*L1^2 = %.6f kg m^2 but P.J_A = %.6f kg m^2 (check URDF values).', D.J, P.J_A);
end
D.A   = P.m*r^2/4 + D.J*r^2/b^2 + P.I0;
D.B   = P.m*r^2/4 - D.J*r^2/b^2;
D.m_eq = P.m + 2*P.I0/r^2;             % forward motion: (m + 2 I0/r^2) v' = (M_R+M_L)/r - ...
D.J_eq = D.J + P.I0*b^2/(2*r^2);       % turning
D.w_nl = P.motor.rpm*2*pi/60;          % wheel no-load speed [rad/s]
D.M_max = P.motor.T;                   % wheel torque limit
end

function Mh = motorHi(P, D, w)
% max driving wheel torque at wheel speed w (constant torque up to no-load speed)
Mh = D.M_max*min(1, max(0, (D.w_nl - w)/(0.02*D.w_nl)));
end

function L = limits(P, D)
g = P.g;  r = P.r;  b = P.b;  mu = P.mu;  h = P.h;  LL = P.L;  d = P.L1;
% acceleration / deceleration
L.a_motor  = 2*D.M_max/(r*D.m_eq);
L.a_tipAcc = g*d/h;
L.a_tipDec = g*D.L2/h;
L.a_gripAcc = mu*g*(D.L2/LL)/max(1 - mu*h/LL, eps);
L.a_gripDec = mu*g*(D.L2/LL)/(1 + mu*h/LL);
names = {'motor torque', 'tipping', 'wheel grip'};
[L.a_acc, i1] = min([L.a_motor, L.a_tipAcc, L.a_gripAcc]);
[L.a_dec, i2] = min([L.a_motor, L.a_tipDec, L.a_gripDec]);
L.acc_by = names{i1};  L.dec_by = names{i2};
L.a_accCmd = L.a_acc;  if i1 == 2, L.a_accCmd = 0.9*L.a_acc; end
L.a_plan = 0.9*L.a_dec;                         % braking used for planning
% In-place acceleration from rest: a_y = d*alpha, Fx = +/- J*alpha/b.
L.alpha_motor = b*D.M_max/(r*D.J_eq);
[L.alpha_tip, L.alpha_grip] = contactLimits(P, 0, d, (D.J/b)*[1, -1]);
[L.alpha, ia] = min([L.alpha_motor, L.alpha_tip, L.alpha_grip]);
L.alpha_by = names{ia};
% top speed: motor torque = viscous friction
lo = 0;  hi = 2*D.w_nl;
for k = 1:60
    mid = (lo + hi)/2;
    if motorHi(P, D, mid) - P.K*mid > 0, lo = mid; else, hi = mid; end
end
L.v_top = lo*r;
% Steady spin: a_x = -d*w^2, a_y = 0, and each drive wheel provides m*a_x/2.
[spinTip, spinGrip] = contactLimits(P, -d, 0, -(P.m*d/2)*[1, 1]);
L.omega_tip = sqrt(spinTip);
L.omega_grip = sqrt(spinGrip);
lo = 0;  hi = 2*r*D.w_nl/b;
for k = 1:60
    mid = (lo + hi)/2;
    wheelSpeed = b*mid/(2*r);
    torque = P.K*wheelSpeed + r*P.m*abs(d)*mid^2/2;
    if torque <= motorHi(P, D, wheelSpeed), lo = mid; else, hi = mid; end
end
L.omega_motor = lo;
[L.omega, iw] = min([L.omega_motor, L.omega_tip, L.omega_grip]);
omegaNames = {'motor speed/torque', 'tipping', 'wheel grip'};
L.omega_by = omegaNames{iw};
L.omega_turn = min(0.95*L.omega_motor, 0.9*min(L.omega_tip, L.omega_grip));
% The reference steady turn has v = R*w; all contact demands scale with w^2.
R = 0.5;
turnFx = P.m*d*(-0.5 + (R/b)*[1, -1]);
[turnTip, turnGrip] = contactLimits(P, -d, R, turnFx);
L.v_turnTip = R*sqrt(turnTip);
L.v_turnGrip = R*sqrt(turnGrip);
% sensors: camera and IMU -> distance per reading; LiDAR -> detect and stop in time
L.v_sensors = P.sensor.dPerReading*P.sensor.rates;
iL = numel(P.sensor.rates);                      % LiDAR is the last sensor
L.t_lag = P.sensor.lidarConfirm/P.sensor.rates(iL) + P.sensor.lidarDelay;
L.D_lidar = P.sensor.lidarRange - P.mission.stopDistance;
a = L.a_plan;  t = L.t_lag;
L.v_sensors(iL) = a*(-t + sqrt(t^2 + 2*max(L.D_lidar, 0)/a));
[L.v_sensor, is] = min(L.v_sensors);
L.slowest = P.sensor.names{is};
% allowed speed
if L.v_top <= L.v_sensor
    L.v_cruise = L.v_top;     L.v_by = 'motor top speed';
else
    L.v_cruise = L.v_sensor;  L.v_by = ['sensor rate (' L.slowest ')'];
end
L.d_stop = L.v_cruise^2/(2*L.a_dec);            % braking distance from cruise
L.d_stopTotal = L.v_cruise*L.t_lag + L.v_cruise^2/(2*L.a_plan);  % from obstacle in range to standstill
L.lidarMargin = L.D_lidar - L.d_stopTotal;      % spare distance (>0 = safe)
L.T_needAcc = D.m_eq*L.a_acc*r/2;               % wheel torque to accelerate at a_acc
end

function N = normalLoads(P, aX, aY)
% Moment balance about the rear axle and about the fore-aft centre line.
front = P.m*(P.g*(P.L1/P.L) - P.h*aX/P.L);
rearHalf = (P.m*P.g - front)/2;
transfer = P.m*P.h*aY/P.b;
N = [rearHalf + transfer, rearHalf - transfer, front];
end

function [ok, N, Fy] = rollingContact(P, aX, aY, Fx)
N = normalLoads(P, aX, aY);
radius = P.mu*max(N(1:2), 0);
sideRoom = sqrt(max((radius - abs(Fx)).*(radius + abs(Fx)), 0));
room = sum(sideRoom);
totalFy = P.m*aY;                         % ideal caster has no planar reaction
tol = 64*eps(P.m*P.g);
ok = all(N >= -tol) && all(abs(Fx) <= radius + tol) && abs(totalFy) <= room + tol;
if room > 0
    Fy = totalFy*(sideRoom/room);           % share in proportion to remaining lateral grip
else
    Fy = [0.5, 0.5]*totalFy;
end
end

function [tip, grip] = contactLimits(P, aX, aY, Fx)
% Find the maximum common scale of these accelerations and forces.
staticLoads = normalLoads(P, 0, 0);
loadChange = normalLoads(P, aX, aY) - staticLoads;
unloading = loadChange < 0;
tip = min([inf, -staticLoads(unloading)./loadChange(unloading)]);
hi = tip;
demand = max([abs(Fx), P.m*abs(aY)]);
if demand > 0, hi = min(hi, P.mu*P.m*P.g/demand); end
if isinf(hi) || rollingContact(P, hi*aX, hi*aY, hi*Fx)
    grip = hi;
    return
end
lo = 0;
for k = 1:48
    mid = (lo + hi)/2;
    if rollingContact(P, mid*aX, mid*aY, mid*Fx), lo = mid; else, hi = mid; end
end
grip = lo;
end

function S = tractionStep(P, D, wheels, v, omega, requested)
% Evaluate accelerations and wheel forces at the current state for each trial torque.
r = P.r;  b = P.b;  d = P.L1;
cS = (r/2)*P.m*d*omega^2;
cD = (r/b)*P.m*d*v*omega;
bias = -P.K*wheels + [cS - cD, cS + cD];
det = D.A^2 - D.B^2;
lower = -motorHi(P, D, -wheels);
upper = motorHi(P, D, wheels);
requested = sat(requested, lower, upper);
S = stepForTorque(requested);
if S.ok, return; end

% Try constant wheel speeds, then coasting with zero longitudinal contact force.
S = stepForTorque(sat(-bias, lower, upper));
if ~S.ok
    coastAlpha = -P.m*d*v*omega/D.J;
    coastAccel = (d*omega^2 + (b/2)*coastAlpha*[1, -1])/r;
    S = stepForTorque(sat(P.K*wheels + P.I0*coastAccel, lower, upper));
end
if ~S.ok
    % Find a feasible starting torque if the two reference torques exceed a limit.
    weight = P.m*P.g;
    torqueScale = max(D.M_max, r*weight);
    start = [S.torque/torqueScale, S.Fy(1)/weight];
    options = optimset('Display', 'off', 'TolX', 1e-11, 'TolFun', 1e-22);
    u = fminsearch(@contactViolation, start, options);
    S = stepForTorque(sat(torqueScale*u(1:2), lower, upper));
    if ~S.ok
        error('RobotModel:rollingContact', ...
              'Rolling contact constraints could not be satisfied at v = %.3f m/s and yaw rate %.3f rad/s.', v, omega);
    end
end

% At fixed wheel speeds the feasible torque set is convex. Move along the
% segment from a feasible torque toward the motor-limited request.
anchor = S.torque;
lo = 0;  hi = 1;
for k = 1:36
    mid = (lo + hi)/2;
    trial = stepForTorque(anchor + mid*(requested - anchor));
    if trial.ok
        lo = mid;
        S = trial;
    else
        hi = mid;
    end
end

    function step = stepForTorque(torque)
        rhs = torque + bias;
        step.torque = torque;
        step.wheelAccel = (D.A*rhs - D.B*rhs([2, 1]))/det;
        step.vdot = r*sum(step.wheelAccel)/2;
        step.alpha = r*(step.wheelAccel(1) - step.wheelAccel(2))/b;
        step.aX = step.vdot - d*omega^2;
        step.aY = d*step.alpha + v*omega;
        step.Fx = (torque - P.K*wheels - P.I0*step.wheelAccel)/r;
        [step.ok, step.N, step.Fy] = rollingContact(P, step.aX, step.aY, step.Fx);
    end

    function cost = contactViolation(u)
        torque = torqueScale*u(1:2);
        trialStep = stepForTorque(torque);
        FyRight = weight*u(3);
        Fy = [FyRight, P.m*trialStep.aY - FyRight];
        excess = [-trialStep.N/weight, (hypot(trialStep.Fx, Fy) - P.mu*trialStep.N(1:2))/weight, ...
                  (lower - torque)/torqueScale, (torque - upper)/torqueScale];
        cost = sum(max(excess, 0).^2);
    end
end

function y = sat(x, lo, hi)
y = min(hi, max(lo, x));
end
