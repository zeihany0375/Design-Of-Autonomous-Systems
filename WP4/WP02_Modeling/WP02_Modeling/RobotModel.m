function varargout = RobotModel(mode, Pin)
%ROBOTMODEL  WP02 model of the differential-drive AMR + simple results GUI.
%
%   RobotModel            opens the GUI (MATLAB R2020b or newer)
%   M = RobotModel('run') runs the model without the GUI and prints the results
%   M = RobotModel('run', P) same, with a modified parameter struct
%
%   All inputs come from Parameter.m.
%
%   FRAME: A = middle of the rear (driven) axle, x forward, y left.
%          The COM C is at (d, 0, h), with signed d = P.L1 positive forward.
%
%   KINEMATICS
%     V_A = r (wR + wL)/2,   w = th' = r (wR - wL)/b
%     xA' = V_A cos(th),     yA' = V_A sin(th)
%     no side slip at A:     xA' sin(th) - yA' cos(th) = 0
%     COM velocity, robot frame:  forward = V_A,   SIDEWAYS = d*w
%     COM velocity, world frame:  xC' = V_A cos(th) - d w sin(th)
%                                 yC' = V_A sin(th) + d w cos(th)
%
%   DYNAMICS (Newton-Euler about A; the reduced Lagrange form of the notes
%   misses the two COM-offset terms marked <<)
%     forward:  m V_A'          = F_R + F_L + m d w^2              <<
%     sideways: m (d w' + V_A w) = F_y   (side force at the drive wheels)
%     yaw:      (I_A + m d^2) w' = (b/2)(F_R - F_L) - m d V_A w     <<
%     wheel i:  I0 wi'          = M_i - K wi - r F_i
%   which gives, in the notes' wheel form,
%     A wR' + B wL' = M_R - K wR + (r/2) m d w^2 - (r/b) m d V_A w
%     B wR' + A wL' = M_L - K wL + (r/2) m d w^2 + (r/b) m d V_A w
%     A = m r^2/4 + (I_A + m d^2) r^2/b^2 + I0
%     B = m r^2/4 - (I_A + m d^2) r^2/b^2
%     I_A = yaw inertia about the COM (URDF)
%   COM accelerations:  a_x = V_A' - d w^2,   a_y = d w' + V_A w
%
%   MOTOR: each wheel has its own motor -> M_max = motor torque (no /2),
%     available up to the no-load speed
%
%   LIMITS
%     support triangle: right (0, -b/2), left (0, b/2), caster (L, 0)
%     N_front = m (g d - h a_x)/L
%     N_right, N_left = (m g - N_front)/2 +/- m h a_y/b
%     each drive wheel: hypot(F_xi, F_yi) <= mu N_i, with F_yR + F_yL = m a_y
%     yaw limits use these loads and both force components, plus motor limits
%     camera, IMU   v_max = (distance per reading) x (reading rate)
%     LiDAR         v t_lag + v^2/(2 a_brake) <= lidarRange - stopDistance,
%                   t_lag = confirm scans/rate + delay  (detect and stop in time)

if nargin < 1, mode = 'gui'; end
switch lower(mode)
    case 'gui'
        fig = buildGUI();
        if nargout, varargout{1} = fig; end
    case 'run'
        if nargin > 1 && ~isempty(Pin), P = Pin; else, P = Parameter(); end
        M = runModel(P);
        printResults(M);
        if nargout, varargout{1} = M; end
    otherwise
        error('RobotModel: use RobotModel or RobotModel(''run'').');
end
end

%% =====================================================================
%  MODEL
%  =====================================================================
function M = runModel(P)
if any(normalLoads(P, 0, 0) < 0)
    error('RobotModel:staticTip', 'The COM projection lies outside the support triangle at rest.');
end
M.P = P;
M.par = derived(P);
M.lim = limits(P, M.par);
M.task1 = simulate(P, M.par, M.lim, 1);
M.task2 = simulate(P, M.par, M.lim, 2);
M.chk = checks(P, M);
end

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

function T = simulate(P, D, L, task)
r = P.r;  b = P.b;  d = P.L1;
dt = P.sim.dt;  n = ceil(P.sim.tMax/dt);
lane = P.track.laneWidth/2;
if task == 1
    y0 = 0;  obsX = [];
else
    y0 = -lane;  obsX = P.track.obsX;
end
Kp = 0.3*min(D.A + D.B, D.A - D.B)/dt;
kLin = 20;  kTh = 6;  kY = 3;
x = 0;  y = y0;  th = 0;  wheels = [0, 0];  xC = d;  yC = y0;
v = 0;  thd = 0;
vRef = 0;  wRef = 0;  mode = 1;  iObs = 1;  laneY = y0;  targetY = y0;  thT = 0;
fL = P.sensor.rates(end);  tScan = 0;  hits = 0;  tKnown = inf;
T.T = NaN;  T.stops = [];  T.det = [];  T.minGap = inf(1, numel(obsX));
nm = {'t','x','y','th','v','thd','a','MR','ML','NR','NF','xC','yC','mode', ...
      'vCy','aY','Fy','NI','grip','FR','FL','NRight','NLeft','FyRight','FyLeft', ...
      'gripRight','gripLeft','aX','alpha'};
Lg = zeros(n, numel(nm));
for k = 1:n
    t = (k-1)*dt;
    % ---------- mission: cruise, stop, turn, change lane, turn back ----------
    % ---------- LiDAR: scans at fL, needs lidarConfirm hits, then lidarDelay ----------
    if mode == 1 && iObs <= numel(obsX) && isinf(tKnown) && t >= tScan - 1e-12
        tScan = tScan + 1/fL;
        dist = obsX(iObs) - x;
        if dist > 0 && dist <= P.sensor.lidarRange, hits = hits + 1; else, hits = 0; end
        if hits >= P.sensor.lidarConfirm
            tKnown = t + P.sensor.lidarDelay;
            T.det(end+1,:) = [t, dist, v];
        end
    end
    switch mode
        case 1
            if iObs <= numel(obsX) && t >= tKnown
                s = obsX(iObs) - P.mission.stopDistance - x;
                vS = prof(s, L.v_cruise, L.a_plan, kLin);
                if abs(s) < 2e-3 && abs(v) < 5e-3
                    T.stops(end+1) = obsX(iObs) - x;  targetY = -laneY;
                    thT = sign(targetY - laneY)*pi/2;  mode = 2;
                end
            else
                vS = L.v_cruise;
            end
            if iObs <= numel(obsX), T.minGap(iObs) = min([obsX(iObs) - x, T.minGap(iObs)]); end
            wS = kTh*(atan(-kY*(y - laneY)) - th);
        case 2
            vS = 0;  e = thT - th;
            wS = prof(e, L.omega_turn, 0.9*L.alpha, kLin);
            if abs(e) < 0.3*pi/180 && abs(thd) < 0.02, mode = 3; end
        case 3
            s = (targetY - y)*sign(thT);
            vS = prof(s, L.v_cruise, L.a_plan, kLin);
            wS = kTh*(thT - th);
            if abs(s) < 2e-3 && abs(v) < 5e-3, laneY = targetY;  mode = 4; end
        case 4
            vS = 0;  e = -th;
            wS = prof(e, L.omega_turn, 0.9*L.alpha, kLin);
            if abs(e) < 0.3*pi/180 && abs(thd) < 0.02
                mode = 1;  iObs = iObs + 1;  hits = 0;  tKnown = inf;  tScan = t;
            end
    end
    if vS > vRef, vRef = min(vS, vRef + L.a_accCmd*dt); else, vRef = vS; end
    if abs(wS) > abs(wRef), wRef = sign(wS)*min(abs(wS), abs(wRef) + L.alpha*dt); else, wRef = wS; end
    % ---------- wheel speed control -> torque (motor + grip limits) ----------
    wheelRef = (vRef + wRef*b/2*[1, -1])/r;
    S = tractionStep(P, D, wheels, v, thd, Kp*(wheelRef - wheels));
    wheels = wheels + dt*S.wheelAccel;
    % ---------- kinematics ----------
    v   = r*sum(wheels)/2;
    thd = r*(wheels(1) - wheels(2))/b;
    xAd = v*cos(th);  yAd = v*sin(th);
    xCd = xAd - d*thd*sin(th);  yCd = yAd + d*thd*cos(th);
    xPrev = x;
    x = x + xAd*dt;  y = y + yAd*dt;  th = th + thd*dt;  xC = xC + xCd*dt;  yC = yC + yCd*dt;
    rearLoads = S.N(1:2);
    grip = hypot(S.Fx, S.Fy)./max(P.mu*rearLoads, eps(P.m*P.g));
    Lg(k,:) = [t+dt, x, y, th, v, thd, S.vdot, S.torque, sum(rearLoads), S.N(3), xC, yC, mode, ...
               d*thd, S.aY, sum(S.Fy), min(rearLoads), max(grip), S.Fx, rearLoads, S.Fy, grip, S.aX, S.alpha];
    if x >= P.track.length && iObs > numel(obsX)
        T.T = t + dt*(P.track.length - xPrev)/max(x - xPrev, eps);
        break
    end
end
Lg = Lg(1:k, :);
for i = 1:numel(nm), T.log.(nm{i}) = Lg(:, i); end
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

function v = prof(s, vmax, a, kLin)
v = sign(s)*min([vmax, sqrt(2*a*abs(s)), kLin*abs(s)]);
end

function y = sat(x, lo, hi)
y = min(hi, max(lo, x));
end

function C = checks(P, M)
Lg = M.task2.log;  mg = P.m*P.g;
C.peakT = max(abs([Lg.MR; Lg.ML]));
C.peakT_frac = C.peakT/P.motor.T;
C.minNF = min(Lg.NF)/mg;   C.minNR = min(Lg.NR)/mg;   C.minNI = min(Lg.NI)/mg;
C.minNRight = min(Lg.NRight)/mg;  C.minNLeft = min(Lg.NLeft)/mg;
C.peakVCy = max(abs(Lg.vCy));  C.peakFy = max(abs(Lg.Fy));  C.peakGrip = max(Lg.grip);
C.vMax = max(Lg.v);
C.notes = {};
L = M.lim;
C.notes{end+1} = sprintf('Max speed %.3f m/s, set by the %s.', L.v_cruise, L.v_by);
C.notes{end+1} = sprintf(['LiDAR: at %.2f m/s the robot needs %.2f m from first sight to standstill ' ...
    '(%.0f ms delay + braking); it has %.2f m (spare %.2f m).'], L.v_cruise, L.d_stopTotal, 1e3*L.t_lag, L.D_lidar, L.lidarMargin);
C.minGap = min(M.task2.minGap);
if C.minGap >= P.mission.stopDistance - 0.005
    C.notes{end+1} = sprintf('Simulation: the robot stopped %.3f m before each obstacle, as planned.', C.minGap);
else
    C.notes{end+1} = sprintf('WARNING: the robot got within %.3f m of an obstacle (planned %.2f m).', C.minGap, P.mission.stopDistance);
end
if C.peakT_frac <= 1.001
    C.notes{end+1} = sprintf('Motor torque is sufficient: peak use %.0f %% of %.3f N m.', 100*C.peakT_frac, P.motor.T);
end
C.notes{end+1} = sprintf(['The COM moves sideways at up to %.2f m/s during Task 2. ' ...
    'The steady spin limit is %.1f rad/s (%s).'], C.peakVCy, L.omega, L.omega_by);
if C.peakGrip > 1.05
    C.notes{end+1} = sprintf('WARNING: the drive wheels need %.0f %% of their grip (friction circle): they would slide.', 100*C.peakGrip);
elseif C.peakGrip > 0.98
    C.notes{end+1} = sprintf(['Peak grip use reaches %.0f %% in Task 2. ' ...
        'The torque limiter checks the combined force at each drive wheel.'], 100*C.peakGrip);
else
    C.notes{end+1} = sprintf('Grip: the drive wheels use at most %.0f %% of their grip (forward + sideways).', 100*C.peakGrip);
end
if min([C.minNF, C.minNRight, C.minNLeft]) > 0
    C.notes{end+1} = 'All three wheels stay loaded during Task 2.';
else
    C.notes{end+1} = 'WARNING: a wheel reaches the tipping threshold during Task 2 (N <= 0).';
end
end

function rows = resultRows(M)
P = M.P;  D = M.par;  L = M.lim;  C = M.chk;
rows = {
 'ROBOT', ''
 'CG -> caster L2 [mm]',                 sprintf('%.1f', 1e3*D.L2)
 'Yaw inertia I_A (about COM) [kg m^2]', sprintf('%.6f', D.I_A)
 'I_A + m d^2 (about axle) [kg m^2]',    sprintf('%.6f', D.J)
 'A [kg m^2]',                           sprintf('%.3e', D.A)
 'B [kg m^2]',                           sprintf('%.3e', D.B)
 'SPEED', ''
 'Motor top speed [m/s]',                sprintf('%.3f', L.v_top)
 };
for i = 1:numel(P.sensor.names) - 1
    rows(end+1,:) = {sprintf('%s @ %g Hz [m/s]', P.sensor.names{i}, P.sensor.rates(i)), sprintf('%.3f', L.v_sensors(i))}; %#ok<AGROW>
end
rows(end+1,:) = {sprintf('%s @ %g Hz, stop in %.1f m [m/s]', P.sensor.names{end}, P.sensor.rates(end), P.sensor.lidarRange), ...
    sprintf('%.3f', L.v_sensors(end))};
rows = [rows; {
 'MAX ALLOWED SPEED [m/s]',              sprintf('%.3f  (%s)', L.v_cruise, L.v_by)
 'ACCELERATION', ''
 'Max acceleration [m/s^2]',             sprintf('%.2f  (%s)', L.a_acc, L.acc_by)
 'Max deceleration [m/s^2]',             sprintf('%.2f  (%s)', L.a_dec, L.dec_by)
 'Braking distance from max speed [m]',  sprintf('%.3f', L.d_stop)
 'LiDAR: sight -> stop distance [m]',    sprintf('%.3f of %.2f available', L.d_stopTotal, L.D_lidar)
 'STABILITY', ''
 'Tipping accel g L1/h [m/s^2]',         sprintf('%.2f', L.a_tipAcc)
 'Tipping decel g L2/h [m/s^2]',         sprintf('%.2f', L.a_tipDec)
 'Grip accel / decel [m/s^2]',           sprintf('%.2f / %.2f', L.a_gripAcc, L.a_gripDec)
 'Turn tip / grip speed (R=0.5 m)',      sprintf('%.2f / %.2f m/s', L.v_turnTip, L.v_turnGrip)
 'Min wheel load / mg (R, L, F)',        sprintf('%.2f, %.2f, %.2f', C.minNRight, C.minNLeft, C.minNF)
 'COM OFFSET COUPLING', ''
 'Steady spin-rate limit [rad/s]',       sprintf('%.2f  (%s)', L.omega, L.omega_by)
 'Spin accel from rest [rad/s^2]',       sprintf('%.2f  (%s)', L.alpha, L.alpha_by)
 'Peak COM sideways velocity d*w [m/s]', sprintf('%.3f', C.peakVCy)
 'Peak wheel side force F_y [N]',        sprintf('%.2f', C.peakFy)
 'Peak grip use (friction circle)',      sprintf('%.0f %%', 100*C.peakGrip)
 'MOTOR', ''
 'Peak wheel torque / motor torque',     sprintf('%.0f %%', 100*C.peakT_frac)
 'Torque needed for max accel [N m]',    sprintf('%.3f of %.3f', L.T_needAcc, P.motor.T)
 'TIME', ''
 'Task 1 (10 m straight) [s]',           sprintf('%.2f', M.task1.T)
 'Task 2 (2 obstacles) [s]',             sprintf('%.2f', M.task2.T)
 }];
end

function printResults(M)
rows = resultRows(M);
fprintf('\n===== WP02 robot model =====\n');
for i = 1:size(rows, 1)
    if isempty(rows{i,2}), fprintf('\n-- %s --\n', rows{i,1}); else, fprintf('%-40s %s\n', rows{i,1}, rows{i,2}); end
end
fprintf('\n');
for i = 1:numel(M.chk.notes), fprintf(' * %s\n', M.chk.notes{i}); end
end

%% =====================================================================
%  GUI
%  =====================================================================
function fig = buildGUI()
fig = uifigure('Name', 'WP02 Robot Model', 'Position', [40 50 1500 860]);
g = uigridlayout(fig, [1 2]);
g.ColumnWidth = {400, '1x'};
left = uigridlayout(g, [4 1]);
left.RowHeight = {30, '1x', 110, 34};
uilabel(left, 'Text', 'Model outputs', 'FontSize', 16, 'FontWeight', 'bold');
tbl = uitable(left, 'ColumnName', {'Quantity', 'Value'}, 'RowName', {}, 'ColumnWidth', {230, 150});
notes = uitextarea(left, 'Editable', 'off', 'FontSize', 12);
bg = uigridlayout(left, [1 2]);  bg.Padding = [0 0 0 0];
uibutton(bg, 'Text', 'Run model', 'FontWeight', 'bold', 'ButtonPushedFcn', @(~,~) refresh());
uibutton(bg, 'Text', 'Edit Parameter.m', 'ButtonPushedFcn', @(~,~) edit('Parameter.m'));
right = uigridlayout(g, [2 3]);
ax = gobjects(1, 6);
for i = 1:6, ax(i) = uiaxes(right); end
refresh();

    function refresh()
        try
            M = runModel(Parameter());
        catch err
            uialert(fig, err.message, 'Model error');  return
        end
        rows = resultRows(M);
        tbl.Data = rows;
        try
            removeStyle(tbl);
            for ii = 1:size(rows, 1)
                if isempty(rows{ii,2})
                    addStyle(tbl, uistyle('FontWeight', 'bold', 'BackgroundColor', [0.88 0.92 0.98]), 'row', ii);
                elseif strncmp(rows{ii,1}, 'MAX ALLOWED', 11)
                    addStyle(tbl, uistyle('FontWeight', 'bold', 'BackgroundColor', [0.85 0.95 0.85]), 'row', ii);
                end
            end
        catch
        end
        notes.Value = M.chk.notes;
        plotAll(ax, M);
    end
end

%% =====================================================================
%  PLOTS (work on uiaxes and ordinary axes)
%  =====================================================================
function plotAll(ax, M)
P = M.P;  L = M.lim;  D = M.par;  T2 = M.task2.log;  T1 = M.task1.log;
c1 = [0 0.45 0.74];  c2 = [0.85 0.33 0.10];  gr = [0.5 0.5 0.5];
for i = 1:numel(ax), cla(ax(i)); hold(ax(i), 'on'); grid(ax(i), 'on'); box(ax(i), 'on'); end
tE = T2.t(end);

% 1 velocity
plot(ax(1), T2.t, T2.v, 'Color', c1, 'LineWidth', 1.6, 'DisplayName', 'Task 2');
plot(ax(1), T1.t, T1.v, '--', 'Color', c2, 'LineWidth', 1.2, 'DisplayName', 'Task 1');
plot(ax(1), [0 tE], L.v_top*[1 1], 'k:', 'DisplayName', 'motor top speed');
plot(ax(1), [0 tE], L.v_sensor*[1 1], 'r--', 'DisplayName', sprintf('sensor limit (%s)', L.slowest));
title(ax(1), 'Velocity');  xlabel(ax(1), 't [s]');  ylabel(ax(1), 'v [m/s]');
ylim(ax(1), [0, 1.2*max([L.v_top, L.v_cruise, min(L.v_sensor, 2*L.v_top)])]);
legend(ax(1), 'Location', 'southeast');

% 2 acceleration
plot(ax(2), T2.t, T2.a, 'Color', c1, 'LineWidth', 1.2, 'DisplayName', 'Task 2');
plot(ax(2), [0 tE], L.a_acc*[1 1], 'k--', 'DisplayName', sprintf('max accel (%s)', L.acc_by));
plot(ax(2), [0 tE], -L.a_dec*[1 1], 'r--', 'DisplayName', sprintf('max decel (%s)', L.dec_by));
title(ax(2), 'Acceleration');  xlabel(ax(2), 't [s]');  ylabel(ax(2), 'a [m/s^2]');
ylim(ax(2), 1.3*max(L.a_acc, L.a_dec)*[-1 1]);
legend(ax(2), 'Location', 'southeast');

% 3 path (kinematics)
w = P.track.laneWidth;
for yy = [-w 0 w], plot(ax(3), [0 P.track.length], [yy yy], 'k-', 'LineWidth', 1.5, 'HandleVisibility', 'off'); end
oy = [-w/2, w/2];
for i = 1:numel(P.track.obsX)
    patch(ax(3), P.track.obsX(i) + [0 0.25 0.25 0], oy(i) + 0.15*[-1 -1 1 1], gr, 'HandleVisibility', 'off');
end
plot(ax(3), T2.x, T2.y, 'Color', c1, 'LineWidth', 1.8, 'DisplayName', 'rear axle A');
plot(ax(3), T2.xC, T2.yC, '--', 'Color', c2, 'LineWidth', 1.2, 'DisplayName', 'CG C');
title(ax(3), 'Task 2 path (stop, turn 90, change lane, turn back)');
xlabel(ax(3), 'x [m]');  ylabel(ax(3), 'y [m]');
xlim(ax(3), [-0.2, P.track.length + 0.2]);  ylim(ax(3), 1.5*w*[-1 1]);
legend(ax(3), 'Location', 'northwest');

% 4 motor torque
plot(ax(4), T2.t, T2.MR, 'Color', c1, 'DisplayName', 'right wheel');
plot(ax(4), T2.t, T2.ML, 'Color', c2, 'DisplayName', 'left wheel');
plot(ax(4), [0 tE], P.motor.T*[1 1], 'k--', 'DisplayName', 'motor torque');
plot(ax(4), [0 tE], -P.motor.T*[1 1], 'k--', 'HandleVisibility', 'off');
title(ax(4), sprintf('Wheel torque vs motor torque (%.3f N m)', P.motor.T));
xlabel(ax(4), 't [s]');  ylabel(ax(4), 'torque [N m]');
ylim(ax(4), 1.3*P.motor.T*[-1 1]);
legend(ax(4), 'Location', 'southeast');

% 5 LiDAR: distance needed to stop vs speed
vv = linspace(0, 1.3*max([L.v_top, L.v_sensors(end)]), 200);
dn = vv*L.t_lag + vv.^2/(2*L.a_plan);
plot(ax(5), vv, dn, 'Color', c1, 'LineWidth', 1.8, 'DisplayName', sprintf('needed: v %.0f ms + v^2/2a', 1e3*L.t_lag));
plot(ax(5), vv([1 end]), L.D_lidar*[1 1], 'r--', 'LineWidth', 1.2, ...
    'DisplayName', sprintf('available: %.1f m range - %.2f m stop', P.sensor.lidarRange, P.mission.stopDistance));
plot(ax(5), L.v_top*[1 1], [0 1.2*L.D_lidar], 'k:', 'LineWidth', 1.2, 'DisplayName', 'motor top speed');
plot(ax(5), L.v_sensors(end), L.D_lidar, 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'y', ...
    'DisplayName', sprintf('LiDAR limit %.2f m/s', L.v_sensors(end)));
plot(ax(5), L.v_cruise, L.d_stopTotal, 'o', 'Color', c2, 'MarkerFaceColor', c2, ...
    'DisplayName', sprintf('at max speed: %.2f m', L.d_stopTotal));
title(ax(5), sprintf('LiDAR (%g Hz): see the obstacle and stop in time', P.sensor.rates(end)));
xlabel(ax(5), 'speed [m/s]');  ylabel(ax(5), 'distance [m]');
ylim(ax(5), [0, 1.3*L.D_lidar]);
legend(ax(5), 'Location', 'northwest');

% 6 COM-offset coupling: sideways COM velocity and grip use
plot(ax(6), T2.t, T2.vCy, 'Color', c1, 'LineWidth', 1.5, 'DisplayName', 'COM sideways velocity d\omega [m/s]');
plot(ax(6), T2.t, T2.grip, 'Color', c2, 'LineWidth', 1.2, 'DisplayName', 'grip use (friction circle) [-]');
plot(ax(6), [0 tE], [1 1], 'r--', 'DisplayName', 'grip limit (1 = 100 %)');
title(ax(6), 'COM offset: sideways COM velocity and wheel grip use');
xlabel(ax(6), 't [s]');  ylabel(ax(6), 'm/s  |  grip use');
ylim(ax(6), [min(0, 1.2*min(T2.vCy)), 1.3*max([1, max(T2.grip), max(T2.vCy)])]);
legend(ax(6), 'Location', 'northwest');
end
