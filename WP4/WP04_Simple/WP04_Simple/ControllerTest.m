%% ControllerTest.m - simple test of the WP04 controller on the robot model
% Robot dynamics (WP02 / team URDF) + controller (feed-forward + gain-scheduled LQR)
% -> plots of tracking error and velocity -> 3-D animation of the URDF robot.
% Just press Run. Change the settings in section 1.
if ~exist('OVR', 'var') || isempty(fieldnames(OVR)), clear; close all; clc; OVR = struct(); end   % OVR: overrides used by GearSweep.m

%% 1. Settings
scenario    = 'task2';  % 'task1' = 10 m straight lane, 'task2' = two lane changes (obstacles at 4 m and 8 m)
v_max       = 1.5;      % cruise speed cap [m/s]: camera limit (5 cm/frame x 30 fps); inf = motor maximum
v_top_goal  = 1.4;      % wanted top speed [m/s] -> a gear ratio is chosen for it (NaN = original gearbox)
gear_ratio  = 11;       % total gear ratio (GearSweep.m result: 1:11); 21.3 = original; NaN = use v_top_goal
a_max       = 3.0;      % acceleration / braking limit [m/s^2] (tyre grip, WP02: 3.2 braking)
y0_offset   = 0.00;     % initial lateral offset [m]      (try 0.05)
psi0_deg    = 0;        % initial heading error [deg]     (try 10)
useFF       = true;     % dynamic feed-forward on/off (off = pure LQR, to see the difference)
animate     = true;     % 3-D URDF animation at the end
showPlots   = true;     % result figures
for fn = fieldnames(OVR).', eval([fn{1} ' = OVR.(fn{1});']); end   % apply overrides (GearSweep.m)
Ts = 0.01;              % controller sample time [s]
dt = 0.001;             % simulation step [s]

%% 2. Robot parameters (WP02 Parameter.m, identical to the team URDF)
m = 1.457;  I_A = 0.005405;  d = 0.044607;   % mass, yaw inertia about COM, COM ahead of axle
b = 0.1885; r = 0.0325;      I_w = 2.5786e-5; % track width, wheel radius, wheel inertia
L = 0.1253; g = 9.81;                         % axle -> caster
% ---- Motor: GA25-370 12 V 280 rpm (gearbox 1:21.3), supplier datasheet at 12 V ----
mot.V = 12;  mot.rpm_nl = 282;  mot.I_nl = 0.05;            % no-load speed [rpm] and current [A]
mot.T_stall = 2.5*0.0980665;  mot.I_stall = 1.5;           % stall torque [N m] and current [A]
mot.T_rated = 0.5*0.0980665;                                % torque at max efficiency (continuous) [N m]
Ra  = mot.V/mot.I_stall;                                    % winding resistance [ohm]
kt  = mot.T_stall/(mot.I_stall - mot.I_nl);                 % torque constant at the output (incl. gearbox losses)
ke  = (mot.V - Ra*mot.I_nl)/(mot.rpm_nl*2*pi/60);           % back-EMF constant at the output [V s/rad]
Inl = mot.I_nl;                                             % no-load current = gearbox/motor friction
Vbat = 10.6;                                                % usable voltage (3S battery minus driver drop) [V]
Trr = r*0.015*(m*g*(1 - d/L)/2);                            % tyre rolling resistance per wheel [N m]
% ---- Extra gear stage G (wheel speed x G, wheel torque / G); G = 1 is the original gearbox ----
% top speed: 0.99 r G (Vbat - Ra Inl - Ra Trr G/kt)/ke = v_top_goal  -> quadratic in G
G = 1;
if ~isnan(gear_ratio)
    G = 21.3/gear_ratio;
elseif ~isnan(v_top_goal)
    bq = Vbat - Ra*Inl;  c1 = Ra*Trr/kt;  c2 = v_top_goal*ke/(0.99*r);
    if bq^2 < 4*c1*c2, error('%.2f m/s is not reachable with this motor and battery.', v_top_goal); end
    G = (bq - sqrt(bq^2 - 4*c1*c2))/(2*c1);
end
kt = kt/G;  ke = ke/G;                                      % constants seen at the wheel
fprintf('gear stage G = %.2f -> total gear ratio 1:%.1f instead of 1:21.3\n', G, 21.3/G);
P = struct('m',m,'d',d,'b',b,'r',r,'ke',ke,'kt',kt,'Ra',Ra,'Inl',Inl,'Trr',Trr,'Vbat',Vbat, ...
           'm_eq', m + 2*I_w/r^2, 'J_eq', I_A + m*d^2 + I_w*b^2/(2*r^2));

%% 3. Reference path (quintic lane changes) and velocity profile
x = (0:0.005:11)';                            % 10 m track + 1 m to stop
if strcmp(scenario, 'task1')
    LC = zeros(0,3);  y_start = 0;  lanes = [-0.2 0.2];  obs = zeros(0,2);
else
    LC = [0.8 3.0 0.4; 4.8 3.0 -0.4];         % [x_start  length  lateral shift]
    y_start = -0.2;  lanes = [-0.4 0 0.4];  obs = [4 -0.2; 8 0.2];
end
[y, y1, y2, y3] = deal(y_start*ones(size(x)), 0*x, 0*x, 0*x);
for k = 1:size(LC,1)                          % y = y0 + d(10 xi^3 - 15 xi^4 + 6 xi^5)
    xs = LC(k,1);  Lc = LC(k,2);  dy = LC(k,3);
    xi = min(max((x - xs)/Lc, 0), 1);  in = x > xs & x < xs + Lc;
    y  = y + dy*(10*xi.^3 - 15*xi.^4 + 6*xi.^5);
    y1 = y1 + in.*dy.*(30*xi.^2 - 60*xi.^3 + 30*xi.^4)/Lc;
    y2 = y2 + in.*dy.*(60*xi - 180*xi.^2 + 120*xi.^3)/Lc^2;
    y3 = y3 + in.*dy.*(60 - 360*xi + 360*xi.^2)/Lc^3;
end
q = 1 + y1.^2;
path.x = x;  path.y = y;  path.psi = atan(y1);
path.kap  = y2./q.^1.5;                       % curvature
path.dkds = (y3.*q - 3*y1.*y2.^2)./q.^3;      % d(curvature)/ds
path.s = [0; cumsum(hypot(diff(x), diff(y)))];
ds = diff(path.s);
w_max = 0.99*(Vbat - Ra*(Inl + Trr/kt))/ke;   % max wheel speed at full battery voltage (no margin)
fprintf('robot top speed: %.3f m/s\n', w_max*r);
vlim = min([v_max*ones(size(x)), r*w_max./(1 + b*abs(path.kap)/2), sqrt(1.5./max(abs(path.kap),1e-9))], [], 2);
v = vlim;  v(1) = 0;  v(end) = 0;
for i = 1:numel(x)-1                                                              % forward pass
    a_motor = 2*(kt*((Vbat - ke*v(i)/r)/Ra - Inl) - Trr)/(r*P.m_eq);   % acceleration the geared motors can give at v
    v(i+1) = min(v(i+1), sqrt(v(i)^2 + 2*max(min(a_max, 0.9*a_motor), 0.05)*ds(i)));
end
for i = numel(x)-1:-1:1, v(i) = min(v(i), sqrt(v(i+1)^2 + 2*a_max*ds(i))); end  % backward pass
path.v = v;  path.dvds = gradient(v, path.s);

%% 4. Controller design: discrete LQR on e = [e_y e_psi e_v e_Omega], U = [V_R V_L]
Q = diag(1./[0.01 3*pi/180 0.05 0.3].^2);     % Bryson: allowed errors
R = diag(1./[2 2].^2);                        % allowed feedback voltage per wheel [V]
vGrid = linspace(0.2, w_max*r, 5);            % gain-scheduling speeds up to top speed [m/s]
Kgrid = zeros(2, 4, numel(vGrid));
for i = 1:numel(vGrid)
    [A, B] = linModel(P, vGrid(i));
    sysd = c2d(ss(A, B, eye(4), zeros(4,2)), Ts);
    Kgrid(:,:,i) = dlqr(sysd.A, sysd.B, Q*Ts, R*Ts);
end
fprintf('LQR gain at %.2f m/s  [V per (m, rad, m/s, rad/s)]:\n', vGrid(3));  disp(Kgrid(:,:,3));

%% 5. Simulation
X = [0; y_start + y0_offset; psi0_deg*pi/180; 0; 0; 0; 0];   % [x y psi v Omega phiR phiL]
N = round(40/Ts);  res = nan(N, 22);  idx = 1;  T_finish = NaN;
for k = 1:N
    t = (k-1)*Ts;
    % --- reference at the robot's progress along the path (nearest point) ---
    win = max(1, idx-20):min(numel(x), idx+100);
    [~, j] = min((x(win) - X(1)).^2 + (y(win) - X(2)).^2);  idx = win(j);
    jv = min(idx + 2, numel(x));                              % 1 cm look-ahead so the robot starts
    psi_r = path.psi(idx);  kap = path.kap(idx);  v_r = path.v(jv);
    a_r = v_r*path.dvds(jv);  Om_r = v_r*kap;  al_r = a_r*kap + v_r^2*path.dkds(idx);
    % --- tracking errors ---
    e_y   = -sin(psi_r)*(X(1) - x(idx)) + cos(psi_r)*(X(2) - y(idx));
    e_psi = atan2(sin(X(3) - psi_r), cos(X(3) - psi_r));
    e = [e_y; e_psi; X(4) - v_r; X(5) - Om_r];
    % --- controller: U = U_ff - K(v_ref) e ---
    vs = min(max(v_r, vGrid(1)), vGrid(end));
    K = zeros(2,4);
    for a = 1:2, for c = 1:4, K(a,c) = interp1(vGrid, squeeze(Kgrid(a,c,:)), vs); end, end
    K(:,1) = K(:,1)*min(1, v_r/vGrid(1));                     % lateral gain fades at standstill
    U = -K*e;
    if useFF, U = U + feedforward(P, v_r, a_r, Om_r, al_r); end
    if X(1) >= 10.98 && X(4) < 0.01, U = [0; 0]; end            % stopped at the end
    % steering priority: if a wheel needs more than the battery gives, lower BOTH wheels by the
    % excess -> the steering difference V_R - V_L is kept and only speed is given up
    if max(U) > Vbat,  U = U - (max(U) - Vbat);  end
    if min(U) < -Vbat, U = U + (-Vbat - min(U)); end
    U = min(max(U, -Vbat), Vbat);
    w = [X(4) + b*X(5)/2; X(4) - b*X(5)/2]/r;                   % wheel speeds [rad/s]
    U = min(max(U, ke*w - Ra*mot.I_stall), ke*w + Ra*mot.I_stall);  % driver current limit = stall current
    Tout = kt*((U - ke*w)/Ra - Inl*tanh(w/0.5));                % motor output torque at the wheel [N m]
    Icur = (U - ke*w)/Ra;                                       % motor current [A]
    res(k,:) = [t, X(1:5).', x(idx), y(idx), v_r, Om_r, e.', U.', Tout.', w.', Icur.'];
    % columns: 1 t, 2-6 x y psi v Omega, 7-8 ref point, 9 v_ref, 10 Omega_ref, 11-14 errors,
    %          15-16 V_R V_L, 17-18 torque R L at the wheel, 19-20 wheel speed R L, 21-22 current R L
    % --- robot dynamics (RK4) ---
    for n = 1:round(Ts/dt)
        k1 = robot(X, U, P);  k2 = robot(X + dt/2*k1, U, P);
        k3 = robot(X + dt/2*k2, U, P);  k4 = robot(X + dt*k3, U, P);
        X = X + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    if isnan(T_finish) && X(1) >= 10, T_finish = t + Ts; end
    if X(1) >= 10.98 && X(4) < 0.01 && t > 1, break; end
end
res = res(1:k,:);
t = res(:,1);  ey = res(:,11);  ep = res(:,12);
fprintf('\nfinish time (x = 10 m): %.2f s\n', T_finish);
fprintf('lateral error: RMS %.2f mm, peak %.2f mm\n', 1e3*sqrt(mean(ey.^2)), 1e3*max(abs(ey)));
fprintf('heading error: RMS %.2f deg, peak %.2f deg\n', rad2deg(sqrt(mean(ep.^2))), rad2deg(max(abs(ep))));
fprintf('peak motor voltage: %.2f V of %.1f V\n', max(max(abs(res(:,[15 16])))), Vbat);

%% 6. Plots: path, errors, velocity, voltages
if showPlots
figure('Name', 'Controller test', 'Position', [80 80 1100 750]);
subplot(3,2,[1 2]); hold on; grid on
for yl = lanes, plot([0 11], [yl yl], 'k', 'LineWidth', 2); end
for i = 1:size(obs,1), rectangle('Position', [obs(i,1) obs(i,2)-0.15 0.25 0.3], 'FaceColor', [0.8 0.6 0.3]); end
plot(x, y, 'b--', res(:,2), res(:,3), 'r');  axis([0 11 -0.5 0.5]);
xlabel('x [m]'); ylabel('y [m]'); legend('', '', '', 'reference', 'robot', 'Location', 'best'); title('Path');
subplot(3,2,3); plot(t, 1e3*ey); grid on; ylabel('e_y [mm]'); title('Lateral error');
subplot(3,2,4); plot(t, rad2deg(ep)); grid on; ylabel('e_\psi [deg]'); title('Heading error');
subplot(3,2,5); plot(t, res(:,9), '--', t, res(:,5)); grid on; xlabel('t [s]'); ylabel('v [m/s]');
legend('reference', 'robot'); title('Velocity');
subplot(3,2,6); plot(t, res(:,15), t, res(:,16)); grid on; xlabel('t [s]'); ylabel('V');
legend('right', 'left'); title('Motor voltages');
end

%% 7. Torque: what the controller asks from the motors, and can the GA25-370 give it?
Tw = res(:,17:18);  ww = res(:,19:20);
wl = linspace(0, max(abs(ww(:)))*1.1, 100);
Tmax = @(w) kt*((Vbat - ke*w)/Ra - Inl*tanh(w/0.5));        % max torque at the wheel at speed w
if showPlots
figure('Name', 'Torque', 'Position', [120 120 1100 420]);
subplot(1,2,1); plot(t, Tw(:,1), t, Tw(:,2), t, Tmax(abs(ww(:,1))), 'k--'); grid on
xlabel('t [s]'); ylabel('torque at the wheel [N m]'); legend('right', 'left', 'max available (battery limit)');
title(sprintf('Wheel torque (gear stage G = %.2f)', G));
% Same points referred to the ORIGINAL GA25-370 output shaft (1:21.3): speed / G, torque x G
subplot(1,2,2); hold on; grid on
wo = wl/G*60/(2*pi);                                        % original-shaft speed [rpm]
plot(wo, G*Tmax(wl)/0.0980665, 'k', 'LineWidth', 1.5);
plot(wo, (mot.T_stall*(1 - (wl/G)/(mot.rpm_nl*2*pi/60)))/0.0980665, 'b:', 'LineWidth', 1.2);
plot([0 max(wo)], -G*kt*(mot.I_stall - Inl)/0.0980665*[1 1], 'k:', 'LineWidth', 1.2);
plot([0 max(wo)], mot.T_rated/0.0980665*[1 1], 'g--', 'LineWidth', 1.2);
plot(ww(:)/G*60/(2*pi), G*Tw(:)/0.0980665, 'r.', 'MarkerSize', 4);
xlabel('GA25-370 output speed [rpm]'); ylabel('GA25-370 output torque [kgf cm]');
legend(sprintf('motor limit at %.1f V', Vbat), 'datasheet line at 12 V', 'braking limit (current = stall)', ...
       'continuous (max-efficiency) torque', 'required by the controller', 'Location', 'northeast');
title('Required vs available, at the original motor shaft');
end
Tsh = G*Tw(:);  Wsh = ww(:)/G;
Ic = res(:,21:22);
over = mean(abs(Ic(:)) > mot.I_stall + 1e-6);              % fraction of time above the current limit
fprintf('\nTorque check at the GA25-370 output shaft (gear stage G = %.2f):\n', G);
fprintf('  peak torque %.2f kgf cm (motoring stall at %.1f V: %.2f kgf cm; braking can be higher, friction helps), RMS %.2f kgf cm\n', ...
        max(abs(Tsh))/0.0980665, Vbat, kt*G*(Vbat/Ra - Inl)/0.0980665, sqrt(mean(Tsh.^2))/0.0980665);
fprintf('  peak current %.2f A (limit = stall %.2f A), RMS current %.2f A (datasheet loaded current 0.35 A)\n', ...
        max(abs(Ic(:))), mot.I_stall, sqrt(mean(Ic(:).^2)));

%% 8. 3-D animation of the URDF robot (pose comes from the simulation above)
if animate && showPlots, animateURDF(res, x, y, lanes, obs); end

%% ===================== functions =====================
function Xd = robot(X, U, P)
% Differential-drive dynamics (WP02 Newton-Euler about the axle midpoint, COM offset d)
v = X(4);  Om = X(5);
w = [v + P.b*Om/2; v - P.b*Om/2]/P.r;                    % wheel speeds [rad/s]
M = P.kt*((U - P.ke*w)/P.Ra - P.Inl*tanh(w/0.5)) - P.Trr*tanh(w/0.5);  % motor output - rolling resistance
vd  = ((M(1) + M(2))/P.r + P.m*P.d*Om^2)/P.m_eq;
Omd = (P.b/(2*P.r)*(M(1) - M(2)) - P.m*P.d*v*Om)/P.J_eq;
Xd = [v*cos(X(3)); v*sin(X(3)); Om; vd; Omd; w];
end

function V = feedforward(P, v, a, Om, al)
% Inverse dynamics: voltages that produce v, a, Omega, dOmega/dt on the nominal model
w = [v + P.b*Om/2; v - P.b*Om/2]/P.r;
S = P.r*(P.m_eq*a - P.m*P.d*Om^2);
D = 2*P.r/P.b*(P.J_eq*al + P.m*P.d*v*Om);
M = [S + D; S - D]/2 + P.Trr*tanh(w/0.5);                % required motor output torque
V = P.Ra*(M/P.kt + P.Inl*tanh(w/0.5)) + P.ke*w;
end

function [A, B] = linModel(P, v)
% Linearised error dynamics on a straight path at speed v
c = 2*P.kt*P.ke/P.Ra;                                    % back-EMF damping (both wheels)
A = [0 v 0 0;  0 0 0 1;  0 0 -c/(P.r^2*P.m_eq) 0;  0 0 0 -(c*(P.b/(2*P.r))^2 + P.m*P.d*v)/P.J_eq];
bv = P.kt/(P.Ra*P.r*P.m_eq);  bo = P.b*P.kt/(2*P.r*P.Ra*P.J_eq);
B = [0 0; 0 0; bv bv; bo -bo];
end

function animateURDF(res, xp, yp, lanes, obs)
% Draw the team URDF meshes (base + wheels) at the simulated poses.
here = fileparts(mfilename('fullpath'));
f = fullfile(here, 'URDF_Files_Autonomous', 'urdf', 'URDF_Files_Autonomous.urdf');
txt = fileread(f);  meshDir = fullfile(here, 'URDF_Files_Autonomous', 'meshes');
pR = jointXYZ(txt, 'Right_Wheel_Joint');  pL = jointXYZ(txt, 'Left_Wheel_Joint');   % wheel joints in base_link
axle = (pR + pL)/2;  r = 0.0325;
fig = figure('Name', 'URDF animation', 'Color', 'w');  ax = axes(fig);  hold(ax, 'on');  axis(ax, 'equal');
for yl = lanes, patch(ax, [0 11 11 0], yl + 0.0095*[-1 -1 1 1], [0 0 0 0]+1e-3, 'k'); end
for i = 1:size(obs,1)
    [Xb, Yb, Zb] = ndgrid([0 0.25], [-0.15 0.15], [0 0.3]);
    patch(ax, 'Vertices', [Xb(:)+obs(i,1), Yb(:)+obs(i,2), Zb(:)], 'Faces', [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6], ...
          'FaceColor', [0.8 0.6 0.3]);
end
plot3(ax, xp, yp, 0*xp + 2e-3, 'b--');  trail = plot3(ax, nan, nan, nan, 'r', 'LineWidth', 1.5);
hBase = hgtransform('Parent', ax);
T0 = makehgtform('translate', -[axle(1) axle(2) axle(3) - r]);  % base_link -> axle midpoint on the ground
hB = hgtransform('Parent', hBase, 'Matrix', T0);  drawMesh(fullfile(meshDir, 'base_link.STL'), hB, [0.75 0.78 0.9]);
hR = hgtransform('Parent', hB);  drawMesh(fullfile(meshDir, 'Right_Wheel_Link.STL'), hR, [0.15 0.15 0.15]);
hL = hgtransform('Parent', hB);  drawMesh(fullfile(meshDir, 'Left_Wheel_Link.STL'), hL, [0.15 0.15 0.15]);
camlight(ax); lighting(ax, 'gouraud'); view(ax, -30, 25); xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]');
phi = cumsum([0; diff(res(:,1))].*[ (res(:,5) + 0.1885*res(:,6)/2), (res(:,5) - 0.1885*res(:,6)/2) ]/r);
for k = 1:5:size(res,1)
    if ~ishghandle(fig), break; end
    set(hBase, 'Matrix', makehgtform('translate', [res(k,2) res(k,3) 0], 'zrotate', res(k,4)));
    % wheel spin about +y = forward roll for both wheels (the URDF's left joint axis is -y)
    set(hR, 'Matrix', makehgtform('translate', pR, 'yrotate', phi(k,1)));
    set(hL, 'Matrix', makehgtform('translate', pL, 'yrotate', phi(k,2)));
    set(trail, 'XData', res(1:k,2), 'YData', res(1:k,3), 'ZData', 0*res(1:k,2) + 3e-3);
    xlim(ax, res(k,2) + [-0.6 0.9]);  ylim(ax, [-0.5 0.5]);  zlim(ax, [0 0.3]);
    title(ax, sprintf('t = %.2f s   v = %.2f m/s   e_y = %.1f mm', res(k,1), res(k,5), 1e3*res(k,11)));
    drawnow limitrate
end
end

function p = jointXYZ(txt, name)
% xyz of a joint origin in the URDF text
tok = regexp(txt, ['name="' name '".*?<origin\s+xyz="([^"]*)"'], 'tokens', 'once');
p = str2num(tok{1}); %#ok<ST2NM>
end

function drawMesh(file, parent, col)
TR = stlread(file);
patch('Parent', parent, 'Vertices', TR.Points, 'Faces', TR.ConnectivityList, ...
      'FaceColor', col, 'EdgeColor', 'none');
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end
