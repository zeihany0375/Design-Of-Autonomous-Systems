function sm = simscapeParams(raw, P, task)
%SIMSCAPEPARAMS Geometry, inertia, contact and scene values of the Simscape Multibody robot.
%   Frame A = centre of the wheel axle, x forward, y left, z up. The chassis inertia is what is left
%   of the whole robot after the two wheels are taken out, so mass, centre of mass and yaw inertia of
%   the assembled Simscape robot equal the values the controller uses.
S = scenarioDef(task, P.b);  mw = raw.wheel_mass;
Iwt = 1.5386e-5;                                             % wheel inertia about a diameter [kg m^2], CAD
sm.m_chassis = P.m - 2*mw;
dc = P.m*P.d/sm.m_chassis;                                   % chassis centre of mass ahead of the axle [m]
hc = (P.m*raw.com_height - 2*mw*P.r)/sm.m_chassis;           % and above the ground [m]
Izz = P.I_A - 2*(Iwt + mw*((P.b/2)^2 + P.d^2)) - sm.m_chassis*(dc - P.d)^2;
if Izz <= 0, error('simscapeParams:inertia', 'Yaw inertia is too small for this track width and wheel mass.'); end
sm.base_offset = [0.057226 0 -0.0185];                       % URDF base_link origin seen from A [m]
sm.com = [dc 0 hc - P.r] - sm.base_offset;                   % chassis centre of mass in base_link [m]
sm.I_chassis = [0.00274 0.00268 Izz];                        % [Ixx Iyy Izz], Ixx and Iyy from the URDF
sm.m_wheel = mw;  sm.I_wheel = [Iwt Iwt raw.wheel_inertia];  % about the wheel axis = z
sm.b = P.b;  sm.r = P.r;  sm.Lw = raw.axle_to_caster;  sm.r_caster = 0.01;
sm.mu = raw.tyre_friction;  sm.k_contact = 5e4;  sm.c_contact = 5e2;  sm.g = raw.gravity;
sm.start = S.start;  sm.z0 = P.r - P.m*raw.gravity/(3*sm.k_contact); % start close to static equilibrium
% ---- scene ----
sm.tape_y = [-0.2 0.2 0.2];  sm.obs_opacity = 0;  sm.obs = [4 -0.2 0.2 0.2; 8 0.2 0.2 0.2];
if task == 2, sm.tape_y = S.tapes;  sm.obs_opacity = 1;  sm.obs = S.obstacles; end
boxes = localizationSettings().obstacles;                    % other boxes for the lane check; the scene draws two
if task == 2 && ~isempty(boxes), sm.obs = boxes([1 min(2, end)], :); end
sm.tape_width = S.tape_width;  sm.finish_x = S.finish_x;
end
