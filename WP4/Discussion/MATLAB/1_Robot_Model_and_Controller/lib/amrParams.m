function P = amrParams(src)
%AMRPARAMS Build the controller parameter struct P exactly as amrSim does.
%   P = amrParams(src) takes the struct from RobotParameters.mlx (or a robot_params.yaml file) and derives:
%   added mass (massAdd), equivalent mass m_eq [kg] and inertia J_eq [kg m^2], DC motor constants
%   R_a [ohm], k_t [N m/A], k_e [V s/rad] scaled to the wheel by the gear stage G = 21.3/N,
%   rolling resistance T_rr [N m], top wheel speed w_max [rad/s] and top speed v_top [m/s].
%   Field names (kt, ke, Ra, Inl, Trr, Vbat) are those used by robot/feedforward/linModel.
if isstruct(src), y = src; else, y = readFlatYaml(src); end
% ---- chassis with the added mass (amrSim massAdd: load at the axle, spread over b/2) ----
m0 = y.mass_base;  d0 = y.com_offset_base;  b = y.track_width;
J_ax = y.yaw_inertia_base + m0*d0^2 + y.mass_added*(b/2)^2;   % yaw inertia about the axle centre
m = m0 + y.mass_added;
d = m0*d0/m;                                                 % COM moves towards the axle
I_A = J_ax - m*d^2;
r = y.wheel_radius;  I_w = y.wheel_inertia;  g = y.gravity;
% ---- DC motor from the datasheet (at the 1:21.3 output) ----
T_stall = y.motor_stall_torque_kgcm*0.0980665;               % kgf cm -> N m
Ra = y.motor_rated_voltage/y.motor_stall_current;
kt = T_stall/(y.motor_stall_current - y.motor_noload_current);
ke = (y.motor_rated_voltage - Ra*y.motor_noload_current)/(y.motor_noload_speed_rpm*2*pi/60);
G  = y.motor_gear_ratio/y.total_gear_ratio;                  % speed-up stage: wheel speed x G, torque / G
kt = kt/G;  ke = ke/G;
Inl = y.motor_noload_current;
Trr = r*y.rolling_coefficient*m*g*(1 - d/y.axle_to_caster)/2;  % weight share on each driven wheel
% ---- identified values from the hardware kit replace the datasheet ones ----
if ~isnan(y.identified_R_a), Ra = y.identified_R_a; end
if ~isnan(y.identified_k_t), kt = y.identified_k_t; end
if ~isnan(y.identified_k_e), ke = y.identified_k_e; end
if ~isnan(y.identified_I_0), Inl = y.identified_I_0; end
if ~isnan(y.identified_T_rr), Trr = y.identified_T_rr; end
Vbat = y.battery_voltage;
P = struct('m', m, 'd', d, 'b', b, 'r', r, 'ke', ke, 'kt', kt, 'Ra', Ra, 'Inl', Inl, 'Trr', Trr, ...
           'Vbat', Vbat, 'm_eq', m + 2*I_w/r^2, 'J_eq', I_A + m*d^2 + I_w*b^2/(2*r^2));
P.I_A = I_A;  P.I_w = I_w;  P.Lw = y.axle_to_caster;  P.G = G;  P.I_stall = y.motor_stall_current;
P.w_tanh = y.friction_speed;
P.w_max = y.speed_margin*(Vbat - Ra*(Inl + Trr/kt))/ke;      % top wheel speed at full battery voltage
P.v_max = y.v_max;  P.v_top = min(y.v_max, P.w_max*r);
P.a_max = y.a_max;  P.a_lat = y.a_lat_max;  P.Ts = y.sample_time;
P.Qdiag = 1./[y.allowed_e_y, y.allowed_e_psi_deg*pi/180, y.allowed_e_v, y.allowed_e_omega].^2;
P.Rdiag = 1./[y.allowed_voltage, y.allowed_voltage].^2;
P.vG = linspace(y.schedule_v_min, max(P.v_top, y.schedule_v_floor), y.schedule_points);
end
