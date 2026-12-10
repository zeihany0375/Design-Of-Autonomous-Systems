function U = appliedCommand(cmd, t, T_act)
%APPLIEDCOMMAND Voltage acting on the motors at time t [s].
%   cmd = [t_issue V_R V_L; ...] ascending. A command acts T_act [s] after it was issued.
k = find(cmd(:,1) + T_act <= t + 1e-9, 1, 'last');
if isempty(k), U = [0; 0]; else, U = cmd(k, 2:3).'; end
end
