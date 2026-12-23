function C = c1LogCommand(C, t, U)
%C1LOGCOMMAND Remember every command sent [t V_R V_L]: the predictor needs those still in the
% actuation pipeline. Keeps the last 0.5 s.
C.cmd = [C.cmd; t U(:).'];
C.cmd = C.cmd(C.cmd(:,1) >= t - 0.5, :);
end
