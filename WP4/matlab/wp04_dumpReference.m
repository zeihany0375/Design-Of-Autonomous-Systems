function wp04_dumpReference()
%WP04_DUMPREFERENCE Write MATLAB test vectors for the Python equivalence tests.
%   Function level: inputs and outputs of each wp04_lib function (CSV, Python must match to 1e-9).
%   Closed loop: wp04_sim logs for Task 1 and Task 2 (Python must match U to 1e-3 V on every step).
%   Output folder: src/amr_control/test/data/.
here = fileparts(mfilename('fullpath'));  addpath(fullfile(here, 'wp04_lib'));
out = fullfile(here, '..', '..', 'src', 'amr_control', 'test', 'data');
P = amrParams(fullfile(here, '..', '..', 'src', 'amr_control', 'config', 'robot_params.yaml'));
rng(443);
% ---- derived parameters ----
names = {'m','d','b','r','ke','kt','Ra','Inl','Trr','Vbat','m_eq','J_eq','w_max','v_top'};
vals = cellfun(@(n) P.(n), names);
writecell([{'name', 'value'}; names.', num2cell(vals.')], fullfile(out, 'ref_params.csv'));
% ---- gains ----
wp04_generateGains(fullfile(here, '..', '..', 'src', 'amr_control', 'config', 'robot_params.yaml'), ...
                   fullfile(out, 'ref_lqr_gains.yaml'));
[vG, Kg] = gainSchedule(P);
% ---- feedforward and robot ----
n = 25;  ff = zeros(n, 6);  rb = zeros(n, 16);
for i = 1:n
    in = [1.5*rand, 6*rand - 3, 4*rand - 2, 20*rand - 10];
    ff(i,:) = [in, feedforward(P, in(1), in(2), in(3), in(4)).'];
    X = [randn(3,1); 1.5*rand; 4*rand - 2; randn(2,1)];  U = 20*rand(2,1) - 10;
    rb(i,:) = [X.', U.', robot(X, U, P).'];
end
wcsv(fullfile(out, 'ref_feedforward.csv'), 'v_mps,a_mps2,omega_radps,alpha_radps2,V_R_V,V_L_V', ff);
wcsv(fullfile(out, 'ref_robot.csv'), 'x,y,psi,v,omega,phiR,phiL,V_R,V_L,dx,dy,dpsi,dv,domega,dphiR,dphiL', rb);
% ---- linModel + zohd, interpK, protect ----
lz = zeros(6, 25);  vs = [0.1 0.3 0.7 1.0 1.3 1.6];
for i = 1:6, [A, B] = linModel(P, vs(i)); [Ad, Bd] = zohd(A, B, P.Ts); lz(i,:) = [vs(i), Ad(:).', Bd(:).']; end
wcsv(fullfile(out, 'ref_zoh.csv'), 'v_mps,Ad_colmajor(16),Bd_colmajor(8)', lz);
vk = [-0.1 0 0.05 0.15 0.2 0.5 0.9 1.3 1.4 1.8].';  ik = zeros(numel(vk), 9);
for i = 1:numel(vk), K = interpK(vG, Kg, vk(i)); ik(i,:) = [vk(i), K(:).']; end
wcsv(fullfile(out, 'ref_interpK.csv'), 'v_mps,K_colmajor(8)', ik);
pr = zeros(n, 7);
for i = 1:n
    U = 30*rand(2,1) - 15;  w = 100*rand(2,1) - 50;  [Up, s] = protect(U, w, P);
    pr(i,:) = [U.', w.', Up.', s];
end
wcsv(fullfile(out, 'ref_protect.csv'), 'V_R_in,V_L_in,w_R,w_L,V_R_out,V_L_out,saturated', pr);
% ---- path, profile, reference ----
seg = [0 -0.2 0.1, 1 1.0 0 0, 2 0.8 0.5 0, 3 1.2 0.5 -0.4, 4 2.0 0.35 0, 1 0.7 0 0];
path = buildPath(seg, 0.005);
[v1, d1] = profileGen(path, P, 1, 0);  [v2, d2] = profileGen(path, P, 200, 0.8);
wcsv(fullfile(out, 'ref_path.csv'), 'x_m,y_m,psi_rad,kappa_1pm,dkds_1pm2,s_m,v1_mps,dvds1_1ps,v2_mps,dvds2_1ps', ...
     [path.x path.y path.psi path.kap path.dkds path.s v1 d1 v2 d2]);
writematrix(seg, fullfile(out, 'ref_path_segments.csv'));
pf = zeros(n, 14);
for i = 1:n
    idx0 = randi(numel(path.x));  j = min(numel(path.x), max(1, idx0 + randi([-20 60])));
    X = [path.x(j) + 0.02*randn, path.y(j) + 0.02*randn, path.psi(j) + 0.05*randn, 1.4*rand, randn];
    [idx, ref, e] = pathReference(path, v1, d1, idx0, X);
    pf(i,:) = [idx0, X, idx, ref, e(1:3)];
end
wcsv(fullfile(out, 'ref_pathReference.csv'), 'idx_in,x,y,psi,v,omega,idx_out,v_r,a_r,omega_r,alpha_r,e_y,e_psi,e_v', pf);
% ---- predictState: random buffers ----
pc = zeros(0, 6);
for c = 1:8
    t_now = 2 + 0.01*c;  T_act = 0.01*randi([0 3]);  t_c = t_now - 0.01*randi([0 30]) - 0.001*randi([0 9]);
    te = (t_now - 0.6:0.01:t_now - 0.01*randi([0 2])).';
    enc = [te, 1.0 + 0.3*sin(3*te + c), 0.5*cos(2*te + c)];
    tc = (t_now - 0.5:0.01:t_now).';  cmd = [tc, 8 + randn(numel(tc),1), 8 + randn(numel(tc),1)];
    cam = [t_c, 3*rand, 0.2*randn, 0.1*randn];
    [Xp, pe] = predictState(cam, enc, cmd, P, t_now, T_act);
    pc = [pc; c 0 t_now T_act NaN NaN; c 1 cam; repmat(c, size(enc,1), 1), 2*ones(size(enc,1),1), enc, nan(size(enc,1),1); ...
          repmat(c, size(cmd,1), 1), 3*ones(size(cmd,1),1), cmd, nan(size(cmd,1),1); c 4 Xp(1:4); c 5 Xp(5) pe(1:3); c 6 pe(4) NaN NaN NaN]; %#ok<AGROW>
end
wcsv(fullfile(out, 'ref_predict.csv'), 'case,kind,a,b,c,d', pc);
% ---- closed loop ----
for task = 1:2
    [log, M] = wp04_sim(task);
    L = [log.t log.X log.Xp log.e_true log.ref log.U log.sat log.I log.cam_age log.idx log.mode log.y_path log.U_applied];
    wcsv(fullfile(out, sprintf('ref_closed_loop_task%d.csv', task)), strjoin(closedLoopHeader(), ','), L);
    f = fieldnames(M);
    writecell([{'name','value'}; f, struct2cell(M)], fullfile(out, sprintf('ref_metrics_task%d.csv', task)));
end
fprintf('MATLAB reference vectors written to %s\n', out);
end

function h = closedLoopHeader()
h = {'time_s','x_m','y_m','psi_rad','v_mps','omega_radps','xpred_m','ypred_m','psipred_rad','vpred_mps', ...
     'omegapred_radps','e_y_m','e_psi_rad','e_v_mps','e_omega_radps','v_ref_mps','a_ref_mps2','omega_ref_radps', ...
     'alpha_ref_radps2','V_R_V','V_L_V','saturated','I_R_A','I_L_A','camera_age_s','index','mode','y_path_m', ...
     'V_R_applied_V','V_L_applied_V'};
end

function wcsv(file, header, M)
% CSV with a header row; full double precision.
fid = fopen(file, 'w');  fprintf(fid, '%s\n', header);  fclose(fid);
writematrix(M, file, 'WriteMode', 'append');
end
