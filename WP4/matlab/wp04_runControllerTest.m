%WP04_RUNCONTROLLERTEST Run the original WP04_Simple/ControllerTest.m once per task at gear 1:10.65 and
% v_max 1.4 m/s (Step 0 of the plan) and save its result matrix as CSV in WP4/results/logs/.
% The figure is drawn by Python (tools/make_plots.py): on this PC MATLAB's print/exportgraphics
% never return in -batch mode, so no MATLAB figures are exported.
% Note: ControllerTest.m has its own motor data and no added mass, so its numbers differ from wp04_sim.
here = fileparts(mfilename('fullpath'));
src = fullfile(here, '..', 'WP04_Simple', 'WP04_Simple');
out = fullfile(here, '..', 'results', 'logs');
header = ['time_s,x_m,y_m,psi_rad,v_mps,omega_radps,x_ref_m,y_ref_m,v_ref_mps,omega_ref_radps,e_y_m,e_psi_rad,' ...
          'e_v_mps,e_omega_radps,V_R_V,V_L_V,T_R_Nm,T_L_Nm,w_R_radps,w_L_radps,I_R_A,I_L_A'];
for task = {'task1', 'task2'}
    OVR = struct('scenario', task{1}, 'gear_ratio', 10.65, 'v_max', 1.4, 'animate', false, 'showPlots', false);
    run(fullfile(src, 'ControllerTest.m'));
    file = fullfile(out, ['controllertest_' task{1} '.csv']);
    fid = fopen(file, 'w');  fprintf(fid, '%s\n', header);  fclose(fid);
    writematrix(res, file, 'WriteMode', 'append');
    fprintf('ControllerTest %s: finish %.2f s, peak e_y %.2f mm -> %s\n', task{1}, T_finish, 1e3*max(abs(ey)), file);
end
