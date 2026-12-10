%WP04_RUNBASELINE Step 0 reference numbers: controller C1 on Task 1 and Task 2 (gear 1:10.65,
% added mass 0.4 kg, v_max 1.4 m/s from robot_params.yaml). Prints one readable table.
here = fileparts(mfilename('fullpath'));  addpath(fullfile(here, 'wp04_lib'));
fprintf('\n%-6s %8s %9s %10s %11s %8s %6s %7s %8s %7s\n', 'task', 'T [s]', 'ey RMS', 'ey peak', 'epsi peak', ...
        'contacts', 'coll.', 'sat [s]', 'Ipk [A]', 'Irms [A]');
fprintf('%-6s %8s %9s %10s %11s %8s %6s %7s %8s %7s\n', '', '', '[mm]', '[mm]', '[deg]', '', '', '', '', '');
for task = 1:2
    [~, M] = wp04_sim(task);
    fprintf('%-6d %8.2f %9.2f %10.2f %11.2f %8d %6d %7.2f %8.2f %7.2f\n', task, M.T_finish, M.ey_rms_mm, ...
            M.ey_peak_mm, M.epsi_peak_deg, M.contacts, M.collisions, M.sat_time_s, M.I_peak_A, M.I_rms_A);
end
