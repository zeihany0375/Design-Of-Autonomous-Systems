%WP04_RUNCONTROLLERTEST Run the original WP04_Simple/ControllerTest.m once per task at gear 1:10.65 and
% v_max 1.4 m/s, and save its result figure to WP4/results/plots/ (Step 0 of the plan).
% Note: ControllerTest.m has its own motor data and no added mass, so its numbers differ from wp04_sim.
here = fileparts(mfilename('fullpath'));
set(groot, 'defaultFigureVisible', 'off');   % batch mode: draw off-screen
src = fullfile(here, '..', 'WP04_Simple', 'WP04_Simple');
out = fullfile(here, '..', 'results', 'plots');
for task = {'task1', 'task2'}
    close all;  fprintf('running ControllerTest %s ...\n', task{1});
    OVR = struct('scenario', task{1}, 'gear_ratio', 10.65, 'v_max', 1.4, 'animate', false, 'showPlots', true); %#ok<NASGU>
    run(fullfile(src, 'ControllerTest.m'));
    f = findobj('Type', 'figure', 'Name', 'Controller test');
    exportgraphics(f, fullfile(out, ['controllertest_' task{1} '.png']), 'Resolution', 150);
    fprintf('ControllerTest %s: finish %.2f s, peak e_y %.2f mm\n', task{1}, T_finish, 1e3*max(abs(ey)));
end
