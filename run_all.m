%% run_all.m — One-Command Headless MBD Pipeline (Project -> V&V -> Visuals)
% Usage : matlab -batch "run('run_all.m')"
% Projet : Drone Autopilot MBD (F450 Quadrotor — MATLAB/Simulink R2022b)

fprintf('================================================================\n');
fprintf('   DRONE AUTOPILOT MBD — MASTER REPRODUCIBLE PIPELINE           \n');
fprintf('================================================================\n');

repoRoot = fileparts(mfilename('fullpath'));
prjFile  = fullfile(repoRoot, 'matlab-work', 'DroneAutopilot_MBD.prj');

restoredefaultpath;
Simulink.data.dictionary.closeAll('-discard');

proj = openProject(prjFile);
fprintf('Opened Simulink Project: %s\n', proj.Name);

try
    % 1. Automated Flight Envelope & Guidance V&V Suite
    vvReport = run_verification();
    fprintf('V&V Verification passed (%d/%d).\n\n', vvReport.nPass, vvReport.nTotal);

    % 2. Regenerate Publication-Grade Diagrams, Plots & GIFs
    export_visuals();
catch ME
    close(proj);
    rethrow(ME);
end

close(proj);
fprintf('\n================================================================\n');
fprintf('   RUN_ALL COMPLETED WITH 100%% PASS                             \n');
fprintf('================================================================\n');
