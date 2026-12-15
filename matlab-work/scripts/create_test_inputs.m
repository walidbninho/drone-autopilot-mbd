%% create_test_inputs.m — Génération des signaux de test pour Simulink Test
% Auteur : Walid Boulhit — Stage Codeista 2026

scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(scriptDir);
dataDir = fullfile(projectRoot, 'data');
if ~exist(dataDir, 'dir')
    mkdir(dataDir);
end

Ts = 0.005;  % 200 Hz
t = (0:Ts:10)';

%% 1. TC_ATT_01 — Echelon de Roulis (Roll Step 10° à t = 1s)
phi_ref_data = zeros(size(t));
phi_ref_data(t >= 1) = 10 * pi/180;  % 10° en radians
phi_ref_ts = timeseries(phi_ref_data, t, 'Name', 'phi_ref');
save(fullfile(dataDir, 'test_inputs_TC_ATT_01.mat'), 'phi_ref_ts');

%% 2. TC_ATT_02 — Echelon de Tangage (Pitch Step 10° à t = 1s)
theta_ref_data = zeros(size(t));
theta_ref_data(t >= 1) = 10 * pi/180;  % 10° en radians
theta_ref_ts = timeseries(theta_ref_data, t, 'Name', 'theta_ref');
save(fullfile(dataDir, 'test_inputs_TC_ATT_02.mat'), 'theta_ref_ts');

%% 3. TC_ATT_03 — Echelon de Lacet (Yaw Step 20° à t = 1s)
psi_ref_data = zeros(size(t));
psi_ref_data(t >= 1) = 20 * pi/180;  % 20° en radians
psi_ref_ts = timeseries(psi_ref_data, t, 'Name', 'psi_ref');
save(fullfile(dataDir, 'test_inputs_TC_ATT_03.mat'), 'psi_ref_ts');

%% 4. TC_ALT_01 — Echelon d'Altitude (Altitude Step 2m à t = 1s)
z_ref_data = zeros(size(t));
z_ref_data(t >= 1) = 2.0;  % 2 mètres
z_ref_ts = timeseries(z_ref_data, t, 'Name', 'altitude_ref');
save(fullfile(dataDir, 'test_inputs_TC_ALT_01.mat'), 'z_ref_ts');

fprintf('Signaux de test générés avec succès dans %s\n', dataDir);
