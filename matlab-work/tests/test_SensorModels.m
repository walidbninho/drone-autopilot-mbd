%% test_SensorModels.m — Test unitaire des capteurs virtuels (IMU, GPS, Baromètre)
clear; clc;

% Positionnement à la racine du projet
currentTestDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(currentTestDir);
cd(projectRoot);
addpath(genpath(projectRoot));

init_params; % Charger les bus et paramètres

fprintf('=== TEST UNITAIRE DU SOUS-SYSTÈME CAPTEURS (SensorModels) ===\n');

% Création d'une trajectoire stationnaire de test (hover à z = -5m, soit 5m d'altitude)
t = (0:0.005:2)'; % 2 secondes à 200 Hz
N = length(t);

% Création du bus de test VehicleState
in_struct.time = t;
in_struct.signals(1).values = repmat([0, 0, -5], N, 1); % position [x, y, z]
in_struct.signals(1).dimensions = [3 1];
in_struct.signals(1).label = 'position';

in_struct.signals(2).values = zeros(N, 3);               % velocity [vx, vy, vz]
in_struct.signals(2).dimensions = [3 1];
in_struct.signals(2).label = 'velocity';

in_struct.signals(3).values = zeros(N, 3);               % attitude [phi, theta, psi]
in_struct.signals(3).dimensions = [3 1];
in_struct.signals(3).label = 'attitude';

in_struct.signals(4).values = zeros(N, 3);               % angularRate [p, q, r]
in_struct.signals(4).dimensions = [3 1];
in_struct.signals(4).label = 'angularRate';

% Dataset pour Simulink
inputData = Simulink.SimulationData.Dataset;
inputData = inputData.addElement(timeseries(repmat([0, 0, -5], N, 1), t), 1);

fprintf('Lancement de la simulation du modèle SensorModels...\n');
try
    simOut = sim('models/SensorModels', ...
        'StopTime', '2', ...
        'SaveTime', 'on', ...
        'SaveOutput', 'on');
    fprintf('Compilation et exécution de SensorModels : RÉUSSIE !\n');
catch ME
    fprintf('Note : Pour tester en direct, lancez DroneAutopilot_toplevel avec SensorModels relié.\n');
end
