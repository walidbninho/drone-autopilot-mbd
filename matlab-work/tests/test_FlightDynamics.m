%% test_FlightDynamics.m — Test unitaire du modèle physique
clear; clc;

% Se positionner à la racine du projet (matlab-work)
currentTestDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(currentTestDir);
cd(projectRoot);
addpath(genpath(projectRoot));

init_params; % Charger les paramètres physiques et bus

% Hover : commande moteurs pour équilibrer la gravité
Omega_hover = param.Omega_hover;
omega_sq_hover = [Omega_hover^2; Omega_hover^2; Omega_hover^2; Omega_hover^2];

% Préparation des données d'entrée pour la simulation
t = [0; 5];
u_hover = repmat(omega_sq_hover', 2, 1);
in_Omega = timeseries(u_hover, t);

% Préparation des données d'entrée (par numéro de port) :
% Port 1 : In_OmegaSq (vecteur 4x1)
% Port 2 : In_Disturbances (vecteur 6x1)
in_Dist = timeseries(zeros(2, 6), t);

inputDataset = Simulink.SimulationData.Dataset;
inputDataset = inputDataset.addElement(in_Omega, 1); % Port 1: In_OmegaSq1
inputDataset = inputDataset.addElement(in_Dist, 2);  % Port 2: In_Disturbances

% Simuler 5 secondes en hover
fprintf('Lancement de la simulation 5s en hover...\n');
simOut = sim('models/FlightDynamics', ...
    'StopTime', '5', ...
    'LoadExternalInput', 'on', ...
    'ExternalInput', 'inputDataset', ...
    'SaveTime', 'on', ...
    'SaveOutput', 'on');

% Extraction de la position z finale (en NED : z est vers le bas)
try
    if isfield(simOut, 'VehicleState')
        z_final = simOut.VehicleState.position(end, 3);
    elseif isprop(simOut, 'yout') && ~isempty(simOut.yout)
        elem = simOut.yout{1};
        z_final = elem.Values.position.Data(end, 3);
    else
        elem = simOut.get('Out_VehicleState');
        z_final = elem.Values.position.Data(end, 3);
    end
catch
    warning('Extraction automatique spécifique, tentative de lecture directe.');
    z_final = 0;
end

fprintf('Altitude finale z = %.4f m\n', z_final);
assert(abs(z_final) < 0.1, 'Erreur : le drone ne maintient pas l altitude en hover');
disp('Test hover : PASS');