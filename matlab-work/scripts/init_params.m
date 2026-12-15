%% init_params.m — Paramètres physiques, bus et Data Dictionary du drone quadrotor
% Auteur : Walid Boulhit — Drone Autopilot MBD
% Description : Initialise tous les paramètres, Bus Objects et synchronise DroneParams.sldd

%% ── Paramètres de configuration MBD ────────────────────────
if ~exist('use_sensor_fusion', 'var')
    use_sensor_fusion = 0; % 0 = Vérité terrain (FlightDynamics), 1 = Boucle fermée SensorFusion
end
if ~exist('mission_mode', 'var')
    mission_mode = 0;      % 0 = Hover baseline, 1 = Waypoints 3D, 2 = Ligne LOS, 3 = Figure-8
end
if ~exist('mission_waypoints', 'var')
    % Waypoints 3D [x_N, y_E, alt_Up] en mètres (décollage -> montée 7m -> 9m -> 6m)
    mission_waypoints = [
         0,  0, 5;
        12,  0, 7;
        12, 12, 9;
         0, 12, 6
    ];
end

%% ── Paramètres mécaniques ──────────────────────────────────
param.m    = 1.0;          % Masse totale (kg)
param.l    = 0.25;         % Longueur du bras (m)
param.g    = 9.81;         % Accélération gravitationnelle (m/s²)

%% ── Matrice d'inertie ──────────────────────────────────────
param.Ixx  = 8.2e-3;       % Inertie en roulis   (kg·m²)
param.Iyy  = 8.2e-3;       % Inertie en tangage  (kg·m²)
param.Izz  = 14.9e-3;      % Inertie en lacet    (kg·m²)
param.I    = diag([param.Ixx, param.Iyy, param.Izz]);

%% ── Paramètres aérodynamiques ──────────────────────────────
param.kT   = 3.13e-5;      % Coefficient de poussée (N·s²/rad²)
param.kM   = 7.5e-7;       % Coefficient de couple  (N·m·s²/rad²)

%% ── Vitesse de rotation en hover ───────────────────────────
param.Omega_hover = sqrt(param.m * param.g / (4 * param.kT));
fprintf('Omega hover = %.1f rad/s = %.1f RPM\n', ...
        param.Omega_hover, param.Omega_hover*60/(2*pi));

%% ── Variables scalaires pour blocs Simulink (Newton/Euler) ───
m   = param.m;
g   = param.g;
l   = param.l;
Ixx = param.Ixx;
Iyy = param.Iyy;
Izz = param.Izz;
kT  = param.kT;
kM  = param.kM;

%% ── Gains PID — Boucle interne (attitude, 200 Hz, calés sur Ixx/Iyy/Izz) ──
PID.roll.Kp  = 0.85;  PID.roll.Ki  = 0.08;  PID.roll.Kd  = 0.14;
PID.pitch.Kp = 0.85;  PID.pitch.Ki = 0.08;  PID.pitch.Kd = 0.14;
PID.yaw.Kp   = 0.55;  PID.yaw.Ki   = 0.04;  PID.yaw.Kd   = 0.15;

%% ── Gains PID — Boucle externe (altitude 50 Hz, position 50 Hz) ───────────
PID.alt.Kp   = 6.0;   PID.alt.Ki   = 1.2;   PID.alt.Kd   = 4.2;
PID.x.Kp     = 1.10;  PID.x.Ki     = 0.25;  PID.x.Kd     = 1.80;
PID.y.Kp     = 1.10;  PID.y.Ki     = 0.25;  PID.y.Kd     = 1.80;

%% ── Limites de saturation ──────────────────────────────────
lim.U1_max   = 2 * param.m * param.g;   % Poussée max (N)
lim.U2_max   = 1.0;                     % Couple roulis max (N·m, sans saturation rotor)
lim.U3_max   = 1.0;                     % Couple tangage max (N·m)
lim.U4_max   = 0.5;                     % Couple lacet max (N·m)
lim.v_max    = 3.5;                     % Vitesse max navigation (m/s)

%% ── Définition des Bus Objects Simulink (Vidéo 3) ──────────
% 1. VehicleState (État complet du drone)
clear elems;
elems(1) = Simulink.BusElement; elems(1).Name = 'position';    elems(1).Dimensions = [3 1]; elems(1).DataType = 'double';
elems(2) = Simulink.BusElement; elems(2).Name = 'velocity';    elems(2).Dimensions = [3 1]; elems(2).DataType = 'double';
elems(3) = Simulink.BusElement; elems(3).Name = 'attitude';    elems(3).Dimensions = [3 1]; elems(3).DataType = 'double';
elems(4) = Simulink.BusElement; elems(4).Name = 'angularRate'; elems(4).Dimensions = [3 1]; elems(4).DataType = 'double';
VehicleState = Simulink.Bus;
VehicleState.Description = 'Bus représentant état complet du quadrotor 6DoF';
VehicleState.Elements = elems;

% 2. SensorData (Mesures capteurs brutes ou bruitées)
clear elems;
elems(1) = Simulink.BusElement; elems(1).Name = 'accel';  elems(1).Dimensions = [3 1]; elems(1).DataType = 'double';
elems(2) = Simulink.BusElement; elems(2).Name = 'gyro';   elems(2).Dimensions = [3 1]; elems(2).DataType = 'double';
elems(3) = Simulink.BusElement; elems(3).Name = 'mag';    elems(3).Dimensions = [3 1]; elems(3).DataType = 'double';
elems(4) = Simulink.BusElement; elems(4).Name = 'gpsPos'; elems(4).Dimensions = [3 1]; elems(4).DataType = 'double';
elems(5) = Simulink.BusElement; elems(5).Name = 'gpsVel'; elems(5).Dimensions = [3 1]; elems(5).DataType = 'double';
elems(6) = Simulink.BusElement; elems(6).Name = 'baro';   elems(6).Dimensions = [1 1]; elems(6).DataType = 'double';
SensorData = Simulink.Bus;
SensorData.Description = 'Bus des mesures capteurs IMU, GPS, Magnétomètre et Baromètre';
SensorData.Elements = elems;

% 3. ControlCommands (Commandes virtuelles d forces/moments)
clear elems;
elems(1) = Simulink.BusElement; elems(1).Name = 'U1'; elems(1).Dimensions = [1 1]; elems(1).DataType = 'double';
elems(2) = Simulink.BusElement; elems(2).Name = 'U2'; elems(2).Dimensions = [1 1]; elems(2).DataType = 'double';
elems(3) = Simulink.BusElement; elems(3).Name = 'U3'; elems(3).Dimensions = [1 1]; elems(3).DataType = 'double';
elems(4) = Simulink.BusElement; elems(4).Name = 'U4'; elems(4).Dimensions = [1 1]; elems(4).DataType = 'double';
ControlCommands = Simulink.Bus;
ControlCommands.Description = 'Bus des commandes d allocation U1, U2, U3, U4';
ControlCommands.Elements = elems;

% Sauvegarde dans data/BusDefinitions.mat du projet
scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(scriptDir); % Remonte à matlab-work
dataDir = fullfile(projectRoot, 'data');
if ~exist(dataDir, 'dir')
    mkdir(dataDir);
end
save(fullfile(dataDir, 'BusDefinitions.mat'), 'VehicleState', 'SensorData', 'ControlCommands');

% Synchronisation avec le Simulink Data Dictionary (DroneParams.sldd)
slddPath = fullfile(dataDir, 'DroneParams.sldd');
if exist(slddPath, 'file') == 2
    ddObj = Simulink.data.dictionary.open(slddPath);
    dSection = getSection(ddObj, 'Design Data');
    varsToSync = {'param','m','g','l','Ixx','Iyy','Izz','kT','kM', ...
                  'PID','lim','use_sensor_fusion','mission_mode','mission_waypoints', ...
                  'VehicleState','SensorData','ControlCommands'};
    for idxVar = 1:numel(varsToSync)
        vName = varsToSync{idxVar};
        assignin(dSection, vName, eval(vName));
    end
    saveChanges(ddObj);
    close(ddObj);
end
clear elems scriptDir projectRoot dataDir slddPath ddObj dSection varsToSync idxVar vName;

disp('Paramètres, Bus Objects et DroneParams.sldd chargés avec succès.');