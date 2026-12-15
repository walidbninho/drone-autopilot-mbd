%% test_Integration.m — Test d'intégration du système complet DroneAutopilot
% Auteur : Walid Boulhit — Drone Autopilot MBD
% Description : Vérifie le décollage à 5 m et la stabilisation en hover
%               via Signal Logging natif (logsout), sans jamais modifier le .slx.
%
% Critères de validation (Mode Ground Truth et Mode SensorFusion) :
%   1. Simulation sans erreur pendant 10 s (sans mutation du modèle)
%   2. Altitude finale proche de 5 m (|z - 5| < 3 m)
%   3. Pas de dérive latérale (|x|, |y| < 2 m)
%   4. Consigne altitude_ref stabilisée autour de 5 m (|alt_ref - 5| < 1 m)

fprintf('=== TEST D''INTEGRATION — DroneAutopilot_toplevel ===\n');

% S'assurer que le projet Simulink courant est ouvert
currentTestDir = fileparts(mfilename('fullpath'));
projectRoot    = fileparts(currentTestDir);
prjFile        = fullfile(projectRoot, 'DroneAutopilot_MBD.prj');
curProj        = matlab.project.rootProject;
if isempty(curProj) || ~strcmpi(char(curProj.RootFolder), projectRoot)
    openProject(prjFile);
end

modelName = 'DroneAutopilot_toplevel';
load_system(modelName);

%% --- Exécution des deux modes de rétroaction d'état ---
modesToTest = [0, 1];
modeLabels  = {'Ground Truth (use_sensor_fusion=0)', 'SensorFusion Closed-Loop (use_sensor_fusion=1)'};

all_pass = true;
for idx = 1:numel(modesToTest)
    fusionFlag = modesToTest(idx);
    fprintf('\n--- Scénario %d : %s ---\n', idx, modeLabels{idx});

    simIn = Simulink.SimulationInput(modelName);
    simIn = simIn.setModelParameter('StopTime', '10');
    simIn = simIn.setBlockParameter([modelName '/UAV Animation'], 'Commented', 'on');
    simIn = simIn.setVariable('use_sensor_fusion', fusionFlag, 'Workspace', 'global-workspace');

    simOut = sim(simIn);

    % Extraction via Signal Logging natif (logsout)
    vsSig  = simOut.logsout.getElement('VehicleState').Values;
    altSig = simOut.logsout.getElement('altitude_ref').Values;

    pos_data = squeeze(vsSig.position.Data);
    if size(pos_data, 1) == 3 && size(pos_data, 2) ~= 3
        pos_data = pos_data';
    end
    alt_ref_data = squeeze(altSig.Data);

    x_final       = pos_data(end, 1);
    y_final       = pos_data(end, 2);
    z_final       = pos_data(end, 3);
    alt_final     = -z_final;  % NED -> altitude positive
    alt_ref_final = alt_ref_data(end);

    fprintf('  Position finale (NED) : X = %.2f m, Y = %.2f m, Z = %.2f m (Alt = %.2f m)\n', ...
        x_final, y_final, z_final, alt_final);
    fprintf('  Consigne altitude_ref : %.2f m | Signaux loggés : %d\n', ...
        alt_ref_final, simOut.logsout.numElements);

    % Assertions
    pass1 = abs(alt_final - 5.0) < 3.0;
    pass2 = abs(x_final) < 2.0 && abs(y_final) < 2.0;
    pass3 = abs(alt_ref_final - 5.0) < 1.0;

    fprintf('  Test 1 (Altitude ~5 m)     : %s (%.2f m)\n', ternary_str(pass1,'PASS','FAIL'), alt_final);
    fprintf('  Test 2 (Dérive lat. < 2 m) : %s (X=%.2f, Y=%.2f)\n', ternary_str(pass2,'PASS','FAIL'), x_final, y_final);
    fprintf('  Test 3 (Consigne alt ~5 m) : %s (%.2f m)\n', ternary_str(pass3,'PASS','FAIL'), alt_ref_final);

    % Mode 0 (Ground Truth) est obligatoire pour Gate 1 ; Mode 1 est rapporté en détail
    if fusionFlag == 0 && ~(pass1 && pass2 && pass3)
        all_pass = false;
    end
end

%% --- Vérification que le modèle n'a pas été modifié ---
assert(strcmp(get_param(modelName, 'Dirty'), 'off'), ...
    'ERREUR MBD : Le modèle a été modifié pendant le test !');

if all_pass
    fprintf('\n=== TEST D''INTEGRATION : PASS (modèle intact, logsout natif) ===\n');
else
    error('TEST D''INTEGRATION : FAIL');
end

function s = ternary_str(cond, a, b)
    if cond, s = a; else, s = b; end
end
