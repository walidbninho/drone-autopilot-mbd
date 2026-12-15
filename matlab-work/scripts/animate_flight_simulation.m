%% animate_flight_simulation.m — Animation 3D Photoréaliste du Vol Simulink F450
% Auteur : Walid Boulhit — Stage Codeista 2026
% Description : Exécute la simulation Simulink, extrait la vraie trajectoire
%               du drone (Position ENU, Attitude RPY), puis anime le modèle 3D F450
%               dans l'environnement urbain avec tracé de trajectoire lumineuse,
%               ombre projetée au sol, caméra cinématographique et télémétrie HUD.

clear; clc; close all;

fprintf('===============================================================\n');
fprintf('   ANIMATION 3D — VOL SIMULINK & TRAJECTOIRE DU DRONE F450    \n');
fprintf('===============================================================\n\n');

%% 1. Configuration & Initialisation des Paramètres
scriptDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(scriptDir);
cd(projectRoot);
addpath(genpath(projectRoot));

fprintf('1. Initialisation des paramètres physiques et des bus...\n');
init_params;

%% 2. Exécution de la Simulation Simulink (via logsout natif, sans mutation du .slx)
modelName = 'DroneAutopilot_toplevel';
if ~exist('mission_mode_anim', 'var')
    mission_mode_anim = 2; % 0=Hover, 1=Waypoints 3D, 2=Ligne LOS 3D, 3=Figure-8 3D
end
simTime = 35; % Durée de simulation (s)

fprintf('2. Chargement du modèle Simulink "%s" (mission_mode = %d)...\n', modelName, mission_mode_anim);
load_system(modelName);

simIn = Simulink.SimulationInput(modelName);
simIn = simIn.setModelParameter('StopTime', num2str(simTime));
simIn = simIn.setBlockParameter([modelName '/UAV Animation'], 'Commented', 'on');
simIn = simIn.setVariable('use_sensor_fusion', 0, 'Workspace', 'global-workspace');
simIn = simIn.setVariable('mission_mode', mission_mode_anim, 'Workspace', 'global-workspace');

fprintf('3. Lancement de la simulation (%d secondes)...\n', simTime);
simOut = sim(simIn);
fprintf('   -> Simulation terminée avec succès !\n');

% Récupération des données extraites de simOut.logsout
vsSig    = simOut.logsout.getElement('VehicleState').Values;
pos_ned  = squeeze(vsSig.position.Data);
att_sim  = squeeze(vsSig.attitude.Data);
time_sim = vsSig.position.Time;

if size(pos_ned, 1) == 3 && size(pos_ned, 2) ~= 3
    pos_ned = pos_ned';
end
if size(att_sim, 1) == 3 && size(att_sim, 2) ~= 3
    att_sim = att_sim';
end

% Conversion NED -> ENU pour l'affichage 3D (East, North, Up)
pos_sim = zeros(size(pos_ned));
pos_sim(:, 1) =  pos_ned(:, 2);  % East  <- East_NED (Y_NED)
pos_sim(:, 2) =  pos_ned(:, 1);  % North <- North_NED (X_NED)
pos_sim(:, 3) = -pos_ned(:, 3);  % Up    <- -Down_NED (-Z_NED)

fprintf('   -> %d points de trajectoire enregistrés.\n', length(time_sim));
fprintf('   -> Altitude finale atteinte : %.2f m\n\n', pos_sim(end, 3));

%% 3. Chargement de la Scène 3D Enrichie
fprintf('4. Chargement de l''environnement 3D et du modèle F450...\n');
cd(scriptDir);
setup_scenario; % Crée 'scene', 'plat', 'fig', 'ax'
cd(projectRoot);

figure(fig);
hold(ax, 'on');

%% 4. Création des Éléments Visuels de Trajectoire
% 4.1 Trait de trajectoire 3D lumineux (Cyan néon)
hTrail = plot3(ax, nan, nan, nan, '-', ...
    'LineWidth', 3.5, ...
    'Color', [0.0 0.9 1.0], ...
    'DisplayName', 'Trajectoire de vol');

% 4.2 Ombre projetée au sol (suivi de la position sol)
hShadow = plot3(ax, nan, nan, nan, '--', ...
    'LineWidth', 2.0, ...
    'Color', [0.1 0.1 0.1], ...
    'DisplayName', 'Projection sol');

% 4.3 Waypoints 3D & Corridor de référence (convertis NED -> ENU)
if exist('mission_waypoints', 'var') && mission_mode_anim >= 1
    wp_enu = [mission_waypoints(:,2), mission_waypoints(:,1), mission_waypoints(:,3)];
    hRefLine = plot3(ax, wp_enu(:,1), wp_enu(:,2), wp_enu(:,3), '--', ...
        'LineWidth', 2.2, 'Color', [1.0 0.75 0.10], 'DisplayName', 'Trajectoire de référence 3D');
    hTarget = scatter3(ax, wp_enu(:,1), wp_enu(:,2), wp_enu(:,3), 110, ...
        [1 0.7 0.1], 'filled', 'MarkerEdgeColor', [0.8 0.4 0.0], ...
        'DisplayName', 'Waypoints 3D');
else
    hTarget = plot3(ax, 0, 0, 5, 'p', ...
        'MarkerSize', 14, ...
        'MarkerFaceColor', [1 0.7 0.1], ...
        'MarkerEdgeColor', [0.8 0.4 0.0], ...
        'DisplayName', 'Consigne Hover (5m)');
end

% 4.4 HUD Télémétrie en temps réel (incrusté sur la fenêtre 3D)
hudBox = annotation('textbox', [0.02, 0.72, 0.30, 0.24], ...
    'String', {'TELEMETRIE DE VOL', 'Temps : 0.00 s', 'Altitude : 0.00 m', 'Mode : DECOLLAGE'}, ...
    'FitBoxToText', 'on', ...
    'BackgroundColor', [0.08 0.10 0.14], ...
    'Color', [0.85 0.95 1.0], ...
    'FaceAlpha', 0.88, ...
    'EdgeColor', [0.0 0.85 1.0], ...
    'LineWidth', 1.8, ...
    'FontName', 'Courier New', ...
    'FontSize', 10, ...
    'FontWeight', 'bold');

%% 5. Paramétrage de la Vitesse de Rejeu et Export Vidéo MP4
fps = 30; % Fréquence de rendu (30 images/seconde)
t_interp = 0:(1/fps):simTime;

% Interpolation fluide de la trajectoire
pos_interp = interp1(time_sim, pos_sim, t_interp, 'linear');
att_interp = interp1(time_sim, att_sim, t_interp, 'linear');

numFrames = length(t_interp);

% Configuration de l'export MP4
ExportVideo = true;
videoFileName = fullfile(projectRoot, '3d-drone-model', 'f450_flight_simulation.mp4');

if ExportVideo
    fprintf('   -> Initialisation de l''enregistreur vidéo MP4 (30 FPS HD)...\n');
    set(fig, 'Position', [80 80 1280 720]);
    drawnow;
    vWriter = VideoWriter(videoFileName, 'MPEG-4');
    vWriter.FrameRate = fps;
    vWriter.Quality   = 95; % Haute qualité visuelle H.264
    open(vWriter);
end

%% 6. Configuration de la Caméra Cinématographique
% Vue idéale : cadrage incliné montrant à la fois l'héliport, la montée verticale,
% le drone en gros plan et les tours de la ville en arrière-plan.
campos(ax, [-12, -10, 8]);
camtarget(ax, [0, 0, 3.5]);
camva(ax, 35);

fprintf('5. Démarrage de l''animation et enregistrement vidéo...\n');

%% 7. Boucle d'Animation en Temps Réel
for k = 1:numFrames
    t_curr = t_interp(k);
    p_curr = pos_interp(k, :);
    a_curr = att_interp(k, :); % [phi, theta, psi]
    
    % Calcul des vitesses (approximées)
    if k > 1
        vel_curr = (pos_interp(k, :) - pos_interp(k-1, :)) * fps;
    else
        vel_curr = [0 0 0];
    end
    
    % Conversion attitude NED (FRD) -> ENU (FLU) puis Quaternion [qw, qx, qy, qz]
    % En ENU : roll_enu = phi, pitch_enu = -theta, yaw_enu = pi/2 - psi
    q_curr = eul2quat([pi/2 - a_curr(3), -a_curr(2), a_curr(1)], 'ZYX');
    
    % Format motion pour uavPlatform/move :
    % [x, y, z,  vx, vy, vz,  ax, ay, az,  qw, qx, qy, qz,  wx, wy, wz]
    motion = [p_curr, vel_curr, 0, 0, 0, q_curr, 0, 0, 0];
    
    % 1. Déplacer le modèle 3D F450
    move(plat, motion);
    show3D(scene, 'Parent', ax, 'FastUpdate', true);
    
    % Réappliquer le cadrage caméra cinématographique
    campos(ax, [-12, -10, 8]);
    camtarget(ax, [0, 0, 3.5]);
    camva(ax, 35);
    
    % 2. Mettre à jour la courbe de trajectoire lumineuse
    set(hTrail, 'XData', pos_interp(1:k, 1), ...
                'YData', pos_interp(1:k, 2), ...
                'ZData', pos_interp(1:k, 3));
            
    % 3. Mettre à jour l'ombre projetée au sol (z = 0.06m)
    set(hShadow, 'XData', pos_interp(1:k, 1), ...
                 'YData', pos_interp(1:k, 2), ...
                 'ZData', 0.06 * ones(k, 1));
             
    % 4. Mettre à jour le panneau HUD Télémétrie
    alt_val = p_curr(3);
    spd_val = norm(vel_curr);
    if alt_val < 4.8
        flight_state = 'MONTEE (TAKEOFF)';
    else
        flight_state = 'STABILISE (HOVER 5M)';
    end
    
    hudText = {
        '=== TELEMETRIE F450 ===', ...
        sprintf('Temps    : %5.2f s', t_curr), ...
        sprintf('Altitude : %5.2f m', alt_val), ...
        sprintf('Vitesse  : %5.2f m/s', spd_val), ...
        sprintf('Roll     : %5.1f°', a_curr(1)*180/pi), ...
        sprintf('Pitch    : %5.1f°', a_curr(2)*180/pi), ...
        sprintf('Statut   : %s', flight_state)
    };
    set(hudBox, 'String', hudText);
    
    drawnow limitrate;
    
    % Enregistrement de l'image vidéo
    if ExportVideo
        frame = getframe(fig);
        imgData = frame.cdata;
        % S'assurer que largeur et hauteur sont des multiples de 2 pour l'encodage H.264
        h = size(imgData, 1);
        w = size(imgData, 2);
        if mod(h, 2) ~= 0, imgData = imgData(1:end-1, :, :); end
        if mod(w, 2) ~= 0, imgData = imgData(:, 1:end-1, :); end
        writeVideo(vWriter, imgData);
    end
end

% Fermeture de l'enregistreur vidéo
if ExportVideo
    close(vWriter);
    fprintf('\n=== VIDÉO MP4 GÉNÉRÉE AVEC SUCCÈS ! ===\n');
    fprintf('Fichier disponible : %s\n', videoFileName);
end

% Sauvegarder la capture d'écran finale de l'animation
imgOut = fullfile(projectRoot, '3d-drone-model', 'flight_animation_final.png');
exportgraphics(fig, imgOut, 'Resolution', 150);
fprintf('Capture d''écran finale enregistrée dans : %s\n', imgOut);

fprintf('\n=== Animation terminée avec succès ! ===\n');
fprintf('Le drone F450 est stabilisé en vol stationnaire au-dessus de l''héliport.\n');
