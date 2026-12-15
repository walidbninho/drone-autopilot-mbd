%% setup_scenario.m — Environnement 3D Enrichi & Modèle F450 Réaliste
% Projet : Drone Autopilot MBD
% Description : Configuration d'un monde 3D réaliste avec le modèle CAO F450,
%               héliport d'atterrissage, bâtiments urbains, végétation et
%               visualisation de la trajectoire de mission.

clear scene plat; clc;

fprintf('=== Initialisation du Scénario 3D UAV (Modèle F450) ===\n');

%% 1. Localisation et Détection du Modèle STL F450
scriptDir = fileparts(mfilename('fullpath'));
modelDir  = fullfile(scriptDir, '..', '3d-drone-model');

% Choix du fichier STL optimisé pour un affichage fluide et détaillé
stlClean = fullfile(modelDir, 'f450_drone_clean.stl');
stlFast  = fullfile(modelDir, 'f450_drone_fast.stl');
stlOrig  = fullfile(modelDir, 'F450 assembly.stl');

if exist(stlFast, 'file') == 2
    droneStlPath = stlFast;
    fprintf('  -> Modèle 3D sélectionné : f450_drone_fast.stl (Léger & fluide)\n');
elseif exist(stlClean, 'file') == 2
    droneStlPath = stlClean;
    fprintf('  -> Modèle 3D sélectionné : f450_drone_clean.stl (Haute fidélité)\n');
elseif exist(stlOrig, 'file') == 2
    droneStlPath = stlOrig;
    fprintf('  -> Modèle 3D sélectionné : F450 assembly.stl (Original)\n');
else
    droneStlPath = '';
    warning('Fichier STL non trouvé dans 3d-drone-model. Utilisation du quadrotor par défaut.');
end

%% 2. Création de la Scène UAV (uavScenario)
scene = uavScenario( ...
    'UpdateRate', 100, ...                     % Fréquence de rafraîchissement (100 Hz)
    'MaxNumFrames', 2e4, ...                   % Capacité mémoire frames
    'ReferenceLocation', [48.8566, 2.3522, 50]); % Paris, France (lat, lon, alt)

%% 3. Terrain & Sol Réaliste
% 3.1 Pelouse principale (120 m x 120 m)
groundPoly = [-15 -15; 115 -15; 115 115; -15 115];
addMesh(scene, 'Polygon', {groundPoly, [-0.25 0]}, [0.32 0.58 0.28]); % Vert herbe naturel

% 3.2 Allée / Piste de roulage en asphalte
runwayPoly = [-10 -3; 110 -3; 110 3; -10 3];
addMesh(scene, 'Polygon', {runwayPoly, [0 0.02]}, [0.25 0.26 0.28]); % Bitume gris foncé

%% 4. Héliport de Décollage / Atterrissage (Helipad)
% Dalle principale en béton carré (6 m x 6 m) centrée à l'origine (0, 0)
padCenter = [0, 0];
padX = [padCenter(1)-3.5; padCenter(1)+3.5; padCenter(1)+3.5; padCenter(1)-3.5];
padY = [padCenter(2)-3.5; padCenter(2)-3.5; padCenter(2)+3.5; padCenter(2)+3.5];
addMesh(scene, 'Polygon', {[padX padY], [0 0.05]}, [0.2 0.2 0.22]);

% Anneau jaune de sécurité
ringX = [padCenter(1)-3.2; padCenter(1)+3.2; padCenter(1)+3.2; padCenter(1)-3.2];
ringY = [padCenter(2)-3.2; padCenter(2)-3.2; padCenter(2)+3.2; padCenter(2)+3.2];
addMesh(scene, 'Polygon', {[ringX ringY], [0.05 0.07]}, [0.95 0.80 0.10]);

% Cœur du Pad
innerX = [padCenter(1)-2.8; padCenter(1)+2.8; padCenter(1)+2.8; padCenter(1)-2.8];
innerY = [padCenter(2)-2.8; padCenter(2)-2.8; padCenter(2)+2.8; padCenter(2)+2.8];
addMesh(scene, 'Polygon', {[innerX innerY], [0.07 0.09]}, [0.22 0.22 0.25]);

% Marquage "H" blanc
% Barre verticale gauche
hx1 = [padCenter(1)-1.2; padCenter(1)-0.7; padCenter(1)-0.7; padCenter(1)-1.2];
hy1 = [padCenter(2)-1.5; padCenter(2)-1.5; padCenter(2)+1.5; padCenter(2)+1.5];
addMesh(scene, 'Polygon', {[hx1 hy1], [0.09 0.12]}, [0.95 0.95 0.95]);

% Barre verticale droite
hx2 = [padCenter(1)+0.7; padCenter(1)+1.2; padCenter(1)+1.2; padCenter(1)+0.7];
hy2 = [padCenter(2)-1.5; padCenter(2)-1.5; padCenter(2)+1.5; padCenter(2)+1.5];
addMesh(scene, 'Polygon', {[hx2 hy2], [0.09 0.12]}, [0.95 0.95 0.95]);

% Barre horizontale centrale
hx3 = [padCenter(1)-0.7; padCenter(1)+0.7; padCenter(1)+0.7; padCenter(1)-0.7];
hy3 = [padCenter(2)-0.3; padCenter(2)-0.3; padCenter(2)+0.3; padCenter(2)+0.3];
addMesh(scene, 'Polygon', {[hx3 hy3], [0.09 0.12]}, [0.95 0.95 0.95]);

%% 5. Bâtiments & Obstacles Urbains Diversifiés
% Bâtiment A : Tour de bureaux moderne (verre bleuté, 26 m de haut)
bA_x = [22; 36; 36; 22];
bA_y = [25; 25; 35; 35];
addMesh(scene, 'Polygon', {[bA_x bA_y], [0 26]}, [0.22 0.35 0.48]);

% Bâtiment B : Entrepôt logistique (toit rouge brique, 12 m de haut)
bB_x = [55; 75; 75; 55];
bB_y = [42; 42; 62; 62];
addMesh(scene, 'Polygon', {[bB_x bB_y], [0 12]}, [0.65 0.48 0.38]);

% Bâtiment C : Immeuble résidentiel (béton blanc/gris clair, 18 m de haut)
bC_x = [15; 30; 30; 15];
bC_y = [60; 60; 72; 72];
addMesh(scene, 'Polygon', {[bC_x bC_y], [0 18]}, [0.75 0.76 0.78]);

% Bâtiment D : Tour de contrôle / Télécoms avec mât d'antenne (hauteur 32 m)
bD_x = [78; 86; 86; 78];
bD_y = [15; 15; 23; 23];
addMesh(scene, 'Polygon', {[bD_x bD_y], [0 32]}, [0.55 0.58 0.62]);

% Balise rouge sommet tour D
ant_x = [81.5; 82.5; 82.5; 81.5];
ant_y = [18.5; 18.5; 19.5; 19.5];
addMesh(scene, 'Polygon', {[ant_x ant_y], [32 37]}, [0.9 0.15 0.15]);

%% 6. Végétation & Arbres (Troncs + Feuillages polygonaux)
tree_positions = [
    10, 35;
    12, 45;
    45, 20;
    48, 28;
    68, 25;
    72, 32;
    35, 80;
    42, 85
];

for i = 1:size(tree_positions, 1)
    tx = tree_positions(i, 1);
    ty = tree_positions(i, 2);
    
    % Tronc brun (0.6 m de côté, 3 m de haut)
    xtrunk = [tx-0.3; tx+0.3; tx+0.3; tx-0.3];
    ytrunk = [ty-0.3; ty-0.3; ty+0.3; ty+0.3];
    addMesh(scene, 'Polygon', {[xtrunk ytrunk], [0 3]}, [0.40 0.26 0.16]);
        
    % Feuillage vert sombre (3.6 m de côté, hauteur 3 à 7 m)
    xleaf = [tx-1.8; tx+1.8; tx+1.8; tx-1.8];
    yleaf = [ty-1.8; ty-1.8; ty+1.8; ty+1.8];
    addMesh(scene, 'Polygon', {[xleaf yleaf], [3 7]}, [0.15 0.45 0.18]);
end

%% 7. Plateforme UAV et Modèle 3D F450
% Position initiale du drone sur le Helipad (z = 0.15 m)
plat = uavPlatform("Drone", scene, 'ReferenceFrame', 'ENU', ...
                   'InitialPosition', [padCenter(1) padCenter(2) 0.15]);

if ~isempty(droneStlPath)
    fprintf('  -> Chargement du maillage STL 3D...\n');
    droneMesh = stlread(droneStlPath);
    droneVertices = droneMesh.Points;
    droneFaces    = droneMesh.ConnectivityList;
    
    % Teinte graphite / carbone sombre pour contraste optimal
    droneColor = [0.18 0.18 0.22];
    
    % Décalage et rotation (déjà centré et orienté ENU Z-up)
    droneOffset = [0 0 0];
    droneOrientation = [1 0 0 0]; % Quaternion [w x y z]
    
    updateMesh(plat, "custom", {droneVertices, droneFaces}, droneColor, droneOffset, droneOrientation);
    fprintf('  -> Modèle F450 attaché à la plateforme avec succès.\n');
else
    % Secours : modèle générique
    updateMesh(plat, "quadrotor", {1}, [0.15 0.35 0.85], eul2tform([0 0 0]));
end

%% 8. Affichage 3D & Esthétique Avancée
fig = figure('Name', 'Visualisation 3D Avancée — Drone Autopilot MBD', ...
             'NumberTitle', 'off', ...
             'Color', [0.95 0.96 0.98]);

[ax, plotHandles] = show3D(scene);
title(ax, 'Environnement Urbain Réaliste — Quadrotor F450 Autopilot', ...
      'FontSize', 12, 'FontWeight', 'bold', 'Color', [0.1 0.1 0.2]);

% Cadrage et proportions réalistes
axis(ax, 'equal');
xlim(ax, [-15 110]);
ylim(ax, [-15 110]);
zlim(ax, [0 40]);
grid(ax, 'on');
set(ax, 'GridColor', [0.7 0.7 0.7], 'GridAlpha', 0.5);

% Vue en perspective isométrique dynamique
view(ax, 42, 26);

% Éclairage naturel et ombrage doux
camlight(ax, 'headlight');
camlight(ax, 'right');
lighting(ax, 'gouraud');

fprintf('=== Scénario 3D UAV configuré avec succès ! ===\n');
fprintf('Astuce : Pour zoomer sur le drone sur le Helipad :\n');
fprintf('  campos(ax, [-1.8, -1.8, 1.2]); camtarget(ax, [0, 0, 0.2]); camva(ax, 28);\n');