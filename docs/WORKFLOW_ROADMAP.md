# Workflow MBD Optimisé — Drone Autopilot (Cycle en V + Gates Vérifiés)

Ce workflow structure le développement en un **pipeline séquentiel par jalons (Gates)** adapté aux contraintes réelles de **MATLAB/Simulink R2022b** (binaires `.slx`, Simulink Project `.prj`, Data Dictionary `.sldd`, UAV Toolbox).

---

## Règles d'Or Simulink & Git

1. **Un seul écrivain sur les `.slx` / `.sldd` à la fois :** Ne jamais éditer un même modèle en parallèle.
2. **Respecter `DroneAutopilot_MBD.prj` :** Ne pas déplacer de fichiers dans `matlab-work/` hors MATLAB Project. Toujours initialiser une session via `openProject('matlab-work/DroneAutopilot_MBD.prj')`.
3. **Jamais de mutation de modèle dans un script de test :** Remplacer les `add_block('To Workspace')` / `delete_block` par le **Signal Logging natif** (`logsout`) et `Simulink.SimulationInput`.
4. **Une Gate = Un test `matlab -batch` qui passe = Un commit Git atomique.**
5. **Maintenir le repo léger (< 30 MB total) :** Ignorer les sources CAO brutes (`f450-quadcopter-drone-frame-1.snapshot.8/`), `_tmp_slx_xml/`, `*.slxc`, `slprj/`, `*.mp4`.

---

## Plan d'Exécution en 6 Phases

### Phase 0 — Hygiène Repo, `.gitignore` & Optimisation Mesh 3D
* **Objectif :** Assainir Git sans casser `DroneAutopilot_MBD.prj`.
* **Actions :**
  1. Compléter `.gitignore` pour exclure : `matlab-work/3d-drone-model/f450-quadcopter-drone-frame-1.snapshot.8/`, `matlab-work/3d-drone-model/f450_drone_clean.stl`, `matlab-work/docs/latestReport/`, `_tmp_slx_xml/`.
  2. Supprimer le dossier temporaire `_tmp_slx_xml/` du disque (une fois l'audit terminé).
  3. Décimer `f450_drone_fast.stl` (26.57 MB) en un maillage léger (`f450_drone_web.stl` < 4 MB via `reducepatch` dans MATLAB) ou vérifier si 26.57 MB reste acceptable pour le repo.
  4. Supprimer ou archiver `drone_world.x3d` (fichier VRML inutilisé et cassé) pour éviter toute confusion avec `uavScenario`.
* **Gate 0 :** `git status` propre, aucun fichier suivi > 10 MB (ou > 27 MB si STL conservé tel quel), `openProject('matlab-work/DroneAutopilot_MBD.prj')` réussit en batch sans erreur.
* **Commit :** `chore(repo): clean gitignore, remove unused CAD/X3D bloat, verify Simulink Project`

---

### Phase 1 — Assainissement Architecture Baseline & Audit Dynamique
* **Objectif :** Rendre la baseline 100% propre, cohérente et reproductible avant d'ajouter de nouvelles lois de guidage.
* **Actions :**
  1. **Data Dictionary :** Aligner la stratégie de paramètres — soit lier les 6 modèles à `DroneParams.sldd` (recommandé en MBD), soit documenter et automatiser la synchronisation `init_params.m -> DroneParams.sldd`.
  2. **Nommage clair :** Renommer les Model References dans `DroneAutopilot_toplevel.slx` (`Model` -> `FlightDynamics_Ref`, `Model1` -> `SensorModels_Ref`, `Model2` -> `FlightControlLaws_Ref`, `Model3` -> `FlightManagement_Ref`, `Model4` -> `SensorFusion_Ref`).
  3. **Boucle `SensorFusion` configurable :** Ajouter un switch propre (`use_sensor_fusion` : `0` = Ground Truth, `1` = SensorFusion EKF/Complémentaire) pour pouvoir comparer les deux modes et valider la boucle fermée réelle.
  4. **Signal Logging natif :** Activer le logging sur les signaux clés (`VehicleState`, `EstimatedState`, `attitude_ref`, `altitude_ref`, `mode_output`, `MotorCommands`, `WindDisturbance`) et supprimer les hacks `add_block`/`delete_block` de `test_Integration.m` et `animate_flight_simulation.m`.
  5. **Vérification des signes NED :** Tester un échelon de position `(x_ref = +5 m, y_ref = 0 m)` et vérifier le signe de `theta_ref` / `phi_ref` dans `GuidanceLaw` vis-à-vis de `FlightDynamics.slx`.
* **Gate 1 :** `matlab -batch "openProject('matlab-work/DroneAutopilot_MBD.prj'); run('tests/test_Integration.m')"` passe à 100% sans warning bloquant ni modification sale du `.slx`.
* **Commit :** `refactor(mbd): unify signal logging, rename model refs, verify NED signs and fusion switch`

---

### Phase 2 — Guidage 3D (Point/Waypoint, Ligne LOS, Trajectoire Dynamique)
* **Objectif :** Activer et étendre `FlightManagement.slx` (Stateflow + `GuidanceLaw`) pour supporter 3 modes de mission sélectionnables via paramètre `mission_mode`.
* **Actions :**
  1. **Exposer les commandes mission :** Remplacer les blocs `Constant = 0` (`nav_cmd`, `waypoints`, `mission_mode`) dans `FlightManagement.slx` par des paramètres pilotables depuis `DroneParams.sldd` / `Simulink.SimulationInput`.
  2. **Mode 1 — 3D Point / Multi-Waypoint Tracking :** Activer la transition `TAKEOFF -> HOVER -> NAVIGATE` sur la séquence de waypoints 3D `[x, y, z]` avec rayon d'acceptation et alignement de cap $\psi_{ref}$.
  3. **Mode 2 — 3D Line / Corridor Tracking (LOS / Carrot-Chasing) :** Implémenter dans `GuidanceLaw` la projection orthogonale sur le segment courant $W_k \to W_{k+1}$, le calcul de l'erreur transverse (*cross-track error* $e_{ct}$), le point de visée (*lookahead* $\Delta$) et le feed-forward de vitesse.
  4. **Mode 3 — Trajectoire 3D Dynamique (Figure-8 / Hélice) sous Vent Dryden :** Générer une référence temporelle lisse $(x_{ref}(t), y_{ref}(t), z_{ref}(t), \dot{x}_{ref}, \dot{y}_{ref})$ et valider la robustesse sous turbulence Dryden (`W20 = 5 m/s` + rafale).
  5. **Tuning & Saturation :** Vérifier l'anti-windup, les saturations d'inclinaison ($\pm 25^\circ$) et l'absence de boucles algébriques.
* **Gate 2 :** Les 3 modes simulent proprement en batch ; erreur finale waypoint `< 0.25 m`, RMSE cross-track ligne `< 0.35 m`, `|roll|, |pitch| < 35°`.
* **Commit :** `feat(gnc): add 3D waypoint, LOS line-tracking, and dynamic figure-8 guidance modes`

---

### Phase 3 — Monde 3D Enrichi (`uavScenario`) & Pipeline Visuel Headless
* **Objectif :** Enrichir la scène `uavScenario` existante et automatiser 100% des exports visuels (diagrammes, graphes 300 DPI, GIFs) sans intervention manuelle.
* **Actions :**
  1. **Corriger la conversion d'attitude NED → ENU** dans `animate_flight_simulation.m` (ne pas passer directement les angles NED dans `eul2quat` ENU).
  2. **Enrichir `setup_scenario.m` / `animate_flight_simulation.m` :**
     * Sphères 3D sur les waypoints, ruban/ligne de trajectoire de référence, traînée réelle colorée par erreur cross-track, flèche 3D du vecteur vent, caméra poursuite (*chase cam*) ou vue scindée (3D + télémétrie temps réel).
  3. **Créer `scripts/export_visuals.m` (compatible `matlab -batch`) :**
     * **Diagrammes Simulink (`assets/diagrams/`, 300 DPI) :** Export propre de `DroneAutopilot_toplevel`, `FlightControlLaws`, `FlightDynamics`, `SensorFusion`, `SensorModels`, `FlightManagement`.
     * **Plots Télémétrie (`assets/plots/`, 300 DPI) :**
       1. `01_3d_mission_tracking.png` (3D iso + projections XY/XZ, Modes 1, 2, 3 + RMSE).
       2. `02_attitude_altitude_response.png` (Roll, Pitch, Yaw, Altitude + temps de montée, dépassement, temps d'établissement).
       3. `03_dryden_wind_rejection.png` (Profil vent Dryden vs erreur de suivi + commandes moteurs).
       4. `04_sensor_fusion_accuracy.png` (Capteurs bruités vs Estimation `SensorFusion` vs Vérité terrain).
     * **GIFs optimisés (`assets/animations/`, 12–15 FPS, < 8 MB) :** Rendus via `print(fig, '-RGBImage', ...)` ou `exportgraphics` (fiable en headless Windows) et encodés avec `imwrite(..., 'gif', 'DelayTime', ...)`.
* **Gate 3 :** `export_visuals` tourne en `matlab -batch`, tous les PNG/GIF sont non-vides, lisibles et `< 8 MB` pour les GIFs.
* **Commit :** `feat(vis): upgrade uavScenario 3D visualization and headless visual export pipeline`

---

### Phase 4 — Vérification & Validation (V&V) + Script Maître `run_all.m`
* **Objectif :** Consolider la suite de tests automatisés et relier aux artefacts Simulink Test existants.
* **Actions :**
  1. Créer `matlab-work/tests/run_verification.m` (basé sur `matlab.unittest` ou assertions structurées avec rapport synthétique JSON/Markdown des métriques exactes).
  2. Vérifier l'exécution de `TS_Attitude_Tests.mldatx` (si licence Simulink Test active) et documenter la traçabilité avec `Autopilot_Requirements.slreqx`.
  3. Créer `run_all.m` à la racine du projet : ouvre le `.prj`, lance les 3 missions, exécute `run_verification.m`, génère les visuels dans `assets/` et exporte un résumé `docs/METRICS_SUMMARY.md` avec les vrais chiffres mesurés.
* **Gate 4 :** `matlab -batch "run('run_all.m')"` termine avec code de sortie `0` et 100% de tests PASS.
* **Commit :** `test(vv): add automated 3-mode verification suite and one-command run_all pipeline`

---

### Phase 5 — Documentation Flagship (`README.md`) & Publication GitHub
* **Objectif :** Livrer un dépôt GitHub de niveau ingénieur GNC / MBD.
* **Actions :**
  1. Rédiger `README.md` avec badges, schéma Mermaid fidèle à l'architecture réelle, GIFs embarqués, schémas Simulink, plots et **tableaux de métriques réelles** issues de `docs/METRICS_SUMMARY.md`.
  2. Mettre à jour `graphify update .` si le graphe de connaissance est conservé localement (ou l'exclure du repo public si non souhaité).
  3. Créer le dépôt public GitHub (`gh repo create drone-autopilot-mbd --public ...`) et pousser `main`.
* **Gate 5 :** Dépôt en ligne avec tous les visuels et GIFs rendus correctement sur GitHub.
* **Commit :** `docs(readme): publish flagship MBD README with verified metrics and visuals`
