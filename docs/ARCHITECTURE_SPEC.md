# Spécification Technique & Architecture Cible — Drone Autopilot MBD

Ce document définit l'architecture réelle constatée dans les modèles `.slx` et les spécifications exactes des extensions à implémenter.

---

## 1. Architecture Actuelle Constatée (`DroneAutopilot_toplevel.slx`)

```mermaid
flowchart LR
    subgraph TOP["DroneAutopilot_toplevel.slx (lié à DroneParams.sldd)"]
        FM["Model3: FlightManagement.slx\n(Stateflow + GuidanceLaw)"]
        FCL["Model2: FlightControlLaws.slx\n(PID Att/Alt + Allocation)"]
        FD["Model: FlightDynamics.slx\n(6-DoF Quadrotor NED)"]
        WIND["Dryden Wind Turbulence\n(Discrete +q +r, W20=5 m/s)"]
        SM["Model1: SensorModels.slx\n(IMU/GPS/Mag/Baro)"]
        SF["Model4: SensorFusion.slx\n(State Estimator)"]
        ANIM["UAV Animation\n(uavutilslib)"]

        FM -- "attitude_ref [3x1], altitude_ref [1]" --> FCL
        FCL -- "MotorCommands (omega_sq [4x1])" --> FD
        WIND -- "In_Disturbances" --> FD
        FD -- "Out_VehicleState (Bus: VehicleState)" --> SM
        SM -- "Out_SensorData (Bus: SensorData)" --> SF
        FD -. "ACTUEL: Vérité terrain en boucle fermée" .-> FCL
        FD -. "ACTUEL: Vérité terrain en boucle fermée" .-> FM
        SF -. "ACTUEL: Scope uniquement (boucle ouverte)" .-> SCOPE["Scope-EstimatedState"]
        FD --> ANIM
    end
```

### Interfaces de Bus (`BusDefinitions.mat` / `init_params.m`)
* **`VehicleState`** : `position [3x1]`, `velocity [3x1]`, `attitude [3x1]`, `angularRate [3x1]` (repère **NED**, angles Euler ZYX `[phi, theta, psi]` en rad).
* **`SensorData`** : `accel [3x1]`, `gyro [3x1]`, `mag [3x1]`, `gpsPos [3x1]`, `gpsVel [3x1]`, `baro [1x1]`.
* **`ControlCommands`** : `U1`, `U2`, `U3`, `U4` (scalaires `double`).

---

## 2. Corrections Architecturales Prioritaires (Phase 1)

1. **Sélecteur `use_sensor_fusion` (Switch propre) :**
   * Permet de basculer entre `0` (Ground Truth `FlightDynamics` — utile pour tuning pur du contrôleur) et `1` (`SensorFusion` — vraie boucle fermée avionique).
2. **Cohérence des repères NED vs ENU :**
   * **Simulation physique (`FlightDynamics` → `FlightControlLaws` → `FlightManagement`) :** tout en **NED** ($X$ Nord, $Y$ Est, $Z$ Bas ; altitude $h = -z_{NED}$).
   * **Visualisation 3D (`setup_scenario.m` / `animate_flight_simulation.m`) :** conversion explicite NED → ENU pour la **position** ET pour l'**attitude** :
     * Position : $[E, N, U] = [y_{NED}, x_{NED}, -z_{NED}]$.
     * Attitude : convertir la matrice de rotation $R_{NED \to body}$ vers $R_{ENU \to body}$ avant extraction du quaternion `uavPlatform` (ne pas injecter `[psi, theta, phi]` NED directement dans `eul2quat` ENU).
3. **Vérification du signe dans `GuidanceLaw` :**
   * Vérifier expérimentalement dans `FlightDynamics.slx` la convention des angles $(\phi, \theta)$ : en NED standard, un tangage positif ($\theta > 0$, nez vers le haut) accélère vers $-X$ ; donc `theta_ref = -(ax_ref*cos(psi) + ay_ref*sin(psi))/g` (à confirmer par simulation unitaire de `FlightDynamics`).
4. **Suppression des mutations de modèle :**
   * Remplacer `add_block('To Workspace')` dans `test_Integration.m` et `animate_flight_simulation.m` par du Signal Logging (`logsout`) configuré de manière permanente dans `DroneAutopilot_toplevel.slx`.

---

## 3. Spécification des 3 Modes de Guidage 3D (`FlightManagement.slx`)

Le paramètre `mission_mode` (dans `DroneParams.sldd` / workspace) sélectionne la loi de guidage active une fois le drone en état `NAVIGATE` (après `DISARMED -> TAKEOFF -> HOVER`) :

### Mode 1 — 3D Waypoint / Point Tracking (`mission_mode = 1`)
* **Entrée :** Liste de waypoints 3D $W = [x_k, y_k, z_k]$ (en coordonnées locales avec altitude positive $h_k = -z_{k,NED}$).
* **Logique :**
  * Boucle externe PD/PID sur $(e_x, e_y)$ avec saturation de vitesse $v_{max}$ (`lim.v_max = 5 m/s`) et saturation d'inclinaison $|\phi_{ref}|, |\theta_{ref}| \le 25^\circ$.
  * Transition au waypoint suivant lorsque $\|p - W_k\| < R_{accept}$ (ex. `0.5 m`).
  * Maintien stationnaire (Hover) sur le dernier waypoint.
* **Critère V&V :** Erreur finale 3D `< 0.25 m`.

### Mode 2 — 3D Line / Corridor Tracking — Line-of-Sight / Carrot-Chasing (`mission_mode = 2`)
* **Entrée :** Segments 3D définis par $W_k \to W_{k+1}$.
* **Logique (LOS 3D) :**
  * Vecteur unitaire de segment : $\hat{u} = \frac{W_{k+1} - W_k}{\|W_{k+1} - W_k\|}$.
  * Progression curviligne : $s = \text{clamp}((p - W_k) \cdot \hat{u},\; 0,\; L_k)$.
  * Point projeté : $p_{proj} = W_k + s \hat{u}$, erreur transverse $e_{ct} = \|p - p_{proj}\|$.
  * Point cible (*carrot* / lookahead $\Delta \approx 2.0\text{ m}$) : $p_{carrot} = W_k + \min(s + \Delta, L_k) \hat{u}$.
  * Consigne de vitesse alignée sur $(p_{carrot} - p)$ + feed-forward tangentiel $v_{ff} \hat{u}$, puis inversion dynamique vers $(\phi_{ref}, \theta_{ref})$ et cap $\psi_{ref} = \text{atan2}(u_y, u_x)$.
* **Critère V&V :** RMSE cross-track 3D `< 0.35 m`.

### Mode 3 — Trajectoire 3D Dynamique (Figure-8 / Hélice) sous Vent Dryden (`mission_mode = 3`)
* **Entrée :** Référence paramétrique lisse $p_{ref}(t)$ (ex. Lemniscate / Figure-8 3D avec variation d'altitude de 5 m à 12 m) + vitesse analytique $\dot{p}_{ref}(t)$ en feed-forward.
* **Perturbation :** Turbulence Dryden active (`W20 = 5 m/s`, `TurbProb = 10^-2`) + rafale de test.
* **Critère V&V :** Suivi stable sur toute la durée, `|roll|, |pitch| < 35°`, aucune divergence.

---

## 4. Spécification du Pipeline Visuel Headless (`assets/`)

* **Moteur 3D :** `uavScenario` + `uavPlatform` (UAV Toolbox), basé sur `matlab-work/scripts/setup_scenario.m` et `animate_flight_simulation.m`.
* **Rendu compatible `matlab -batch` (Windows R2022b) :**
  * Désactiver le bloc `UAV Animation` dans `DroneAutopilot_toplevel.slx` pendant la simulation batch (sans sauvegarder l'état commenté, via `Simulink.SimulationInput` ou `set_param` temporaire propre).
  * Capturer les frames de figures via `exportgraphics` ou `print(fig, '-RGBImage', '-r120')` plutôt que `getframe(fig)` pour éviter les captures noires en mode headless.
* **Livrables visuels cibles :**
  * `assets/diagrams/` : 5 à 6 schémas `.png` (300 DPI) exportés directement depuis les `.slx`.
  * `assets/plots/` : 4 figures analytiques `.png` (300 DPI) avec métriques annotées.
  * `assets/animations/` : 2 GIFs bouclés (`12–15 FPS`, `< 8 MB` chacun) : suivi de ligne 3D + récupération de rafale Dryden.
