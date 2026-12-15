# Autonomous Quadrotor Autopilot — Model-Based Design (MBD)

![MATLAB/Simulink](https://img.shields.io/badge/MATLAB%2FSimulink-R2022b-0076A8?logo=mathworks&logoColor=white)
![Methodology](https://img.shields.io/badge/Methodology-Model--Based%20Design%20(V--Cycle)-1E88E5)
![GNC](https://img.shields.io/badge/GNC-6--DOF%20Quadrotor%20%7C%203D%20LOS-00897B)
![Wind](https://img.shields.io/badge/Disturbance-MIL--F--8785C%20Dryden%205%20m%2Fs-F57C00)
![V&V](https://img.shields.io/badge/Automated%20V%26V-10%2F10%20PASS-2E7D32)

An end-to-end **Guidance, Navigation & Control (GNC)** autopilot for an **F450 6-DOF Quadrotor**, architected in **MATLAB/Simulink** following industrial aerospace **Model-Based Design (MBD)** practices: modular **Model References**, a unified **Simulink Data Dictionary (`DroneParams.sldd`)**, **Stateflow** flight-mode supervision, **3D trajectory guidance** (Waypoints, Line-of-Sight Corridor, Dynamic Figure-8), **MIL-F-8785C Dryden Wind Turbulence**, **Simulink Requirements & Test** artifacts, and a **one-command headless V&V + visual export pipeline (`run_all.m`)**.

---

## Live 3D Mission Simulations (Under 5 m/s Dryden Turbulence)

| Mode 2 — 3D Line / Corridor Tracking (LOS / Carrot-Chasing) | Mode 3 — 3D Dynamic Figure-8 Inspection Trajectory |
| :---: | :---: |
| ![3D Line Tracking Mission](assets/animations/01_3d_line_tracking_mission.gif) | ![3D Figure-8 Wind Mission](assets/animations/02_3d_figure8_wind_mission.gif) |
| **Cross-Track RMSE: `0.288 m`** (`< 0.35 m`) · Final Error: `0.031 m` | **3D Tracking RMSE: `0.301 m`** · Altitude `5–9 m` · Peak Tilt `< 26.6°` |

---

## Closed-Loop MBD Architecture

The top-level integration model (`DroneAutopilot_toplevel.slx`) orchestrates **5 referenced Simulink models** linked to a single source of truth (`DroneParams.sldd`), with native **Signal Logging (`logsout`)** and a configurable `StateFeedbackSwitch` (`use_sensor_fusion`) for ground-truth controller tuning vs. closed-loop observer evaluation.

```mermaid
flowchart LR
    FM["FlightManagement_Ref\n(Stateflow 7-State Supervisor +\n3D GuidanceLaw: WP / LOS / Fig-8)"]
    FCL["FlightControlLaws_Ref\n(200 Hz Roll/Pitch/Yaw PID +\n50 Hz Alt PID + Control Allocation)"]
    FD["FlightDynamics_Ref\n(6-DOF Nonlinear Quadrotor NED)"]
    WIND["Dryden Wind Turbulence\n(Discrete +q +r, MIL-F-8785C, W20=5 m/s)"]
    SM["SensorModels_Ref\n(IMU, Mag, GPS, Baro)"]
    SF["SensorFusion_Ref\n(State Estimator)"]
    SW{"StateFeedbackSwitch\n(use_sensor_fusion)"}

    FM -- "attitude_ref [3x1]\naltitude_ref [1]" --> FCL
    FCL -- "MotorCommands\n(omega_sq [4x1])" --> FD
    WIND -- "WindDisturbance [6x1]" --> FD
    FD -- "VehicleState (Bus)" --> SM
    SM -- "SensorData (Bus)" --> SF
    FD -- "0: Ground Truth" --> SW
    SF -- "1: EstimatedState" --> SW
    SW -- "state_est (Bus)" --> FCL
    SW -- "state_est (Bus)" --> FM
```

![Top-Level Simulink Architecture](assets/diagrams/01_toplevel_architecture.png)

---

## Quantitative V&V Results (`run_verification.m`)

All 10 automated requirements checks pass cleanly in headless batch mode (`matlab -batch "run('run_all.m')"`) under **MIL-F-8785C Dryden Turbulence (`W20 = 5 m/s`)** with zero model mutation (`Dirty = off`):

| Requirement Check | Measured | Limit | Result |
| :--- | :---: | :---: | :---: |
| **Mode 0** — Hover Altitude Error | `0.116 m` | `< 0.50 m` | **PASS** |
| **Mode 0** — Hover Max Attitude (`|Roll, Pitch|`) | `0.000°` | `< 5.00°` | **PASS** |
| **Mode 1** — 3D Waypoint Final 3D Error | `0.016 m` | `< 0.25 m` | **PASS** |
| **Mode 1** — Flight Envelope (`|Roll, Pitch|`) | `26.380°` | `< 35.00°` | **PASS** |
| **Mode 2** — 3D LOS Corridor Cross-Track RMSE | `0.288 m` | `< 0.35 m` | **PASS** |
| **Mode 2** — 3D LOS Final 3D Error | `0.031 m` | `< 0.25 m` | **PASS** |
| **Mode 2** — Flight Envelope (`|Roll, Pitch|`) | `26.407°` | `< 35.00°` | **PASS** |
| **Mode 3** — 3D Figure-8 Tracking RMSE | `0.301 m` | `< 0.50 m` | **PASS** |
| **Mode 3** — Flight Envelope (`|Roll, Pitch|`) | `26.609°` | `< 35.00°` | **PASS** |
| **MBD Integrity** — Top-Level Model Dirty Flag | `0` (clean) | `0` | **PASS** |

---

## Flight Telemetry & Control Performance (300 DPI)

### 1. 3D Autonomous Guidance Comparison (Modes 1, 2 & 3)
![3D Mission Tracking](assets/plots/01_3d_mission_tracking.png)

### 2. Inner-Loop Attitude & 3D Altitude Tracking (Mode 2 LOS)
![Attitude and Altitude Response](assets/plots/02_attitude_altitude_response.png)

### 3. Dryden Wind Disturbance Rejection & Rotor Control Effort
![Dryden Wind Rejection](assets/plots/03_dryden_wind_rejection.png)

### 4. SensorFusion Open-Loop Observer Diagnostics
![SensorFusion Diagnostics](assets/plots/04_sensor_fusion_diagnostics.png)

---

## Simulink Subsystem Schematics (300 DPI Exports)

<details>
<summary><strong>Click to expand all 5 referenced Simulink model diagrams</strong></summary>

#### FlightManagement (Stateflow Supervisor + 3D GuidanceLaw)
![FlightManagement](assets/diagrams/06_flight_management_3d_guidance.png)

#### FlightControlLaws (Cascaded PID + Gravity Feedforward + Control Allocation)
![FlightControlLaws](assets/diagrams/02_flight_control_laws.png)

#### FlightDynamics (6-DOF Nonlinear Newton-Euler Quadrotor Plant)
![FlightDynamics](assets/diagrams/03_flight_dynamics_6dof.png)

#### SensorModels (IMU, Magnetometer, GPS, Barometer)
![SensorModels](assets/diagrams/04_sensor_models.png)

#### SensorFusion (State Estimator)
![SensorFusion](assets/diagrams/05_sensor_fusion_estimator.png)

</details>

---

## Key Engineering Highlights

* **Unified MBD Data Management**: All physical parameters (`m = 1.0 kg`, `l = 0.25 m`, `Ixx = Iyy = 8.2e-3 kg·m²`, `Izz = 14.9e-3 kg·m²`), PID gains, Bus Objects (`VehicleState`, `SensorData`, `ControlCommands`), and mission waypoints are centralized in `matlab-work/data/DroneParams.sldd` and shared across all 6 models.
* **3 Selectable 3D Guidance Modes (`mission_mode`)**:
  * **Mode 1 (3D Waypoints)**: Multi-altitude point-to-point navigation (`[0,0,5] → [12,0,7] → [12,12,9] → [0,12,6]`) with anti-windup integral trim and smooth unwrapped yaw alignment.
  * **Mode 2 (3D LOS Corridor / Carrot-Chasing)**: Orthogonal 3D segment projection, adaptive corner deceleration, lookahead carrot pursuit (`Δ = 0.75 m`), and tangential velocity feed-forward.
  * **Mode 3 (Dynamic 3D Figure-8)**: Parametric 3D lemniscate with analytical velocity/acceleration feed-forward and `5–9 m` altitude cycling under Dryden gusts.
* **Physically-Derived Inner-Loop Control**: Attitude PIDs tuned to rotor inertia (`ωn = 10 rad/s`, `ζ = 0.85`, torque saturation `±1.0 N·m`) to prevent rotor starvation during aggressive lateral maneuvers.
* **Interactive 3D Urban Environment (`uavScenario`)**: Includes an F450 CAD mesh (`f450_drone_fast.stl`), helipad, urban obstacles, NED → ENU attitude conversion, and 3D waypoint visualization via `matlab-work/scripts/animate_flight_simulation.m`.

---

## Quick Start & Reproduction

### Prerequisites
* **MATLAB / Simulink R2022b** (or newer)
* Toolboxes: `Simulink`, `Stateflow`, `Aerospace Blockset`, `Aerospace Toolbox`, `UAV Toolbox`, `Control System Toolbox` (optional for requirements/test artifacts: `Simulink Test`, `Requirements Toolbox`).

### 1. Run Full Headless Pipeline (V&V + Visual Regeneration)
```bash
matlab -batch "run('run_all.m')"
```
This opens `DroneAutopilot_MBD.prj`, runs all 10 automated checks in `run_verification.m`, and regenerates every diagram, plot, and GIF in `assets/`.

### 2. Interactive 3D F450 Urban Flight Playback
```matlab
openProject('matlab-work/DroneAutopilot_MBD.prj');
mission_mode_anim = 2; % 0=Hover, 1=3D Waypoints, 2=3D LOS Line, 3=3D Figure-8
animate_flight_simulation;
```

---

## Repository Structure

```text
drone-autopilot-mbd/
├── run_all.m                            # One-command headless V&V + visual export pipeline
├── assets/
│   ├── animations/                      # Looping 3D split-screen mission GIFs (< 3 MB each)
│   ├── diagrams/                        # 300-DPI PNG exports of all 6 Simulink .slx models
│   └── plots/                           # 300-DPI flight telemetry & wind rejection charts
├── docs/
│   ├── ARCHITECTURE_SPEC.md             # Bus contracts, NED/ENU transforms & guidance math
│   ├── METRICS_SUMMARY.md               # Auto-generated quantitative V&V table
│   └── WORKFLOW_ROADMAP.md              # V-Cycle MBD roadmap & validation gates
└── matlab-work/
    ├── DroneAutopilot_MBD.prj           # Official MATLAB/Simulink Project
    ├── models/                          # DroneAutopilot_toplevel.slx + 5 Model References
    ├── data/                            # DroneParams.sldd + BusDefinitions.mat
    ├── scripts/                         # init_params.m, setup_scenario.m, export_visuals.m, animate_flight_simulation.m
    ├── tests/                           # run_verification.m, test_Integration.m, TS_Attitude_Tests.mldatx
    ├── docs/                            # Autopilot_Requirements.slreqx & validation reports
    └── 3d-drone-model/                  # Lightweight F450 quadrotor STL mesh
```

---

**Author:** Walid Boulhit — Aerospace & Model-Based Design Engineering
