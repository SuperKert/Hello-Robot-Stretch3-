# MuJoCo Stretch 3 + RoboCasa + ROS 2 Exploration Framework

This directory contains the **MuJoCo Stretch 3 and RoboCasa simulation environment** and the autonomous exploration framework developed as part of Kert Karbe master's thesis at TalTech computer science curriculum.

The main goal is to provide a **reproducible and modular test framework** for autonomous exploration and frontier-based goal selection algorithms using the simulated Hello Robot Stretch 3 platform.

## Overview

The framework combines:

- Hello Robot Stretch 3
- MuJoCo
- RoboCasa
- ROS 2 Humble
- SLAM Toolbox
- Nav2
- 2D LiDAR and robot odometry
- RGB and depth cameras
- Frontier-based exploration
- Information-gain-based goal selection
- A modular exploration workspace for algorithm comparison

The simulation is designed to run on the **TalTech AI-Lab compute infrastructure**. Headless GPU rendering is supported through NVIDIA EGL, allowing the simulation to run on remote compute nodes without a local graphical desktop.

## Quick Start

The practical commands required to initialize and run the simulation environment are maintained separately in:

```text
mujoco-stretch3/scripts/README.md
```

The scripts documentation contains the step-by-step procedures for:

- loading the ROS 2 and MuJoCo environment;
- checking the installed dependencies;
- starting the Stretch 3 MuJoCo simulation;
- launching RoboCasa environments;
- starting the SLAM Toolbox pipeline;
- monitoring ROS 2 topics and nodes;
- running the complete workflow using a single terminal;
- troubleshooting common environment and launch problems.

For a known working environment, start with:

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3
source setup/env.sh
./scripts/run_robocasa.sh
```

For the complete practical startup procedure, see: **[Scripts and Quick Start Guide](scripts/README.md)**

## Repository structure

```text
mujoco-stretch3/
├── README.md
├── simulation/
│   └── Simulation and RoboCasa documentation/configuration
├── ros2/
│   ├── mapper_params_online_async.yaml
│   └── online_async_launch.py
│
├── exploration/
│   └── exploration_ws/
│       ├── README.md
│       ├── exploration_interfaces/
│       │   ├── msg/
│       │   │   ├── Frontier.msg
│       │   │   └── FrontierArray.msg
│       │   ├── CMakeLists.txt
│       │   └── package.xml
│       │
│       ├── exploration_core/
│       │   ├── exploration_core/
│       │   │   ├── baseline/
│       │   │   │   ├── __init__.py
│       │   │   │   └── classical_explorer.py
│       │   │   ├── frontier/
│       │   │   │   └── lidar_frontier_detector.py
│       │   │   └── nodes/
│       │   │       ├── classical_explorer_node.py
│       │   │       ├── classical_explorer_timeout_node.py
│       │   │       └── lidar_frontier_node.py
│       │   ├── setup.py
│       │   └── package.xml
│       │
│       └── exploration_bringup/
│           ├── CMakeLists.txt
│           └── package.xml
├── scripts/
│   ├── README.md
│   ├── run_robocasa.sh
│   └── run_slam.sh
│ 
├── setup/
│   └── env.sh
└── docs/
    └── figures/
```
This repository is organized into three main functional layers:

```text
simulation/
    Simulation and RoboCasa environment

ros2/ + scripts/ + setup/
    Runtime configuration and reproducible system startup

exploration/exploration_ws/
    Exploration algorithms, interfaces and algorithmic experiments
```

The `scripts/README.md` documents the system startup, runtime management and process control workflow.

The `exploration/exploration_ws/README.md` documents the exploration algorithms, the validated classical frontier baseline, navigation timeout handling and the methodology for future algorithmic comparisons.

Existing `navigator-main/` project remains separate from this directory.

## Simulation environment

The simulation is based on the official Hello Robot Stretch MuJoCo project:

- [Hello Robot Stretch MuJoCo](https://github.com/hello-robot/stretch_mujoco)
- [MuJoCo documentation](https://mujoco.readthedocs.io/en/stable/overview.html)
- [RoboCasa](https://github.com/robocasa/robocasa)

The current development environment uses **MuJoCo 3.2.6** together with the MuJoCo Stretch 3 / RoboCasa stack.

## TalTech AI-Lab

The simulation is intended to run on TalTech AI-Lab compute nodes. The main workflow is:

```text
TalTech AI-Lab compute node
        ↓
Ubuntu 22.04
        ↓
ROS 2 Humble
        ↓
Stretch 3 ROS 2 humble workspace
        ↓
MuJoCo + RoboCasa
        ↓
Exploration workspace
```

The use of centralized compute resources makes it possible to run computationally demanding robot simulations remotely and repeat experiments under controlled conditions.

## MuJoCo headless rendering

For remote GPU rendering, use NVIDIA EGL:

```bash
export MUJOCO_GL=egl
```

The simulation can therefore be executed without starting the interactive MuJoCo viewer.

## ROS 2 Humble environment

Activate the base ROS 2 environment:

```bash
source /opt/ros/humble/setup.bash
```

Activate the Stretch ROS 2 workspace:

```bash
source ~/ament_ws/install/setup.bash
```

The autonomous exploration code is maintained separately in:

```text
~/exploration_ws
```

and is represented in this repository under:

```text
exploration/exploration_ws/src/
```

## MuJoCo environment variables

The current AI-Lab workflow uses:

```bash
export STRETCH_MUJOCO_ROOT="$HOME/projects/stretch_mujoco"

export PYTHONPATH="$STRETCH_MUJOCO_ROOT:$STRETCH_MUJOCO_ROOT/third_party/robosuite:$STRETCH_MUJOCO_ROOT/third_party/robocasa:$STRETCH_MUJOCO_ROOT/.venv/lib/python3.10/site-packages:$HOME/ament_ws/python_deps${PYTHONPATH:+:$PYTHONPATH}"

export MUJOCO_GL=egl
```

## RoboCasa simulation

A navigation-oriented RoboCasa simulation can be launched through the MuJoCo Stretch ROS 2 driver. The current development configuration uses headless rendering:

```bash
ros2 launch stretch_simulation \
  stretch_mujoco_driver.launch.py \
  mode:=navigation \
  use_robocasa:=true \
  use_mujoco_viewer:=false \
  use_rviz:=false \
  use_cameras:=false
```

A RoboCasa layout and style can be selected through the launch arguments. For example:

```text
robocasa_layout:="L-shaped"
robocasa_style:=Farmhouse
```

## Sensor validation

Stretch 3 simulation has been validated with the following sensor/data streams:

- 360° 2D LiDAR
- D435i RGB camera
- D435i depth camera
- D405 RGB camera
- wheel/robot odometry
- ROS 2 joint state information

LiDAR data can be continuously stored for later analysis. Camera and LiDAR data have also been replayed side by side to verify the correspondence between visual observations and simulated range measurements.

### Example sensor replay

The following image shows a RoboCasa kitchen scene together with the corresponding 360° LiDAR scan during replay:

![Stretch 3 / RoboCasa — D405 RGB + LiDAR replay](docs/figures/stretch3-robocasa-lidar-replay.png)

## SLAM Toolbox

The current mapping pipeline uses SLAM Toolbox with the filtered LiDAR topic:

```text
/scan_filtered
```

The main mapping configuration is stored in:

```text
ros2/mapper_params_online_async.yaml
```

The current configuration uses:

```text
map_frame: map
odom_frame: odom
base_frame: base_footprint
scan_topic: /scan_filtered
resolution: 0.05
```

The resulting occupancy map is published on:

```text
/map
```

## Nav2

Nav2 is used as the navigation layer between the selected exploration goal and the Stretch 3 mobile base.

The navigation pipeline is conceptually:

```text
/scan_filtered
      ↓
  SLAM Toolbox
      ↓
     /map
      ↓
 Frontier detection
      ↓
 Goal selection
      ↓
 Nav2 NavigateToPose
      ↓
 Stretch 3 motion
```

Official documentation:

- [Nav2 Documentation](https://docs.nav2.org/rolling/)
- [Navigation2 GitHub repository](https://github.com/ros-navigation/navigation2)

## Autonomous exploration workspace

The autonomous exploration framework is maintained in a separate ROS 2 workspace:

```text
exploration/exploration_ws/
```

Current packages:

### `exploration_interfaces`

Defines the ROS 2 interfaces used by the exploration framework:

```text
Frontier.msg
FrontierArray.msg
```

### `exploration_core`

Contains the core exploration algorithms.

The current implementation includes:

```text
LidarFrontierDetector
lidar_frontier_node
```

The detector subscribes to:

```text
/map
```

and publishes frontier candidates to:

```text
/frontiers
```

The current frontier definition is based on free map cells adjacent to unknown cells. Connected frontier cells are grouped into candidate regions.

### `exploration_bringup`

Reserved for launch files and experiment-level configuration as the framework develops.

## Modular exploration architecture

The target architecture is:

```text
             MuJoCo + RoboCasa
                     ↓
                  Stretch 3
                     ↓
              LiDAR + odometry
                     ↓
                ROS 2 Humble
                     ↓
                SLAM Toolbox
                     ↓
               Occupancy grid
                     ↓
              Frontier Detector
                     ↓
                /frontiers
                     ↓
        ┌────────────┼────────────┐
        │            │            │
   Nearest       Info Gain    Bayesian
   Frontier       Scoring     Prediction
        │            │            │
        └────────────┼────────────┘
                     ↓
              Goal Selection
                     ↓
                   Nav2
                     ↓
                 Stretch 3
```

The purpose of this architecture is to allow different goal-selection algorithms to use the same simulation, sensor, mapping and navigation layers.

## Planned evaluation framework

The framework is being developed to compare:

1. Classical frontier-based goal selection.
2. Information-gain-based frontier scoring.
3. Bayesian information-gain prediction.
4. Additional heuristic or sensor-fusion methods in future experiments.

The main evaluation measures are planned to include:

- time to reach a defined mapping coverage;
- travelled distance;
- mapping coverage;
- goal-selection computation time;
- total computational cost;
- failed or unreachable goals.

The simulated environment provides access to the underlying scene geometry for **ground-truth evaluation**. Ground-truth information is not provided to the exploration algorithm during the experiment and is used only to evaluate the resulting map and determine the achieved coverage.

## Reproducibility principles

For fair algorithm comparison, experiments are intended to keep the following factors fixed:

- Stretch 3 robot model;
- RoboCasa environment configuration;
- sensor configuration;
- SLAM configuration;
- map resolution;
- navigation configuration;
- robot motion constraints;
- initial robot state;
- experiment termination criterion.

The main variable is the frontier candidate evaluation and goal-selection method.

## Current development status

### Completed

- Stretch 3 MuJoCo simulation on TalTech AI-Lab compute node.
- RoboCasa kitchen environment generation.
- NVIDIA EGL headless rendering.
- 360° 2D LiDAR data acquisition.
- D435i RGB and depth camera validation.
- D405 RGB video recording.
- Continuous LiDAR data recording.
- Side-by-side LiDAR and video replay.
- ROS 2 Humble integration.
- SLAM Toolbox mapping pipeline.
- Nav2 integration.
- Initial modular exploration workspace.
- Frontier ROS 2 interfaces.
- Initial LiDAR frontier detector.
- Reproducible environment loading through `setup/env.sh`.
- Reproducible RoboCasa startup through `scripts/run_robocasa.sh`.
- Reproducible SLAM startup through `scripts/run_slam.sh`.
- Implement and benchmark the classical frontier baseline.
- Single-terminal RoboCasa + SLAM workflow.
- Information-gain frontier scoring.
- Bayesian expected-information-gain and clustered Bayesian exploration prototypes.
- Nav2 goal selection and navigation integration for the exploration nodes.
- Benchmark observer recording run manifests, maps, map-frame trajectories, navigation outcomes, and algorithm timing data.
- Map and trajectory visualizations, plus known mapped area over time.
- Repeat-trial runner for `classical_timeout`, `information_gain`, and `clustered_bayesian`.
- Randomized starting algorithm order with counterbalanced rotations; the planned order is recorded in the series manifest.
- Unit tests for benchmark metrics, Nav2 outcome counting, and randomized trial ordering.
- A three-algorithm pilot series with three repetitions per algorithm in one RoboCasa scene.

### Next development steps

- Define ground-truth-based mapping coverage metrics.
- Measure computational cost on TalTech AI-Lab resources.
- Add controlled benchmark scenarios and repeated experiments.
- Extend the framework to additional sensor combinations where appropriate.

## Related projects and references

- [Hello Robot Stretch MuJoCo](https://github.com/hello-robot/stretch_mujoco)
- [Hello Robot Stretch ROS 2](https://github.com/hello-robot/stretch_ros2)
- [RoboCasa](https://github.com/robocasa/robocasa)
- [ROS 2 Humble Documentation](https://docs.ros.org/en/humble/)
- [Nav2 Documentation](https://docs.nav2.org/rolling/)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)

---

This repository is part of a master's thesis project focused on the development of a modular autonomous exploration test framework for Hello Robot Stretch 3 in MuJoCo and RoboCasa at TalTech AI-Lab.
