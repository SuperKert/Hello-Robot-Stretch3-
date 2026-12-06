# Stretch 3 MuJoCo — Scripts and Quick Start ✨

This document describes the commands required to initialize and run the
Stretch 3 MuJoCo + RoboCasa simulation environment using the scripts in
this directory.

Main `mujoco-stretch3/README.md` describes the overall architecture,
simulation environment, ROS 2 integration, exploration framework and
research objectives. This document focuses only on **practical setup and
execution**. 

See `mujoco-stretch3/exploration/exploration_ws/README.MD` for **algorithmic exploration testing workspace**.

---

## 1. Prerequisites

The current tested environment is:

```text
Ubuntu 22.04
Python 3.10
ROS 2 Humble
MuJoCo 3.2.6
RoboSuite
RoboCasa
Nav2
SLAM Toolbox
NVIDIA GPU
```

The environment has been validated on the TalTech AI-Lab `ai-lab-04`
compute node.

The underlying Stretch MuJoCo project is expected at:

```text
~/projects/stretch_mujoco
```

The Stretch ROS 2 workspace is expected at:

```text
~/ament_ws
```

The current AI-Lab test environment uses:

```text
GPU: NVIDIA GeForce RTX 4090
GPU memory: approximately 24 GB
```

---

## 2. Enter the test framework

Clone the repository if it is not already available:

```bash
git clone https://github.com/SuperKert/Hello-Robot-Stretch3-.git
```

Enter the MuJoCo framework directory:

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3
```

---

## 3. Load the environment

The `setup/env.sh` script prepares the ROS 2, Stretch MuJoCo and RoboCasa
environment.

Run:

```bash
source setup/env.sh
```

The script currently configures:

```text
ROS 2 Humble
Stretch ROS 2 workspace
Stretch MuJoCo path
RoboSuite source path
RoboCasa source path
MuJoCo Python packages
NVIDIA EGL rendering
```

The expected environment is:

```text
ROS_DISTRO=humble
STRETCH_MUJOCO_ROOT=~/projects/stretch_mujoco
ROS_WS=~/ament_ws
MUJOCO_GL=egl
```

Verify the ROS 2 environment:

```bash
ros2 --help
```

Verify MuJoCo:

```bash
python3 -c "import mujoco; print(mujoco.__version__)"
```

Expected:

```text
3.2.6
```

Verify RoboCasa:

```bash
python3 -c "import robocasa; print('RoboCasa OK')"
```

Warnings from RoboSuite concerning optional `robosuite_models`, Mink-based
whole-body IK or MimicGen do not prevent the Stretch 3 RoboCasa simulation
from starting when those components are not required.

> **Important:** The `env.sh` script preserves the existing ROS 2 Python
> environment and appends the Stretch MuJoCo, RoboSuite and RoboCasa paths.
> This is required to keep ROS 2 tools such as `ros2cli` working correctly.

---

## 4. Check the Stretch ROS 2 packages

After loading the environment:

```bash
ros2 pkg prefix stretch_simulation
```

A successful installation should return a path similar to:

```text
~/ament_ws/install/stretch_simulation
```

The Stretch navigation package can be checked with:

```bash
ros2 pkg prefix stretch_nav2
```

The SLAM Toolbox package can be checked with:

```bash
ros2 pkg prefix slam_toolbox
```

---

## 5. Check the MuJoCo launch configuration

Before running the complete simulation, the available launch arguments
can be inspected with:

```bash
ros2 launch stretch_simulation \
    stretch_mujoco_driver.launch.py \
    --show-args
```

Important arguments include:

```text
mode
use_rviz
use_mujoco_viewer
use_cameras
use_robocasa
robocasa_task
robocasa_layout
robocasa_style
```

---

## 6. Run Stretch 3 + RoboCasa

The main script is:

```bash
./scripts/run_robocasa.sh
```

The current default configuration starts:

```text
Navigation mode
RoboCasa enabled
MuJoCo viewer disabled
RViz disabled
Cameras disabled
RoboCasa layout: L-shaped
RoboCasa style: Farmhouse
```

The simulation runs in headless mode using NVIDIA EGL.

A successful startup should reach messages similar to:

```text
Initializing environment...
Showing configuration:
    Layout: L-shaped
    Style: Farmhouse

Spawning environment...

Starting Stretch Mujoco Simulator...
Running headless simulation...

The Mujoco Simulatior is connected.

stretch_mujoco_driver started
rate = 30.0 Hz
Changed to mode = navigation
```

---

## 7. Select a RoboCasa environment

The script supports changing the layout and style.

Example:

```bash
./scripts/run_robocasa.sh \
    --layout "L-shaped" \
    --style Farmhouse
```

To enable simulated cameras:

```bash
./scripts/run_robocasa.sh --cameras
```

The available layouts and styles depend on the RoboCasa configuration used
by the installed Stretch MuJoCo environment.

---

## 8. Stop the simulation

The simulation can be stopped with:

```text
Ctrl+C
```

The MuJoCo simulator and associated ROS 2 nodes should then terminate.

A traceback during shutdown may occur after `Ctrl+C` because the ROS 2 driver
can attempt to access the simulator after the MuJoCo process has already
been stopped.

If the simulator has already terminated and the traceback appears only
during shutdown, this does not necessarily indicate a startup or simulation
failure.

---

## 9. Run SLAM Toolbox

The current SLAM workflow uses the Stretch ROS 2 navigation package and
SLAM Toolbox.

### Recommended startup

From the `mujoco-stretch3` directory:

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3
```

Load the simulation environment:

```bash
source setup/env.sh
```

Start the SLAM Toolbox pipeline:

```bash
./scripts/run_slam.sh
```

The `run_slam.sh` script launches:

```text
stretch_nav2/online_async_launch.py
```

with:

```text
use_sim_time:=false
```

### SLAM configuration

The main SLAM configuration is stored in:

```text
ros2/mapper_params_online_async.yaml
```

The primary LiDAR input is:

```text
/scan_filtered
```

The resulting occupancy map is published on:

```text
/map
```

The current configuration uses:

```text
map_frame: map
odom_frame: odom
base_frame: base_footprint
scan_topic: /scan_filtered
resolution: 0.05
```

### Original ROS 2 launch command

For reference, the underlying ROS 2 command is:

```bash
source /opt/ros/humble/setup.bash
source ~/ament_ws/install/setup.bash

ros2 launch stretch_nav2 online_async_launch.py \
    use_sim_time:=false
```

The script-based method is preferred because it keeps the environment
initialization and SLAM startup procedure reproducible and consistent
with the rest of the framework.

---

## 10. Single-terminal workflow

When only one terminal is available and a second terminal or `tmux`
session cannot be used, the RoboCasa simulation can be started as a
background process and SLAM Toolbox can then run in the foreground.

### Step 1 — enter the framework

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3
```

Load the environment:

```bash
source setup/env.sh
```

### Step 2 — start RoboCasa in the background

```bash
./scripts/run_robocasa.sh > /tmp/robocasa.log 2>&1 &
```

The command returns a background process ID, for example:

```text
[1] 1144422
```

The simulation output is stored in:

```text
/tmp/robocasa.log
```

The log can be monitored using:

```bash
tail -f /tmp/robocasa.log
```

### Step 3 — start SLAM Toolbox

In the same terminal:

```bash
./scripts/run_slam.sh
```

The complete workflow is therefore:

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3

source setup/env.sh

./scripts/run_robocasa.sh > /tmp/robocasa.log 2>&1 &

./scripts/run_slam.sh
```

The process structure is:

```text
Current terminal
│
├── Background
│   └── Stretch 3 MuJoCo + RoboCasa
│
└── Foreground
    └── SLAM Toolbox
```

This allows the following pipeline to run from a single terminal:

```text
Stretch 3 MuJoCo + RoboCasa
          ↓
        2D LiDAR
          ↓
     SLAM Toolbox
          ↓
         /map
```

---

## 11. Monitor the running system

While SLAM Toolbox is running, the RoboCasa output can be monitored with:

```bash
tail -f /tmp/robocasa.log
```

The background simulation process can be inspected with:

```bash
ps aux | grep stretch_mujoco
```

ROS 2 topics can be inspected with:

```bash
ros2 topic list
```

Check the LiDAR stream:

```bash
ros2 topic hz /scan_filtered
```

Check the generated map:

```bash
ros2 topic echo /map --once
```

Check active ROS 2 nodes:

```bash
ros2 node list
```

---

## 12. Stop the running processes

The foreground SLAM Toolbox process can be stopped using:

```text
Ctrl+C
```

If the background RoboCasa process is still running, inspect it with:

```bash
ps aux | grep run_robocasa
```

or:

```bash
ps aux | grep stretch_mujoco_driver
```

The corresponding process can then be terminated using its process ID.

```bash
kill <PID>
```

The temporary RoboCasa log can be removed if no longer needed:

```bash
rm -f /tmp/robocasa.log
```

---

## 13. SLAM startup validation

A successful SLAM startup should show messages similar to:

```text
[async_slam_toolbox_node-1] Node using stack size 40000000
[async_slam_toolbox_node-1] Using solver plugin solver_plugins::CeresSolver
[async_slam_toolbox_node-1] CeresSolver: Using SCHUR_JACOBI preconditioner.
[async_slam_toolbox_node-1] Registering sensor: [Custom Described Lidar]
```

The current AI-Lab test environment reports a warning similar to:

```text
minimum laser range setting (0.0 m) exceeds the capabilities
of the used Lidar (0.2 m)
```

SLAM Toolbox configuration therefore uses:

```yaml
min_laser_range: 0.18
max_laser_range: 20.0
```
This warning does not prevent SLAM Toolbox from starting and registering
the simulated LiDAR sensor.

---

## 14. Current execution pipeline

The current validated development workflow is:

```text
setup/env.sh
      ↓
ROS 2 Humble
      ↓
ament_ws
      ↓
Stretch 3 MuJoCo
      ↓
RoboCasa
      ↓
2D LiDAR
      ↓
SLAM Toolbox
      ↓
/map
```

The exploration layer will be added on top of this pipeline:

```text
/map
  ↓
Frontier detection
  ↓
/frontiers
  ↓
Goal selection
  ↓
Nav2
  ↓
Stretch 3
```

---

## 15. Development scripts

The `scripts/` directory contains lightweight command-line entry points
for the research framework.

Current scripts:

```text
run_robocasa.sh
run_slam.sh
```

Planned scripts:

```text
run_navigation.sh
run_experiment.sh
```

The purpose of these scripts is to keep the experimental workflow
repeatable and avoid manually reproducing long ROS 2 and MuJoCo command
sequences.

---

## 16. Troubleshooting

### ROS 2 cannot be found

Run:

```bash
source /opt/ros/humble/setup.bash
source ~/ament_ws/install/setup.bash
```

Then:

```bash
ros2 --help
```

If `ros2` reports a Python package error such as:

```text
PackageNotFoundError: No package metadata was found for ros2cli
```

start a fresh shell and load the environment again:

```bash
exec bash

cd ~/Hello-Robot-Stretch3-/mujoco-stretch3

source /opt/ros/humble/setup.bash
source ~/ament_ws/install/setup.bash
source setup/env.sh
```

Do not replace the ROS 2 Python environment with the MuJoCo virtual
environment.

### `stretch_simulation` cannot be found

Check:

```bash
ros2 pkg prefix stretch_simulation
```

If the package is missing, verify that the Stretch ROS 2 workspace contains
the required source packages:

```bash
cd ~/ament_ws
colcon list | grep -E 'stretch_core|stretch_description|stretch_simulation|stretch_nav2'
```

### MuJoCo cannot be imported

Check:

```bash
python3 -c "import mujoco; print(mujoco.__version__)"
```

Expected:

```text
3.2.6
```

Check that the environment has been loaded:

```bash
source setup/env.sh
```

### RoboCasa cannot be imported

Run:

```bash
python3 -c "import robocasa; print('RoboCasa OK')"
```

Optional RoboSuite warnings about `robosuite_models`, Mink-based IK or
MimicGen are not necessarily errors for the Stretch 3 RoboCasa workflow.

### Headless rendering fails

Check:

```bash
echo $MUJOCO_GL
```

Expected:

```text
egl
```

Check the NVIDIA GPU:

```bash
nvidia-smi
```

### `run_slam.sh` starts but no `/map` appears

A running SLAM node alone does not guarantee a map. The simulation must
also be running and publishing the required sensor and transform data.

In the single-terminal workflow, first start:

```bash
./scripts/run_robocasa.sh > /tmp/robocasa.log 2>&1 &
```

and then:

```bash
./scripts/run_slam.sh
```

Check:

```bash
ros2 topic list
```

and:

```bash
ros2 topic hz /scan_filtered
```

---

## 17. Current status

The following workflow has been validated on the TalTech AI-Lab
`ai-lab-04` compute node:

```text
ROS 2 Humble
        ↓
Stretch ROS 2 workspace
        ↓
Stretch 3 MuJoCo
        ↓
    MuJoCo 3.2.6
        ↓
    RoboSuite
        ↓
    RoboCasa
        ↓
NVIDIA EGL headless rendering
        ↓
Stretch 3 navigation mode
        ↓
    SLAM Toolbox
        ↓
Simulated LiDAR registration
```

The validated scripts are:

```text
setup/env.sh
scripts/run_robocasa.sh
scripts/run_slam.sh
```

The next development stage is to connect the validated simulation and
SLAM pipeline to frontier detection, goal selection and Nav2-based
autonomous exploration.

---

## 18. Quick Start

For a known working environment, the complete single-terminal startup
sequence is:

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3

source setup/env.sh

./scripts/run_robocasa.sh > /tmp/robocasa.log 2>&1 &

./scripts/run_slam.sh
```

To monitor the RoboCasa process:

```bash
tail -f /tmp/robocasa.log
```

For the overall project architecture and research framework, see: **[Main MuJoCo Stretch 3 README](../README.md)**
