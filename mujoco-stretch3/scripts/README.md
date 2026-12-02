# Stretch 3 MuJoCo — Scripts and Quick Start✨

This document describes the commands required to initialize and run the
Stretch 3 MuJoCo + RoboCasa simulation environment using the scripts in
this directory.

The main `mujoco-stretch3/README.md` describes the overall architecture,
simulation environment, ROS 2 integration, exploration framework and
research objectives. This document focuses only on **practical setup and
execution**.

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

---

## 4. Check the Stretch ROS 2 package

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

---

## 7. Select a RoboCasa environment

The script supports changing the layout and style.

Example:

```bash
./scripts/run_robocasa.sh \
    --layout "L-shaped" \
    --style Farmhouse
```

Other layouts can be selected according to the available RoboCasa
configuration.

To enable simulated cameras:

```bash
./scripts/run_robocasa.sh --cameras
```

---

## 8. Expected startup sequence

A successful startup should contain messages similar to:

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

The exact object placement and robot start position may change between
RoboCasa environment generations.

---

## 9. Stop the simulation

The simulation can be stopped with:

```text
Ctrl+C
```

The MuJoCo simulator and associated ROS 2 nodes should then terminate.

A traceback during shutdown may occur after `Ctrl+C` because the ROS 2 driver
can attempt to access the simulator after the MuJoCo process has already
been stopped. Such a traceback does not necessarily indicate a startup or
simulation failure.

---

## 10. Run SLAM Toolbox

The current SLAM workflow uses the Stretch ROS 2 navigation package.

In a separate terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/ament_ws/install/setup.bash
```

Then:

```bash
ros2 launch stretch_nav2 online_async_launch.py \
    use_sim_time:=false
```

The main SLAM configuration is stored in:

```text
../ros2/mapper_params_online_async.yaml
```

The primary LiDAR input is:

```text
/scan_filtered
```

and the resulting map is published on:

```text
/map
```

---

## 11. Recommended multi-terminal workflow

For the complete development workflow, use separate terminals.

### Terminal 1 — simulation

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3
source setup/env.sh

./scripts/run_robocasa.sh
```

### Terminal 2 — SLAM

```bash
source /opt/ros/humble/setup.bash
source ~/ament_ws/install/setup.bash

ros2 launch stretch_nav2 online_async_launch.py \
    use_sim_time:=false
```

### Terminal 3 — monitoring

```bash
source /opt/ros/humble/setup.bash
source ~/ament_ws/install/setup.bash
```

Check available topics:

```bash
ros2 topic list
```

Check LiDAR:

```bash
ros2 topic hz /scan_filtered
```

Check the map:

```bash
ros2 topic echo /map --once
```

Check active nodes:

```bash
ros2 node list
```

---

## 12. Current execution pipeline

The current development workflow is:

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

## 13. Development scripts

The `scripts/` directory is intended to contain lightweight command-line
entry points for the research framework.

Current scripts:

```text
run_robocasa.sh
```

Planned scripts:

```text
run_slam.sh
run_navigation.sh
run_experiment.sh
```

The purpose of these scripts is to keep the experimental workflow
repeatable and avoid manually reproducing long ROS 2 and MuJoCo command
sequences.

---

## 14. Troubleshooting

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

### `stretch_simulation` cannot be found

Check:

```bash
ros2 pkg prefix stretch_simulation
```

If the package is missing, verify that the Stretch ROS 2 workspace has been
built:

```bash
cd ~/ament_ws
colcon list | grep stretch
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

---

## 15. Current status

The following workflow has been validated on TalTech AI-Lab `ai-lab-04`:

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
```

The next development stage is to connect the validated simulation pipeline
to SLAM Toolbox, frontier detection, goal selection and Nav2-based
autonomous exploration.

---

## 16. Quick Start

For a known working environment, the complete startup sequence is:

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3

source setup/env.sh

./scripts/run_robocasa.sh
```

In a second terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/ament_ws/install/setup.bash

ros2 launch stretch_nav2 online_async_launch.py \
    use_sim_time:=false
```
