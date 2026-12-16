# Stretch 3 Exploration Workspace 🗺️

This workspace contains the autonomous exploration algorithms developed and tested for the Stretch 3 MuJoCo + RoboCasa environment.

Main `mujoco-stretch3/README.md` documents the overall simulation, ROS 2, MuJoCo, RoboCasa and SLAM infrastructure.
Infrastructure required to run the exploration algorithms is documented in: `mujoco-stretch3/scripts/README.md`

This README focuses specifically on the **algorithmic exploration layer**:

```text
/map
  ↓
Frontier detection
  ↓
Frontier selection
  ↓
Navigation goal
  ↓
Nav2 NavigateToPose
```

The workspace is intended to provide a reproducible environment for testing and comparing exploration algorithms without changing the validated simulation and navigation infrastructure.

---

## 1. Workspace structure

Current workspace:

```text
exploration_ws/
├── README.md
│
├── exploration_core/
│   ├── package.xml
│   ├── setup.py
│   │
│   ├── exploration_core/
│   │   ├── __init__.py
│   │   │
│   │   ├── baseline/
│   │   │   ├── __init__.py
│   │   │   └── classical_explorer.py
│   │   │
│   │   ├── frontier/
│   │   │   └── lidar_frontier_detector.py
│   │   │
│   │   ├── information_gain/
│   │   │   ├── __init__.py
│   │   │   ├── information_gain_explorer.py
│   │   │   └── information_gain_distance_explorer.py
│   │   │
│   │   ├── bayesian/
│   │   │   ├── __init__.py
│   │   │   └── bayesian_explorer.py
│   │   │
│   │   ├── bayesian_clustered/
│   │   │   ├── __init__.py
│   │   │   └── bayesian_clustered_explorer.py
│   │   │
│   │   ├── nodes/
│   │   │   ├── classical_explorer_node.py
│   │   │   ├── classical_explorer_timeout_node.py
│   │   │   ├── information_gain_explorer_node.py
│   │   │   ├── information_gain_distance_explorer_node.py
│   │   │   ├── bayesian_explorer_node.py
│   │   │   ├── bayesian_clustered_explorer_node.py
│   │   │   └── lidar_frontier_node.py
│   │   │
│   │   └── tests/
│   │       ├── validate_information_gain.py
│   │       ├── validate_information_gain_distance.py
│   │       ├── validate_bayesian_information_gain.py
│   │       ├── analyze_bayesian_sensitivity.py
│   │       ├── validate_bayesian_explorer.py
│   │       └── validate_bayesian_clustering.py
│   │
│   └── resource/
│
├── exploration_interfaces/
│   ├── msg/
│   │   ├── Frontier.msg
│   │   └── FrontierArray.msg
│   ├── CMakeLists.txt
│   └── package.xml
│
└── exploration_bringup/
    ├── CMakeLists.txt
    └── package.xml
```

---

## 2. Scope

The exploration workspace assumes that the following infrastructure is already running:

```text
Stretch 3 MuJoCo + RoboCasa
        ↓
  /scan_filtered
        ↓
   SLAM Toolbox
        ↓
      /map
        ↓
      Nav2
        ↓
/navigate_to_pose
```

The exploration workspace does not start the simulator itself.

Its purpose is to test the algorithms operating on the generated occupancy map.

---

## 3. Current validated system

The current development environment has been validated on the TalTech AI-Lab `ai-lab-04` system.

The validated pipeline is:

```text
MuJoCo + RoboCasa
        ↓
    Stretch 3
        ↓
    2D LiDAR
        ↓
 /scan_filtered
        ↓
  SLAM Toolbox
        ↓
      /map
        ↓
Classical frontier exploration
        ↓
      Nav2
        ↓
Stretch 3 navigation
```

The following components have been validated:

```text
Nav2
ROS 2 Humble
Stretch 3 MuJoCo
RoboCasa
2D LiDAR
SLAM Toolbox
OccupancyGrid /map
TF map → odom → base_link
NavigateToPose
Frontier detection
Classical nearest-frontier exploration
Navigation timeout handling
```

---

## 4. ROS 2 packages

The workspace contains three ROS 2 packages.

### exploration_core

Core Python package containing the exploration algorithms and ROS 2 nodes.

Executables:

```text
classical_explorer_node
classical_explorer_timeout_node
information_gain_explorer_node
information_gain_distance_explorer_node
bayesian_explorer_node
bayesian_clustered_explorer_node
lidar_frontier_node
```

Check:

```bash
ros2 pkg executables exploration_core
```

Expected:

```text
exploration_core bayesian_clustered_explorer_node
exploration_core bayesian_explorer_node
exploration_core classical_explorer_node
exploration_core classical_explorer_timeout_node
exploration_core information_gain_distance_explorer_node
exploration_core information_gain_explorer_node
exploration_core lidar_frontier_node
```

### exploration_interfaces

Custom ROS 2 interfaces used by the exploration framework.

Current messages:

```text
exploration_interfaces/msg/Frontier
exploration_interfaces/msg/FrontierArray
```

Inspect them with:

```bash
ros2 interface show exploration_interfaces/msg/Frontier
```

and:

```bash
ros2 interface show exploration_interfaces/msg/FrontierArray
```

### exploration_bringup

Package reserved for exploration-related launch and bring-up functionality.

---

## 5. Build exploration workspace

Load the ROS and Stretch environments:

```bash
source /opt/ros/humble/setup.bash
source ~/ament_ws/install/setup.bash
```

Enter the exploration workspace:

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3/exploration/exploration_ws
```

Build:

```bash
colcon build --symlink-install
```

For changes limited to `exploration_core`:

```bash
colcon build --symlink-install \
    --packages-select exploration_core
```

After building:

```bash
source install/setup.bash
```

Verify the packages:

```bash
ros2 pkg list | grep exploration
```

Expected:

```text
exploration_bringup
exploration_core
exploration_interfaces
```

---

## 6. Current algorithmic architecture

The exploration framework currently separates algorithmic logic from ROS 2 integration.

The classical baseline is implemented as:

```text
baseline/classical_explorer.py
```

and the ROS 2 integration is implemented in:

```text
nodes/classical_explorer_node.py
```

This separation is intentional.

The baseline algorithm can therefore be tested without coupling the algorithm itself to ROS 2 communication.

---

# 7. Classical frontier baseline

The first validated exploration algorithm is based on the previously working physical Stretch 3 `explorer.py`.

The algorithm is deliberately simple and serves as the **fixed classical baseline** for later experiments.

The baseline pipeline is:

```text
OccupancyGrid
     ↓
Find frontier cells
     ↓
Ignore visited frontiers
     ↓
Calculate distance from robot
     ↓
Select nearest frontier
     ↓
Convert grid coordinates to world coordinates
     ↓
Send NavigateToPose goal
```

## 7.1 Frontier definition

A frontier is a free occupancy-grid cell adjacent to at least one unknown cell.

The current baseline uses:

```text
unknown = -1
free = 0
```

The detection considers the surrounding 3 × 3 neighborhood.

---

## 7.2 Frontier selection

The baseline selects the nearest unvisited frontier using Euclidean distance in grid coordinates:

```text
distance =
sqrt(
    (robot_row - frontier_row)^2 +
    (robot_col - frontier_col)^2
)
```

No information gain, Bayesian prediction, cost weighting or learned scoring is currently applied.

The classical baseline should remain stable, so that future algorithms can be compared against it.

---

## 7.3 Visited frontiers

Selected frontier cells are stored in:

```text
visited_frontiers
```

This prevents the same frontier cell from being repeatedly selected.

---

## 7.4 Goal conversion

Selected grid coordinates are converted to map/world coordinates using the occupancy-grid origin and resolution:

```text
goal_x = origin_x + (column + 0.5) * resolution
goal_y = origin_y + (row + 0.5) * resolution
```

The resulting position is sent to Nav2 using:

```text
NavigateToPose
```

---

# 8. Running the classical baseline

The simulation, SLAM and Nav2 infrastructure must already be running. See in: `mujoco-stretch3/scripts/README.md`

Load the exploration workspace:

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3/exploration/exploration_ws

source /opt/ros/humble/setup.bash
source ~/ament_ws/install/setup.bash
source install/setup.bash
```

Run:

```bash
ros2 run exploration_core classical_explorer_node
```

The node reports:

```text
Classical Explorer Node Started
Listening to /map
```

and periodically performs exploration cycles.

---

## 9. Classical baseline telemetry

Each exploration cycle reports:

```text
frontiers
map_conversion
detection
selection
total
```

Example:

```text
Exploration cycle:
frontiers=144,
map_conversion=0.0000s,
detection=0.0177s,
selection=0.0001s,
total=0.0178s
```

The selected frontier is also reported:

```text
Selected nearest frontier:
grid=(63, 42),
distance=4.666 cells,
goal=(3.756, -1.036)
```

Navigation state is reported through:

```text
Navigation goal accepted
Navigation result received: status=4
```

where `status=4` represents a successfully completed navigation action.

---

# 10. Classical baseline validation

The classical baseline has been validated in the Stretch 3 MuJoCo environment.

Observed behavior included:

```text
frontier detection
        ↓
nearest frontier selection
        ↓
  NavigateToPose
        ↓
  goal accepted
        ↓
navigation completed
        ↓
next frontier selected
```

Multiple navigation goals were completed successfully during validation.

The baseline therefore provides the current reference implementation for future algorithmic comparisons.

---

# 11. Navigation timeout variant

A second executable extends the classical baseline with navigation timeout and recovery handling:

```text
classical_explorer_timeout_node
```

The frontier detection and nearest-frontier selection algorithm are unchanged.

The additional behavior is:

```text
Navigation goal
      ↓
Goal remains active
      ↓
Timeout exceeded
      ↓
Cancel navigation goal
      ↓
Wait for cancellation result
      ↓
Continue exploration
      ↓
Select next frontier
```

This prevents one unreachable or stalled frontier from blocking the complete exploration experiment.

---

## 11.1 Running the timeout variant

Run with the default timeout:

```bash
ros2 run exploration_core classical_explorer_timeout_node
```

The default configuration is:

```text
exploration_period = 5.0 s
navigation_timeout = 60.0 s
```

A custom timeout can be supplied without modifying the source code.

Example:

```bash
ros2 run exploration_core classical_explorer_timeout_node \
    --ros-args -p navigation_timeout:=15.0
```

---

## 11.2 Timeout validation

The timeout mechanism has been validated experimentally.

Example behavior:

```text
Navigation goal accepted
Navigation goal is still active; elapsed=5.0s
Navigation goal is still active; elapsed=10.0s
Navigation goal is still active; elapsed=15.0s
Navigation goal exceeded timeout (15.0s)
Navigation goal cancellation requested successfully
Navigation result: CANCELED
```

The next exploration cycle then selects another frontier.

This confirms that a stalled navigation goal no longer permanently blocks the exploration loop.

---

# 12. Frontier detector node

The workspace also contains the standalone frontier detector:

```bash
ros2 run exploration_core lidar_frontier_node
```

It subscribes to:

```text
/map
```

and publishes:

```text
/frontiers
```

The message type is:

```text
exploration_interfaces/msg/FrontierArray
```

Inspect the topic:

```bash
ros2 topic info /frontiers
```

Inspect one message:

```bash
ros2 topic echo /frontiers --once
```

---

# 13. Useful runtime checks

Check the exploration nodes:

```bash
ros2 node list | grep exploration
```

Check the map:

```bash
ros2 topic info /map
```

Check the LiDAR:

```bash
ros2 topic hz /scan_filtered
```

Check the frontier topic:

```bash
ros2 topic info /frontiers
```

Check Nav2:

```bash
ros2 action list | grep navigate_to_pose
```

Check TF:

```bash
ros2 run tf2_ros tf2_echo map base_link
```

Check robot odometry:

```bash
ros2 run tf2_ros tf2_echo odom base_link
```

---

# 14. Algorithmic testing workflow

The recommended algorithm-development workflow is:

```text
1. Start validated MuJoCo + RoboCasa environment
                ↓
2.     Start SLAM Toolbox
                ↓
3.         Start Nav2
                ↓
4.     Verify /map and TF
                ↓
5. Start selected exploration algorithm
                ↓
6. Record exploration telemetry
                ↓
7. Compare algorithm performance
```

The infrastructure should remain unchanged while comparing exploration algorithms.

Only the exploration algorithm should be changed between experiments whenever possible.

---

# 15. Baseline as the fixed control method

The following algorithm should be treated as the fixed classical reference:

```text
Classical nearest-frontier exploration
```

Its decision rule is:

```text
select the nearest unvisited frontier
```

The baseline should not be modified when implementing future algorithms.

Future methods should be implemented as separate algorithms or executables so that the comparison remains reproducible.

---

# 16. Current algorithmic testing framework development status

Current exploration algorithm family contains the following separate executables:

Planned progression:

```text
classical_explorer_node
classical_explorer_timeout_node
information_gain_explorer_node
information_gain_distance_explorer_node
bayesian_explorer_node
bayesian_clustered_explorer_node
```

Given development progression is:

```text
Classical nearest-frontier exploration
              ↓
Information-gain frontier selection
              ↓
Information-gain / distance selection
              ↓
Bayesian expected information gain
              ↓
Queue-based Bayesian frontier search
              ↓
Bayesian frontier clustering and candidate reduction
```

Current development stage has therefore moved beyond the initial
classical baseline and includes validated information-gain and Bayesian
selection methods as well as a computationally optimized clustered Bayesian
variant.

---
## 16.1 Validation scripts

The main algorithmic validation scripts are:

```text
exploration_core/tests/validate_information_gain.py
exploration_core/tests/validate_information_gain_distance.py
exploration_core/tests/validate_bayesian_information_gain.py
exploration_core/tests/analyze_bayesian_sensitivity.py
exploration_core/tests/validate_bayesian_explorer.py
exploration_core/tests/validate_bayesian_clustering.py
```

Their roles are:

```text
validate_information_gain.py
    Independent validation of Information Gain values and selection.

validate_information_gain_distance.py
    Independent validation of Information Gain / distance selection.

validate_bayesian_information_gain.py
    Validation of the Bayesian expected-information-gain model.

analyze_bayesian_sensitivity.py
    Sensitivity analysis for sensor probability and range-decay parameters.

validate_bayesian_explorer.py
    Independent validation of Bayesian EIG / distance frontier selection.

validate_bayesian_clustering.py
    Validation of frontier clustering, candidate reduction, speedup and
    cluster-level selection preservation.
```

The test scripts are intentionally kept separate from the ROS 2 navigation
nodes so that algorithmic correctness can be checked independently of Nav2
execution.

---

## 16.2 Next experimental stage

In next stage is systematic comparison of the implemented exploration
algorithms under controlled simulation conditions.

Possible future planned measurements include:

```text
exploration time
map coverage
reference-map coverage error
distance travelled
number of navigation goals
number of successfully completed goals
number of failed navigation goals
number of canceled navigation goals
frontier detection time
frontier selection time
total algorithmic computation time
```

The exact metrics reference map and coverage methodology should be defined before the comparative experiments begin.

---

# 17. Reproducibility principle

The validated infrastructure should be treated as a fixed experimental platform.

Important fixed components include:

```text
MuJoCo environment
RoboCasa environment
LiDAR topic
SLAM Toolbox configuration
TF structure
Nav2 configuration
```

The exploration algorithm is the primary experimental variable.

This separation makes it possible to compare different exploration strategies without simultaneously changing the simulation or navigation infrastructure.

---

# 18. Current validated configuration

The current SLAM configuration used by the MuJoCo workflow includes:

```yaml
scan_topic: /scan_filtered
transform_publish_period: 0.02
transform_timeout: 0.0
min_laser_range: 0.18
max_laser_range: 20.0
```

The `transform_timeout: 0.0` setting is important for the current MuJoCo + SLAM Toolbox timing configuration.

The Nav2 local and global costmaps use:

```text
/scan_filtered
```

as their LiDAR observation topic.

---

# 19. Development rule

When developing a new exploration algorithm:

```text
Do not modify the validated classical baseline.
```

Instead:

```text
classical baseline
        +
  new algorithm
```

should produce a new executable or clearly separated implementation.

This makes experimental comparisons reproducible and preserves a stable control method.

---

# 20. Current status

The current exploration framework has reached the following state:

```text
ROS 2 workspace                         ✅
Custom exploration interfaces           ✅
Frontier detector                       ✅
Classical nearest-frontier baseline     ✅
TF-based robot pose                     ✅
Nav2 NavigateToPose integration         ✅
Navigation timeout handling             ✅
MuJoCo validation                       ✅
Repeated frontier navigation            ✅
```

The next major development stage is to implement and evaluate more informed frontier-selection strategies while keeping the classical nearest-frontier method as the fixed reference.
