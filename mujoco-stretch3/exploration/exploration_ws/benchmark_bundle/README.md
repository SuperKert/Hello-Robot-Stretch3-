# Stretch 3 RoboCasa exploration benchmark

This bundle measures and compares three exploration algorithms in one RoboCasa scene using the same ROS 2 Humble, SLAM Toolbox, and Nav2 setup:

- `classical_timeout` — classical nearest-frontier baseline
- `information_gain` — information-gain frontier selection
- `clustered_bayesian` — clustered Bayesian expected-information-gain selection

The current comparison scene is `L-shaped`, style `Farmhouse`, task `PnPCounterToCab`. The ROS domain is `47`. Measurement uses wall time, `base_link`, a 5-second exploration period, a 60-second navigation timeout, and a 2-metre information radius where the algorithm uses that parameter. The planned long series has three repetitions of 180 seconds per algorithm.

## Fair comparison checklist

- Reset simulator, SLAM, Nav2 and explorer between runs; use the same scene, start pose, sensor settings, map resolution, navigation settings and robot speed limits.
- Set the same `navigation_timeout` and `exploration_period` for all methods that expose them. Record all method-specific parameters.
- Keep failed/aborted runs in the dataset and document the reason. Do not silently drop runs.
- Compare fixed-duration final coverage and coverage-over-time curves. If reporting time-to-target, set the target after a pilot and before the main runs; non-reaching runs remain in the dataset as “not reached”. Report median and quartiles across repeats; keep per-run results.

## Measurement outputs

The observer writes one directory per run under `benchmark_results/<run-id>/`:

- `results.json` contains the run metrics and manifest, including algorithm parameters, scene, start pose, ROS environment, Git state, and navigation outcomes.
- `final_map.json` and `map_timeseries.csv` contain occupancy counts and known mapped area.
- `trajectory.csv` contains the path in odom and map coordinates.
- `algorithm_cycles.csv` contains timing values parsed from explorer logs.
- `trajectory_map.svg` and `coverage_over_time.svg` visualize the map/path and known mapped area over time.
- `observer.log`, `explorer.log`, and `trial_runner.json` record process output and runner details.

No fixed ground-truth floor mask is used in the current experiment. Therefore `known_area_m2` is the mapping-area measure and `coverage_percent` remains empty. Do not interpret known mapped area as a percentage of the scene.

## Environment and startup order

The runner does not launch or reset RoboCasa, SLAM, or Nav2. Start them in this order and use identical settings for every trial:

1. Source the Stretch environment and set `ROS_DOMAIN_ID=47`.
2. Launch RoboCasa with layout `L-shaped` and style `Farmhouse`; wait for `stretch_mujoco_driver started`.
3. Launch SLAM with `scripts/run_slam.sh`; wait for the lidar registration and `/map`.
4. Launch Nav2 using `~/nav2_params_pose_progress.yaml`; verify planner and controller are active.
5. Run the trial series below.

Before **each individual trial**, reset RoboCasa, SLAM, and Nav2 to the agreed starting setup and confirm a fresh map. Press Enter at the runner prompt only after that reset. Type `TRIAL` to continue without a reset; the run is recorded but marked `comparison_eligible: false`. Type `q` to stop the series. The runner records operator confirmation but cannot prove that the simulator reset correctly.

## Run a three-algorithm series

From `exploration/exploration_ws`, with the project environment and `install_base_link` overlay sourced:

```bash
export ROS_DOMAIN_ID=47
python3 -m benchmark_bundle.run_trials \
  --algorithms classical_timeout information_gain clustered_bayesian \
  --repetitions 3 \
  --scene 'layout=L-shaped;style=Farmhouse' \
  --scene-task PnPCounterToCab \
  --duration 180 \
  --time-source wall \
  --base-frame base_link \
  --exploration-period 5 \
  --navigation-timeout 60 \
  --information-radius 2
```

At the start of each series, the runner randomly shuffles the requested algorithms, then rotates that starting order across repetitions to balance trial positions. The series JSON stores the exact `planned_order`, so the executed sequence is recorded without a separate seed option. Use `--dry-run` to inspect a newly randomized schedule before launching nodes.

Supported `--algorithm` values and expected ROS node names:

| Value | Node |
|---|---|
<<<<<<< HEAD
| classical_timeout | classical_explorer_timeout |
| information_gain | information_gain_explorer |
| information_gain_distance | information_gain_distance_explorer |
| bayesian_eigd | bayesian_explorer |
| clustered_bayesian_eigd | bayesian_clustered_explorer |
| classical_unbounded | classical_explorer |
=======
| `classical_timeout` | `classical_explorer_timeout` |
| `information_gain` | `information_gain_explorer` |
| `information_gain_distance` | `information_gain_distance_explorer` |
| `bayesian_eigd` | `bayesian_explorer` |
| `clustered_bayesian` | `bayesian_clustered_explorer` |
| `classical_unbounded` | `classical_explorer` |
>>>>>>> 96a78e3 (Randomize and document benchmark trial order)

The runner starts the observer first, waits for it to be ready, starts one explorer, and stops that explorer after measurement. It saves `benchmark_results/trial_summary.csv`, one series JSON manifest, and each run's files. Failed or aborted trials remain in the output and should not be silently removed.

Before the main series, verify executable and algorithm names:

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3/exploration/exploration_ws
ros2 pkg executables exploration_core | grep -E \
  'classical_explorer_timeout_node|information_gain_explorer_node|bayesian_clustered_explorer_node'
python3 -m benchmark_bundle.observer_node --help
python3 -m benchmark_bundle.run_trials --dry-run \
  --algorithms classical_timeout information_gain clustered_bayesian \
  --repetitions 3
```

## Tests

Run the unit tests from `exploration/exploration_ws`:

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3/exploration/exploration_ws
python3 -m py_compile benchmark_bundle/observer_node.py benchmark_bundle/run_trials.py
python3 -m unittest discover -s benchmark_bundle/tests -v
```

## Reproducibility limits

The current RoboCasa launch path does not expose a simulator seed. Record the measured `initial_pose_map` for every run and inspect it across the series; do not claim deterministic replay from the current launch setup. A manual reset is necessary, but it does not guarantee identical scene randomness or starting pose.
