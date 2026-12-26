# Stretch 3 RoboCasa exploration benchmark

This bundle measures and compares three exploration algorithms in one RoboCasa scene using the same ROS 2 Humble, SLAM Toolbox, and Nav2 setup:

- `classical_timeout` — classical nearest-frontier baseline
- `information_gain` — information-gain frontier selection
- `clustered_bayesian` — clustered Bayesian expected-information-gain selection

The current comparison scene is `L-shaped`, style `Farmhouse`, task `PnPCounterToCab`. The ROS domain is `47`. Measurement uses wall time, `base_link`, a 5-second exploration period, a 60-second navigation timeout, and a 2-metre information radius where the algorithm uses that parameter. The planned long series has three repetitions of 180 seconds per algorithm.

## Measurement outputs

The observer writes one directory per run under `benchmark_results/<run-id>/`:

- `results.json` contains the run metrics and manifest, including algorithm parameters, scene, start pose, ROS environment, Git state, navigation outcomes, wall-clock duration, simulation-clock duration, and their sim-to-real ratio. The ratio is computed from `/clock` over the measured run; it is `null` with a status explaining why if the clock is unavailable or does not advance.
- `trial_summary.csv` includes `measured_wall_s`, `sim_time_elapsed_s`, and `sim_to_real_time_ratio` for each trial.
- `final_map.json` and `map_timeseries.csv` contain occupancy counts and known mapped area.
- `trajectory.csv` contains the path in odom and map coordinates.
- `algorithm_cycles.csv` contains timing values parsed from explorer logs.
- `trajectory_map.svg` and `coverage_over_time.svg` visualize the map/path and known mapped area over time.
- `observer.log`, `explorer.log`, and `trial_runner.json` record process output and runner details.
- During shutdown, the runner requests cancellation of active `/navigate_to_pose` goals and waits for terminal action status before stopping the explorer. It repeats the cancellation check after explorer shutdown to catch a goal issued during the first cleanup window. The outcome is stored in `navigation_cleanup.jsonl` and `trial_runner.json`; a failed cleanup makes the run ineligible.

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

The runner randomly shuffles the starting algorithm order from a recorded order seed, then rotates that order for later repetitions. This balances each algorithm's position across three repetitions. To inspect the schedule without launching nodes, use `--dry-run`; it prints the order seed. Pass that value with `--order-seed N` to reproduce the same order.

The runner starts the observer first and waits until it has received a map and captured the robot's map-frame initial pose before starting the explorer. If either is unavailable before the ready timeout, the trial fails setup instead of silently starting without baseline data. Each run records the first occupancy-grid state, compares it with the final grid, and reports whether the occupancy changed and the known-cell delta. This comparison documents map evolution; it cannot prove that SLAM itself was reset. The summary marks a run eligible only when reset was confirmed and the pre-run map and pose checks passed. Failed or aborted trials remain in the output and should not be silently removed.

Before the main series, verify executable and algorithm names:

```bash
ros2 pkg executables exploration_core | grep -E \
  'classical_explorer_timeout_node|information_gain_explorer_node|bayesian_clustered_explorer_node'
python3 -m benchmark_bundle.observer_node --help
python3 -m benchmark_bundle.run_trials --dry-run \
  --algorithms classical_timeout information_gain clustered_bayesian \
  --repetitions 3
```

## Reproducibility limits

The current RoboCasa launch path does not expose a simulator seed. Record the measured `initial_pose_map` for every run and inspect it across the series; do not claim deterministic replay from the current launch setup. A manual reset is necessary, but it does not guarantee identical scene randomness or starting pose.

If a validated traversable-floor mask is prepared later, pass it with `--ground-truth-mask`. Only then report `coverage_percent` or `time_to_target_s`. Do not derive the reference mask from an explorer's final map.

## Tests

Run the unit tests from `exploration/exploration_ws`:

```bash
python3 -m py_compile benchmark_bundle/observer_node.py benchmark_bundle/run_trials.py benchmark_bundle/navigation_cleanup.py
python3 -m unittest discover -s benchmark_bundle/tests -v
```
