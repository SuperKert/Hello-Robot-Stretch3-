# Stretch 3 RoboCasa Exploration Benchmark

This bundle measures and compares three exploration algorithms in one RoboCasa scene using the same ROS 2 Humble, SLAM Toolbox, and Nav2 setup:

- `classical_timeout` — classical nearest-frontier baseline
- `information_gain` — information-gain frontier selection
- `clustered_bayesian` — clustered Bayesian expected-information-gain selection

Configured RoboCasa task is `PnPCounterToCab`, with layout `L-shaped` and style `Farmhouse`. RoboCasa randomizes scene placement. Each trial therefore samples a new scene and may have a different starting pose.

Benchmark uses wall-clock duration, `base_link`, a 5-second exploration period, a 60-second navigation timeout, and a 2-metre information radius where supported by the algorithm. Keep these settings identical across trials in the same comparison series.

## Run a three-algorithm series

Use single-host supervisor for an unattended series. Before each trial, it checks for stale ROS nodes, launches a fresh RoboCasa, SLAM, and Nav2 stack, waits for `/map`, `/scan_filtered`, and active Nav2 planner and controller nodes, then runs the trial. It shuts down the stack before starting the next trial. If startup or a trial fails, the supervisor stops the series and preserves the logs and partial results.

From `exploration/exploration_ws`, source the Stretch environment and `install_base_link` overlay, then run:

```bash
cd ~/Hello-Robot-Stretch3-/mujoco-stretch3
source setup/env.sh
source exploration/exploration_ws/install_base_link/setup.bash
export ROS_DOMAIN_ID=47

cd exploration/exploration_ws
python3 -m benchmark_bundle.run_autonomous_series \
  --algorithms classical_timeout information_gain clustered_bayesian \
  --repetitions 3 \
  --duration 900 \
  --nav2-params "$HOME/nav2_params_pose_progress.yaml" \
  --ros-domain-id 47
```

`--duration 900` gives each trial a 15-minute wall-clock budget. For 30-minute trials, use `--duration 1800`; nine runs then require at least 4.5 hours plus stack restarts. Use the same duration for every trial in a series. Do not start another supervisor or ROS stack in the same ROS domain on the host.

Supervisor records randomized algorithm order and its seed, host and Slurm allocation, per-trial reset source, and trial results. CPU and GPU monitoring logs are written when the required monitoring tools are available. RoboCasa scenes are independently randomized between trials, so these runs are not deterministic replays of the same environment. With three repetitions per algorithm, report the observed spread and treat the results as an initial randomized comparison.

## Validate trial results

Review every trial before including it in an analysis. Check:

- `comparison_eligible` is `true`.
- `start_state_validation` confirms the initial map and map-frame pose were captured before explorer startup.
- `sim_to_real_time_ratio_status` is `available`.
- Navigation outcomes and the navigation cleanup record are present.
- The supervisor reset confirmation is recorded.

Keep failed and ineligible trials in the dataset and document why a trial is excluded from a particular analysis. Do not silently remove aborted or incomplete runs.

## Measurement outputs

Observer writes one directory per run under `benchmark_results/<run-id>/`:

- `results.json` contains the run metrics and manifest, including algorithm parameters, scene, start pose, ROS environment, Git state, navigation outcomes, wall-clock duration, simulation-clock duration, and their sim-to-real ratio. The ratio is computed from `/clock` over the measured run; it is `null` with a status explaining why if the clock is unavailable or does not advance.
- `trial_summary.csv` includes `measured_wall_s`, `sim_time_elapsed_s`, and `sim_to_real_time_ratio` for each trial.
- `final_map.json` and `map_timeseries.csv` contain occupancy counts and known mapped area.
- `trajectory.csv` contains the path in odom and map coordinates.
- `algorithm_cycles.csv` contains timing values parsed from explorer logs.
- `trajectory_map.svg` and `coverage_over_time.svg` visualize the map/path and known mapped area over time.
- `observer.log`, `explorer.log`, and `trial_runner.json` record process output and runner details.
- `navigation_cleanup.jsonl` records the goal-cancellation checks before and after explorer shutdown.

Use the map-frame trajectory to overlay the path on that trial's occupancy map. Do not overlay odom coordinates directly on a SLAM map because the map-to-odom transform may change during a run. Since scenes are randomized, inspect each map with its own trajectory; do not treat different runs' maps as the same geometry.

To generate the map and mapping-progress SVGs after the series, run this from `exploration/exploration_ws`:

```bash
find benchmark_results/autonomous_* -path '*/results.json' -print0 |
while IFS= read -r -d '' result; do
  result_dir=$(dirname "$result")
  python3 -m benchmark_bundle.render_results "$result_dir"
done
```

This creates `trajectory_map.svg` and `coverage_over_time.svg` in each trials results directory, when the required map and trajectory files are present.

## Manual trial runner

`benchmark_bundle.run_trials` is lower-level runner for cases, where RoboCasa, SLAM, and Nav2 are managed manually. It does not restart those processes. Reset the stack and verify readiness before each trial when using this mode.

From `exploration/exploration_ws`, with the project environment and `install_base_link` overlay sourced:

```bash
export ROS_DOMAIN_ID=47
python3 -m benchmark_bundle.run_trials \
  --algorithms information_gain \
  --repetitions 1 \
  --scene 'layout=L-shaped;style=Farmhouse' \
  --scene-task PnPCounterToCab \
  --duration 900 \
  --time-source wall \
  --base-frame base_link \
  --exploration-period 5 \
  --navigation-timeout 60 \
  --information-radius 2
```

Given runner waits for a map and a map-frame initial pose before starting the explorer. It records the initial occupancy-grid state, compares it with the final map, and reports occupancy changes and known-cell deltas. This documents map evolution; it does not by itself prove that SLAM was reset.

## Reproducibility limits

RoboCasa launch path does not currently expose a scene seed. Record and inspect each trial's `initial_pose_map`; do not claim deterministic replay. Automatic stack restart provides a consistent reset procedure, but it does not make randomized scene placements or starting poses identical.

## Tests

Run the unit tests from `exploration/exploration_ws`:

```bash
python3 -m py_compile \
  benchmark_bundle/run_autonomous_series.py \
  benchmark_bundle/observer_node.py \
  benchmark_bundle/run_trials.py \
  benchmark_bundle/navigation_cleanup.py

python3 -m unittest discover -s benchmark_bundle/tests -v
```
