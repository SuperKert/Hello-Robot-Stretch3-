#!/usr/bin/env python3
"""Run a controlled, repeatable comparison of Stretch exploration nodes.

RoboCasa, SLAM, and Nav2 remain externally managed. Before each trial this
runner pauses for a full environment reset, then starts the observer first,
starts one explorer, stops it when measurement ends, and renders the result.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import random
import secrets
import signal
import subprocess
import sys
import time
import uuid
from pathlib import Path
from typing import Any


EXPLORER_EXECUTABLES = {
    "classical_timeout": "classical_explorer_timeout_node",
    "information_gain": "information_gain_explorer_node",
    "clustered_bayesian": "bayesian_clustered_explorer_node",
}
SUMMARY_FIELDS = [
    "run_id", "repetition", "algorithm", "scene", "runner_status",
    "comparison_eligible", "reset_confirmed_by_operator",
    "initial_pose_pre_run", "first_map_pre_run", "map_occupancy_changed",
    "known_cells_delta",
    "measured_time_s", "measured_wall_s", "sim_time_elapsed_s",
    "sim_to_real_time_ratio", "path_length_m", "known_area_m2",
    "coverage_percent", "navigation_succeeded", "navigation_aborted",
    "navigation_canceled", "observer_exit_code", "explorer_exit_code",
]


def build_trial_plan(
    algorithms: list[str], repetitions: int, order_seed: int = 0
) -> list[dict[str, Any]]:
    """Shuffle starting order once, then rotate it to balance run position."""
    if not algorithms:
        raise ValueError("at least one algorithm is required")
    starting_order = list(algorithms)
    random.Random(order_seed).shuffle(starting_order)
    plan = []
    for repetition in range(1, repetitions + 1):
        offset = (repetition - 1) % len(algorithms)
        order = starting_order[offset:] + starting_order[:offset]
        for algorithm in order:
            plan.append({"repetition": repetition, "algorithm": algorithm})
    return plan


def make_run_id(scene: str, algorithm: str, repetition: int) -> str:
    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    scene_slug = "".join(c.lower() if c.isalnum() else "_" for c in scene)
    scene_slug = "_".join(part for part in scene_slug.split("_") if part)[:28]
    return f"{scene_slug}_{algorithm}_r{repetition:02d}_{stamp}_{uuid.uuid4().hex[:4]}"


def _signal_process(proc: subprocess.Popen[Any], sig: int) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, sig)
    except ProcessLookupError:
        pass
    except OSError:
        try:
            proc.send_signal(sig)
        except ProcessLookupError:
            pass


def stop_process(proc: subprocess.Popen[Any] | None, grace_s: float = 5.0) -> int | None:
    if proc is None:
        return None
    if proc.poll() is None:
        _signal_process(proc, signal.SIGINT)
        try:
            return proc.wait(timeout=grace_s)
        except subprocess.TimeoutExpired:
            _signal_process(proc, signal.SIGTERM)
            try:
                return proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                _signal_process(proc, signal.SIGKILL)
    return proc.wait()


def _cancel_navigation_goals(
    env: dict[str, str], result_dir: Path, phase: str, timeout_s: float = 8.0,
) -> dict[str, Any]:
    """Cancel active NavigateToPose goals and wait for their terminal statuses."""
    command = [
        sys.executable, "-m", "benchmark_bundle.navigation_cleanup",
        "--timeout", str(timeout_s),
    ]
    try:
        completed = subprocess.run(
            command, cwd=Path.cwd(), env=env, capture_output=True, text=True,
            timeout=timeout_s + 5.0, check=False,
        )
        record = {
            "phase": phase,
            "return_code": completed.returncode,
            "stdout": completed.stdout.strip(),
            "stderr": completed.stderr.strip(),
        }
    except (OSError, subprocess.TimeoutExpired) as exc:
        record = {
            "phase": phase,
            "return_code": 1,
            "stdout": "",
            "stderr": str(exc),
        }
    log_path = result_dir / "navigation_cleanup.jsonl"
    with log_path.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(record, ensure_ascii=False) + "\n")
    return record


def wait_for_log_marker(
    proc: subprocess.Popen[Any], log_path: Path, marker: str, timeout_s: float
) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            contents = log_path.read_text(encoding="utf-8", errors="replace")
        except FileNotFoundError:
            contents = ""
        if marker in contents:
            return
        if proc.poll() is not None:
            raise RuntimeError(
                f"Observer exited early ({proc.returncode}) before '{marker}'."
            )
        time.sleep(0.1)
    raise TimeoutError(f"Timed out waiting for observer marker: {marker}")


def _write_json(path: Path, data: Any) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    os.replace(temporary, path)


def _attach_runner_manifest(result_dir: Path, record: dict[str, Any]) -> None:
    result_path = result_dir / "results.json"
    if not result_path.exists():
        return
    result = json.loads(result_path.read_text(encoding="utf-8"))
    manifest = result.setdefault("manifest", {})
    manifest["trial_execution"] = {
        "series_id": record["series_id"],
        "repetition": record["repetition"],
        "trial_index": record["trial_index"],
        "trial_count": record["trial_count"],
        "reset_confirmed_by_operator": record["reset_confirmed_by_operator"],
        "comparison_eligible": record["comparison_eligible"],
        "run_class": record["run_class"],
        "runner_status": record["runner_status"],
        "observer_exit_code": record["observer_exit_code"],
        "explorer_exit_code": record["explorer_exit_code"],
    }
    _write_json(result_path, result)


def _read_result_row(
    result_dir: Path, trial: dict[str, Any], scene: str,
    runner_status: str, observer_code: int | None, explorer_code: int | None,
    comparison_eligible: bool, reset_confirmed: bool,
) -> dict[str, Any]:
    result_path = result_dir / "results.json"
    result = json.loads(result_path.read_text(encoding="utf-8")) if result_path.exists() else {}
    final_map = result.get("final_map", {})
    nav = result.get("navigation_goal_outcomes", {})
    start_state = result.get("start_state_validation", {})
    map_evolution = result.get("map_evolution", {})
    return {
        "run_id": result_dir.name,
        "repetition": trial["repetition"],
        "algorithm": trial["algorithm"],
        "scene": scene,
        "runner_status": runner_status,
        "comparison_eligible": comparison_eligible,
        "reset_confirmed_by_operator": reset_confirmed,
        "initial_pose_pre_run": start_state.get("initial_pose_captured_before_explorer_start", False),
        "first_map_pre_run": start_state.get("first_map_received_before_explorer_start", False),
        "map_occupancy_changed": map_evolution.get("occupancy_changed"),
        "known_cells_delta": map_evolution.get("known_cells_delta"),
        "measured_time_s": result.get("measured_time_s"),
        "measured_wall_s": result.get("measured_wall_s"),
        "sim_time_elapsed_s": result.get("sim_time_elapsed_s"),
        "sim_to_real_time_ratio": result.get("sim_to_real_time_ratio"),
        "path_length_m": result.get("path_length_m"),
        "known_area_m2": final_map.get("known_area_m2"),
        "coverage_percent": final_map.get("coverage_percent"),
        "navigation_succeeded": nav.get("succeeded", 0),
        "navigation_aborted": nav.get("aborted", 0),
        "navigation_canceled": nav.get("canceled", 0),
        "observer_exit_code": observer_code,
        "explorer_exit_code": explorer_code,
    }


def _write_summary(path: Path, rows: list[dict[str, Any]]) -> None:
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=SUMMARY_FIELDS, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def _commands(args: argparse.Namespace, algorithm: str, run_id: str) -> tuple[list[str], list[str]]:
    params: dict[str, Any] = {
        "exploration_period_s": args.exploration_period,
        "navigation_timeout_s": args.navigation_timeout,
    }
    ros_params = [
        "-p", f"exploration_period:={args.exploration_period}",
        "-p", f"navigation_timeout:={args.navigation_timeout}",
    ]
    if algorithm in {"information_gain", "clustered_bayesian"}:
        params["information_radius_m"] = args.information_radius
        ros_params.extend(["-p", f"information_radius:={args.information_radius}"])

    observer = [
        sys.executable, "-m", "benchmark_bundle.observer_node",
        "--algorithm", algorithm,
        "--scene", args.scene,
        "--scene-task", args.scene_task,
        "--run-id", run_id,
        "--duration", str(args.duration),
        "--time-source", args.time_source,
        "--base-frame", args.base_frame,
        "--odom-frame", args.odom_frame,
        "--map-sample-period", str(args.map_sample_period),
        "--occupied-threshold", str(args.occupied_threshold),
        "--out-dir", str(args.out_dir),
        "--parameters-json", json.dumps(params, separators=(",", ":")),
    ]
    if args.scene_seed is not None:
        observer.extend(["--scene-seed", str(args.scene_seed)])
    if args.ground_truth_mask:
        observer.extend(["--ground-truth-mask", str(args.ground_truth_mask)])
    if args.target_coverage_percent is not None:
        observer.extend(["--target-coverage-percent", str(args.target_coverage_percent)])

    explorer = ["ros2", "run", "exploration_core", EXPLORER_EXECUTABLES[algorithm],
                "--ros-args", *ros_params]
    return observer, explorer


def run_trial(args: argparse.Namespace, trial: dict[str, Any], index: int, total: int) -> dict[str, Any]:
    run_id = make_run_id(args.scene, trial["algorithm"], trial["repetition"])
    result_dir = args.out_dir / run_id
    result_dir.mkdir(parents=True, exist_ok=False)
    observer_log = result_dir / "observer.log"
    explorer_log = result_dir / "explorer.log"
    observer_command, explorer_command = _commands(args, trial["algorithm"], run_id)
    reset_text = (
        f"Trial {index}/{total}: {trial['algorithm']} repetition {trial['repetition']}\n"
        "After a full RoboCasa/SLAM/Nav2 reset, press Enter to confirm and continue.\n"
        "To run without reset, type TRIAL (marked ineligible for comparison).\n"
        "Type q to stop the series: "
    )
    while True:
        answer = input(reset_text).strip().upper()
        if answer in {"", "RESET", "TRIAL"}:
            break
        if answer == "Q":
            result_dir.rmdir()
            raise KeyboardInterrupt("Trial series stopped by operator.")
        print("Press Enter after reset, type TRIAL without reset, or q to stop.")
    reset_confirmed = answer in {"", "RESET"}
    comparison_eligible = reset_confirmed

    env = os.environ.copy()
    if args.ros_domain_id is not None:
        env["ROS_DOMAIN_ID"] = str(args.ros_domain_id)

    observer_proc: subprocess.Popen[Any] | None = None
    explorer_proc: subprocess.Popen[Any] | None = None
    observer_code: int | None = None
    explorer_code: int | None = None
    navigation_cleanup: list[dict[str, Any]] = []
    status = "failed"
    started_utc = dt.datetime.now(dt.timezone.utc).isoformat()
    try:
        with observer_log.open("w", encoding="utf-8") as log:
            observer_proc = subprocess.Popen(
                observer_command, cwd=Path.cwd(), env=env, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        wait_for_log_marker(observer_proc, observer_log, "Observer ready", args.observer_ready_timeout)

        with explorer_log.open("w", encoding="utf-8") as log:
            explorer_proc = subprocess.Popen(
                explorer_command, cwd=Path.cwd(), env=env, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True,
            )

        watchdog_deadline = time.monotonic() + args.watchdog_wall_s
        while observer_proc.poll() is None and time.monotonic() < watchdog_deadline:
            time.sleep(0.2)
        if observer_proc.poll() is None:
            status = "observer_watchdog_timeout"
            observer_code = stop_process(observer_proc)
        else:
            observer_code = observer_proc.returncode
            status = "completed" if observer_code == 0 else "observer_exit_error"
    except KeyboardInterrupt:
        status = "interrupted"
        if observer_proc is not None:
            observer_code = stop_process(observer_proc)
    except (OSError, RuntimeError, TimeoutError) as exc:
        status = f"setup_error: {exc}"
        if observer_proc is not None:
            observer_code = stop_process(observer_proc)
    finally:
        if explorer_proc is not None:
            # First cancel while the explorer can still observe the result; then
            # stop it, and cancel once more to catch any goal raced from a timer.
            navigation_cleanup.append(
                _cancel_navigation_goals(
                    env, result_dir, "before_explorer_shutdown"
                )
            )
        explorer_code = stop_process(explorer_proc)
        if explorer_proc is not None:
            navigation_cleanup.append(
                _cancel_navigation_goals(
                    env, result_dir, "after_explorer_shutdown"
                )
            )

    navigation_cleanup_ok = all(
        item["return_code"] == 0 for item in navigation_cleanup
    )
    if navigation_cleanup and not navigation_cleanup_ok:
        comparison_eligible = False
        if status == "completed":
            status = "navigation_cleanup_error"

    result_path = result_dir / "results.json"
    result_data = (
        json.loads(result_path.read_text(encoding="utf-8"))
        if result_path.exists() else {}
    )
    start_state = result_data.get("start_state_validation", {})
    start_state_ok = (
        start_state.get("observer_ready_gate_passed") is True
        and start_state.get("initial_pose_captured_before_explorer_start") is True
        and start_state.get("first_map_received_before_explorer_start") is True
    )
    comparison_eligible = comparison_eligible and start_state_ok
    if status == "completed" and not start_state_ok:
        status = "invalid_start_state"

    runner_record = {
        "run_id": run_id,
        "series_id": args.series_id,
        "repetition": trial["repetition"],
        "trial_index": index,
        "trial_count": total,
        "algorithm": trial["algorithm"],
        "scene": args.scene,
        "scene_task": args.scene_task,
        "reset_confirmed_by_operator": reset_confirmed,
        "comparison_eligible": comparison_eligible,
        "start_state_validation": start_state,
        "run_class": "trial",
        "ros_domain_id": env.get("ROS_DOMAIN_ID"),
        "started_utc": started_utc,
        "runner_status": status,
        "observer_exit_code": observer_code,
        "explorer_exit_code": explorer_code,
        "navigation_cleanup": navigation_cleanup,
        "navigation_cleanup_ok": navigation_cleanup_ok,
        "observer_command": observer_command,
        "explorer_command": explorer_command,
    }
    _write_json(result_dir / "trial_runner.json", runner_record)
    _attach_runner_manifest(result_dir, runner_record)

    if status == "completed" and (result_dir / "results.json").exists():
        renderer = Path(__file__).with_name("render_results.py")
        rendered = subprocess.run(
            [sys.executable, str(renderer), str(result_dir)],
            capture_output=True, text=True, check=False,
        )
        runner_record["render_exit_code"] = rendered.returncode
        if rendered.returncode != 0:
            runner_record["render_error"] = rendered.stderr[-2000:]
            status = "render_error"
        _write_json(result_dir / "trial_runner.json", runner_record)

    return _read_result_row(
        result_dir, trial, args.scene, status, observer_code, explorer_code,
        comparison_eligible, reset_confirmed,
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--algorithms", nargs="+", choices=sorted(EXPLORER_EXECUTABLES),
                        default=["classical_timeout", "information_gain"])
    parser.add_argument("--repetitions", type=int, default=3)
    parser.add_argument("--order-seed", type=int, help="Seed for randomized, counterbalanced algorithm order")
    parser.add_argument("--scene", default="layout=L-shaped;style=Farmhouse")
    parser.add_argument("--scene-task", default="PnPCounterToCab")
    parser.add_argument("--scene-seed", type=int)
    parser.add_argument("--duration", type=float, default=120.0)
    parser.add_argument("--time-source", choices=("wall", "sim"), default="wall")
    parser.add_argument("--exploration-period", type=float, default=5.0)
    parser.add_argument("--navigation-timeout", type=float, default=60.0)
    parser.add_argument("--information-radius", type=float, default=2.0)
    parser.add_argument("--map-sample-period", type=float, default=1.0)
    parser.add_argument("--occupied-threshold", type=int, default=65)
    parser.add_argument("--odom-frame", default="odom")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--out-dir", type=Path, default=Path("benchmark_results"))
    parser.add_argument("--ground-truth-mask", type=Path)
    parser.add_argument("--target-coverage-percent", type=float)
    parser.add_argument("--ros-domain-id", type=int, default=None,
                        help="Defaults to the current ROS_DOMAIN_ID environment variable")
    parser.add_argument("--observer-ready-timeout", type=float, default=30.0)
    parser.add_argument("--watchdog-wall-s", type=float,
                        help="Maximum wall duration per run; defaults to duration + 180 seconds")
    parser.add_argument("--dry-run", action="store_true", help="Print the balanced trial order without starting ROS nodes")
    args = parser.parse_args()
    if args.repetitions <= 0 or args.duration <= 0:
        parser.error("repetitions and duration must be positive")
    if args.exploration_period <= 0 or args.navigation_timeout <= 0:
        parser.error("exploration-period and navigation-timeout must be positive")
    if not 1 <= args.occupied_threshold <= 100:
        parser.error("occupied-threshold must be in [1,100]")
    if args.target_coverage_percent is not None and not args.ground_truth_mask:
        parser.error("target-coverage-percent requires ground-truth-mask")
    if args.watchdog_wall_s is None:
        args.watchdog_wall_s = args.duration + 180.0
    if args.ros_domain_id is None and os.environ.get("ROS_DOMAIN_ID", "").isdigit():
        args.ros_domain_id = int(os.environ["ROS_DOMAIN_ID"])
    return args


def main() -> int:
    args = parse_args()
    if args.order_seed is None:
        args.order_seed = secrets.randbits(32)
    plan = build_trial_plan(args.algorithms, args.repetitions, args.order_seed)
    if args.dry_run:
        print(f"Algorithm order seed: {args.order_seed}")
        for number, item in enumerate(plan, 1):
            print(f"{number:02d}: repetition={item['repetition']} algorithm={item['algorithm']}")
        return 0
    args.out_dir.mkdir(parents=True, exist_ok=True)
    args.series_id = "series_" + dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid.uuid4().hex[:6]
    _write_json(args.out_dir / f"{args.series_id}.json", {
        "series_id": args.series_id,
        "algorithms": args.algorithms,
        "repetitions": args.repetitions,
        "order_seed": args.order_seed,
        "scene": args.scene,
        "scene_task": args.scene_task,
        "duration_s": args.duration,
        "time_source": args.time_source,
        "exploration_period_s": args.exploration_period,
        "navigation_timeout_s": args.navigation_timeout,
        "information_radius_m": args.information_radius,
        "ros_domain_id": args.ros_domain_id,
        "planned_order": plan,
        "reset_protocol": "press Enter after a full RoboCasa/SLAM/Nav2 reset; type TRIAL to continue without reset, marked comparison-ineligible",
    })
    summary_path = args.out_dir / "trial_summary.csv"
    rows: list[dict[str, Any]] = []
    for index, trial in enumerate(plan, 1):
        try:
            row = run_trial(args, trial, index, len(plan))
        except KeyboardInterrupt:
            print("Trial series stopped.")
            break
        rows.append(row)
        _write_summary(summary_path, rows)
        print(f"{row['run_id']}: {row['runner_status']}; saved summary to {summary_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
