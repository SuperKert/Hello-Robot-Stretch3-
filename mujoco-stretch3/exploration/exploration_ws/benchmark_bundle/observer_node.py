#!/usr/bin/env python3
"""ROS 2 observer for one controlled Stretch 3 exploration run.

Start simulation and SLAM first, then this observer, then the selected explorer.
The measurement clock starts on the first /rosout record from the selected
exploration node. The observer stops after the requested wall-clock duration.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import platform
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatusArray
from nav_msgs.msg import OccupancyGrid
from rosgraph_msgs.msg import Clock as ClockMsg
from rcl_interfaces.msg import Log
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import TransformException

from benchmark_bundle.metrics import (
    coverage_fraction,
    duration_summary,
    occupancy_counts,
    path_length,
    simulation_real_time_metrics,
)
from benchmark_bundle.map_validation import compare_map_snapshots
from benchmark_bundle.navigation_outcomes import RunGoalOutcomes

ALGORITHM_NODES = {
    "classical_timeout": "classical_explorer_timeout",
    "information_gain": "information_gain_explorer",
    "information_gain_distance": "information_gain_distance_explorer",
    "bayesian_eigd": "bayesian_explorer",
    "clustered_bayesian": "bayesian_clustered_explorer",
    "classical_unbounded": "classical_explorer",
}
DURATION_RE = re.compile(r"\b([A-Za-z_]+)=([0-9]+(?:\.[0-9]+)?)s\b")


def _quaternion_yaw(q: Any) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class BenchmarkObserver(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("benchmark_observer")
        self.args = args
        self.expected_node = ALGORITHM_NODES[args.algorithm]
        self.started_at_wall: float | None = None
        self.started_at_sim: float | None = None
        self.latest_sim_time: float | None = None
        self.last_sample_elapsed: float | None = None
        self.clock_warning_sent = False
        self.finished = False
        self.latest_map: OccupancyGrid | None = None
        self.initial_map_state: dict[str, Any] | None = None
        self.initial_map_received_wall: float | None = None
        self.initial_map_capture_phase: str | None = None
        self.map_to_measurement_start_s: float | None = None
        self.ready_for_explorer = False
        self.map_series: list[dict[str, Any]] = []
        self.trajectory: list[tuple[float, float, float]] = []
        self.trajectory_map: list[tuple[float, float, float]] = []
        self.initial_pose_map: dict[str, Any] | None = None
        self.cycles: list[dict[str, Any]] = []
        self.timeout_events = 0
        self.time_to_target_s: float | None = None
        self.goal_outcomes = RunGoalOutcomes()
        self.last_map_sample = 0.0
        self.gt_mask = None
        if args.ground_truth_mask:
            with open(args.ground_truth_mask, "r", encoding="utf-8") as f:
                self.gt_mask = json.load(f)
            self._validate_gt_mask(self.gt_mask)

        self.map_sub = self.create_subscription(OccupancyGrid, args.map_topic, self._map_cb, 10)
        self.log_sub = self.create_subscription(Log, "/rosout", self._log_cb, 100)
        clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.clock_sub = self.create_subscription(ClockMsg, args.clock_topic, self._clock_cb, clock_qos)
        self.status_sub = self.create_subscription(GoalStatusArray,
            "/navigate_to_pose/_action/status", self._status_cb, 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(0.2, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f"Observer initialized for {args.algorithm}; waiting for first map and "
            f"a {args.base_frame} pose in the map frame before explorer startup"
        )

    @staticmethod
    def _validate_gt_mask(mask: dict[str, Any]) -> None:
        required = ("width", "height", "resolution", "origin_x", "origin_y", "origin_yaw", "traversable")
        missing = [key for key in required if key not in mask]
        if missing:
            raise ValueError(f"Ground-truth mask missing fields: {missing}")
        if len(mask["traversable"]) != int(mask["width"]) * int(mask["height"]):
            raise ValueError("Ground-truth mask 'traversable' length must equal width * height")

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self.latest_map = msg
        if self.initial_map_state is None:
            self.initial_map_state = self._map_state(msg)
            self.initial_map_received_wall = time.monotonic()
            self.initial_map_capture_phase = (
                "before_explorer_start"
                if self.started_at_wall is None else "after_explorer_start"
            )

    def _map_state(self, msg: OccupancyGrid) -> dict[str, Any]:
        info = msg.info
        counts = occupancy_counts(msg.data, self.args.occupied_threshold)
        payload = bytes((int(value) + 128) % 256 for value in msg.data)
        stamp = msg.header.stamp
        return {
            "frame": msg.header.frame_id,
            "stamp_ros_s": float(stamp.sec) + float(stamp.nanosec) * 1e-9,
            "width": int(info.width),
            "height": int(info.height),
            "resolution_m": float(info.resolution),
            "origin_x_m": float(info.origin.position.x),
            "origin_y_m": float(info.origin.position.y),
            "origin_yaw_rad": _quaternion_yaw(info.origin.orientation),
            **counts,
            "known_area_m2": counts["known_cells"] * float(info.resolution) ** 2,
            "occupancy_sha256": hashlib.sha256(payload).hexdigest(),
        }

    def _log_cb(self, msg: Log) -> None:
        node_name = msg.name.lstrip("/").split("/")[-1]
        if self.started_at_wall is None and node_name == self.expected_node:
            self.started_at_wall = time.monotonic()
            if self.initial_map_received_wall is not None:
                self.map_to_measurement_start_s = max(
                    0.0, self.started_at_wall - self.initial_map_received_wall
                )
            if self.latest_sim_time is not None:
                self.started_at_sim = self.latest_sim_time
            self.get_logger().info("Measurement started on explorer log event")
        if self.started_at_wall is None:
            return
        elapsed = self._elapsed()
        if elapsed is None:
            return
        if node_name == self.expected_node:
            if "Navigation goal exceeded timeout" in msg.msg:
                self.timeout_events += 1
            values = {key: float(value) for key, value in DURATION_RE.findall(msg.msg)}
            if values:
                self.cycles.append({"elapsed_measure_s": elapsed, "logger": node_name,
                                    "message_prefix": msg.msg.split(":", 1)[0], **values})

    def _status_cb(self, msg: GoalStatusArray) -> None:
        if self.started_at_wall is None:
            return
        self.goal_outcomes.observe(msg.status_list)

    def _clock_cb(self, msg: ClockMsg) -> None:
        self.latest_sim_time = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        if self.started_at_wall is not None and self.started_at_sim is None:
            self.started_at_sim = self.latest_sim_time

    def _wall_elapsed(self) -> float | None:
        return None if self.started_at_wall is None else time.monotonic() - self.started_at_wall

    def _elapsed(self) -> float | None:
        if self.started_at_wall is None:
            return None
        if self.args.time_source == "wall":
            return self._wall_elapsed()
        if self.latest_sim_time is None or self.started_at_sim is None:
            return None
        return max(0.0, self.latest_sim_time - self.started_at_sim)

    def _sample_map(self, elapsed: float) -> None:
        msg = self.latest_map
        if msg is None or elapsed - self.last_map_sample < self.args.map_sample_period:
            return
        self.last_map_sample = elapsed
        counts = occupancy_counts(msg.data, self.args.occupied_threshold)
        item: dict[str, Any] = {
            "elapsed_measure_s": round(elapsed, 3),
            "width": int(msg.info.width), "height": int(msg.info.height),
            "resolution_m": float(msg.info.resolution),
            "origin_x_m": float(msg.info.origin.position.x),
            "origin_y_m": float(msg.info.origin.position.y),
            "origin_yaw_rad": _quaternion_yaw(msg.info.origin.orientation),
            **counts,
            "known_area_m2": counts["known_cells"] * float(msg.info.resolution) ** 2,
        }
        if self.gt_mask:
            item.update(self._coverage_for(msg))
            target = self.args.target_coverage_percent
            if target is not None and self.time_to_target_s is None and item["coverage_percent"] >= target:
                self.time_to_target_s = elapsed
        self.map_series.append(item)

    def _coverage_for(self, msg: OccupancyGrid) -> dict[str, float | int]:
        gt = self.gt_mask
        assert gt is not None
        return coverage_fraction(
            occupancy=list(msg.data), width=int(msg.info.width), height=int(msg.info.height),
            resolution=float(msg.info.resolution),
            origin_x=float(msg.info.origin.position.x), origin_y=float(msg.info.origin.position.y),
            origin_yaw=_quaternion_yaw(msg.info.origin.orientation),
            traversable_mask=gt["traversable"], gt_width=int(gt["width"]), gt_height=int(gt["height"]),
            gt_resolution=float(gt["resolution"]), gt_origin_x=float(gt["origin_x"]),
            gt_origin_y=float(gt["origin_y"]), gt_origin_yaw=float(gt["origin_yaw"]),
        )

    def _sample_pose(self, elapsed: float) -> None:
        if self.last_sample_elapsed is not None and elapsed <= self.last_sample_elapsed:
            return
        self.last_sample_elapsed = elapsed
        try:
            transform = self.tf_buffer.lookup_transform(
                self.args.odom_frame, self.args.base_frame, rclpy.time.Time())
        except TransformException:
            return
        tr = transform.transform.translation
        self.trajectory.append((elapsed, float(tr.x), float(tr.y)))

        try:
            map_frame = self.latest_map.header.frame_id if self.latest_map else "map"
            map_transform = self.tf_buffer.lookup_transform(
                map_frame, self.args.base_frame, rclpy.time.Time())
            map_tr = map_transform.transform.translation
            self.trajectory_map.append(
                (elapsed, float(map_tr.x), float(map_tr.y)))
        except TransformException:
            pass

    def _capture_initial_pose(self) -> None:
        """Capture the first available map-frame pose, preferably pre-run."""
        if self.initial_pose_map is not None:
            return
        map_frame = self.latest_map.header.frame_id if self.latest_map else "map"
        try:
            transform = self.tf_buffer.lookup_transform(
                map_frame, self.args.base_frame, rclpy.time.Time())
        except TransformException:
            return
        tr = transform.transform.translation
        stamp = transform.header.stamp
        self.initial_pose_map = {
            "frame": map_frame,
            "x_m": float(tr.x),
            "y_m": float(tr.y),
            "yaw_rad": _quaternion_yaw(transform.transform.rotation),
            "elapsed_measure_s": self._elapsed(),
            "capture_phase": (
                "before_explorer_start"
                if self.started_at_wall is None else "after_explorer_start"
            ),
            "source": "TF map_to_base_frame",
            "tf_stamp_ros_s": float(stamp.sec) + float(stamp.nanosec) * 1e-9,
        }

    def _tick(self) -> None:
        self._capture_initial_pose()
        if (not self.ready_for_explorer and self.started_at_wall is None
                and self.initial_map_state is not None
                and self.initial_pose_map is not None):
            self.ready_for_explorer = True
            self.get_logger().info(
                f"Observer ready for {self.args.algorithm} in {self.args.scene}; "
                "pre-run map and initial map-frame pose captured"
            )
        elapsed = self._elapsed()
        if elapsed is None:
            if (self.args.time_source == "sim" and self.started_at_wall is not None
                    and not self.clock_warning_sent
                    and time.monotonic() - self.started_at_wall >= 5.0):
                self.get_logger().warning(
                    f"No usable simulation clock on {self.args.clock_topic}; "
                    "check /clock or restart with --time-source wall"
                )
                self.clock_warning_sent = True
            return
        self._sample_pose(elapsed)
        self._sample_map(elapsed)
        if elapsed >= self.args.duration:
            self._finish("duration_reached")

    def _finish(self, reason: str) -> None:
        if self.finished:
            return
        self.finished = True
        elapsed = self._elapsed() or 0.0
        wall_elapsed = self._wall_elapsed() or 0.0
        self.timer.cancel()
        self._write_results(elapsed, reason)
        self.get_logger().info(f"Benchmark saved to {self.args.out_dir}; reason={reason}")

    def _write_results(self, elapsed: float, reason: str) -> None:
        wall_elapsed = self._wall_elapsed() or 0.0
        sim_elapsed = (
            max(0.0, self.latest_sim_time - self.started_at_sim)
            if self.latest_sim_time is not None and self.started_at_sim is not None
            else None
        )
        ratio_metrics = simulation_real_time_metrics(sim_elapsed, wall_elapsed)
        sim_ratio = ratio_metrics["sim_to_real_time_ratio"]
        sim_ratio_status = ratio_metrics["sim_to_real_time_ratio_status"]
        out = Path(self.args.out_dir) / self.args.run_id
        out.mkdir(parents=True, exist_ok=True)
        pose_points = [(x, y) for _, x, y in self.trajectory]
        path_m = path_length(pose_points) if self.trajectory else None
        metrics: dict[str, Any] = {
            "run_id": self.args.run_id,
            "algorithm": self.args.algorithm,
            "explorer_node": self.expected_node,
            "scene": self.args.scene,
            "duration_budget_s": self.args.duration,
            "time_source": self.args.time_source,
            "measured_time_s": elapsed,
            "measured_wall_s": wall_elapsed,
            "sim_time_elapsed_s": sim_elapsed,
            "sim_to_real_time_ratio": sim_ratio,
            "sim_to_real_time_ratio_status": sim_ratio_status,
            "sim_to_real_time_ratio_source": self.args.clock_topic,
            "finish_reason": reason,
            "odom_frame": self.args.odom_frame,
            "base_frame": self.args.base_frame,
            "path_length_m": path_m,
            "target_coverage_percent": self.args.target_coverage_percent,
            "time_to_target_s": self.time_to_target_s,
            "target_reached": self.time_to_target_s is not None,
            "trajectory_samples": len(self.trajectory),
            "trajectory_map_samples": len(self.trajectory_map),
            "map_frame": self.latest_map.header.frame_id if self.latest_map else None,
            "navigation_goal_outcomes": dict(self.goal_outcomes.counts),
            "navigation_timeout_log_events": self.timeout_events,
            "exploration_cycle_durations": {},
            "map_samples": self.map_series,
            "start_state_validation": self._start_state_validation(),
            "occupied_cell_threshold": self.args.occupied_threshold,
            "notes": [
                "Mission duration and path/map sample timestamps use the selected time source; algorithm-cycle values parsed from logs are measured by the explorer with a wall clock.",
                "Navigation outcomes include only goal IDs observed active during this measurement; terminal status entries retained from earlier runs are ignored. Timeout log events are reported separately.",
                "Known mapped area is not ground-truth coverage. A coverage percentage is only produced when a fixed traversable ground-truth mask is supplied.",
            ],
        }
        for key in ("map_conversion", "detection", "selection", "total", "time", "dispatch_time"):
            values = [row[key] for row in self.cycles if key in row]
            if values:
                metrics["exploration_cycle_durations"][key] = duration_summary(values)
        if self.latest_map is not None:
            msg = self.latest_map
            counts = occupancy_counts(msg.data, self.args.occupied_threshold)
            metrics["final_map"] = {
                "width": int(msg.info.width), "height": int(msg.info.height),
                "resolution_m": float(msg.info.resolution),
                "origin_x_m": float(msg.info.origin.position.x),
                "origin_y_m": float(msg.info.origin.position.y),
                "origin_yaw_rad": _quaternion_yaw(msg.info.origin.orientation),
                **counts,
                "known_area_m2": counts["known_cells"] * float(msg.info.resolution) ** 2,
            }
            if self.gt_mask:
                metrics["final_map"].update(self._coverage_for(msg))
            initial = self.initial_map_state
            final_state = self._map_state(msg)
            metrics["map_evolution"] = {
                "initial_map": initial,
                "final_map": final_state,
                **compare_map_snapshots(initial, final_state),
                "freshness_note": (
                    "The observer recorded the first map before explorer startup and compared it with the final map. "
                    "This documents map evolution but cannot prove that SLAM was reset; verify the reset protocol and initial map state."
                ),
            }
            self._atomic_json(out / "final_map.json", {
                **metrics["final_map"], "occupancy": [int(v) for v in msg.data]
            })
        algorithm_parameters = self._parse_parameters(self.args.parameters_json)
        scene_settings: dict[str, str] = {}
        for item in self.args.scene.split(";"):
            if "=" in item:
                key, value = item.split("=", 1)
                scene_settings[key.strip()] = value.strip()

        git_info: dict[str, Any] = {
            "commit": None,
            "dirty": None,
            "changed_files": [],
        }
        try:
            git_root = subprocess.run(
                ["git", "-C", str(Path(__file__).resolve().parent),
                 "rev-parse", "--show-toplevel"],
                check=True, capture_output=True, text=True, timeout=3.0,
            ).stdout.strip()
            detected_commit = subprocess.run(
                ["git", "-C", git_root, "rev-parse", "HEAD"],
                check=True, capture_output=True, text=True, timeout=3.0,
            ).stdout.strip()
            status_lines = subprocess.run(
                ["git", "-C", git_root, "status", "--porcelain",
                 "--untracked-files=normal"],
                check=True, capture_output=True, text=True, timeout=3.0,
            ).stdout.splitlines()
            git_info = {
                "commit": (self.args.git_commit
                           if self.args.git_commit != "unknown"
                           else detected_commit),
                "dirty": bool(status_lines),
                "changed_files": [line[3:] for line in status_lines],
            }
        except (OSError, subprocess.SubprocessError):
            git_info["commit"] = (
                self.args.git_commit
                if self.args.git_commit != "unknown" else None
            )

        domain_id: int | str | None = os.environ.get("ROS_DOMAIN_ID")
        if isinstance(domain_id, str) and domain_id.isdigit():
            domain_id = int(domain_id)
        try:
            from rclpy.utilities import get_rmw_implementation_identifier
            rmw_implementation = get_rmw_implementation_identifier()
            rmw_source = "rclpy_runtime"
        except (ImportError, AttributeError, RuntimeError):
            rmw_implementation = os.environ.get("RMW_IMPLEMENTATION")
            rmw_source = "environment" if rmw_implementation else None

        manifest = {
            "schema_version": "1.0",
            "run_id": self.args.run_id,
            "algorithm": self.args.algorithm,
            "algorithm_parameters": algorithm_parameters,
            "scene": {
                "label": self.args.scene,
                **scene_settings,
                "task": self.args.scene_task,
                "seed": self.args.scene_seed,
                "seed_note": (
                    "Null means no seed was supplied to the observer; "
                    "the current Stretch launch does not expose a seed argument."
                    if self.args.scene_seed is None else None
                ),
            },
            "initial_pose_map": self.initial_pose_map,
            "measurement": {
                "duration_budget_s": self.args.duration,
                "time_source": self.args.time_source,
                "measured_wall_s": wall_elapsed,
                "sim_time_elapsed_s": sim_elapsed,
                "sim_to_real_time_ratio": sim_ratio,
                "sim_to_real_time_ratio_status": sim_ratio_status,
                "sim_to_real_time_ratio_source": self.args.clock_topic,
                "map_topic": self.args.map_topic,
                "clock_topic": self.args.clock_topic,
                "map_sample_period_s": self.args.map_sample_period,
                "odom_frame": self.args.odom_frame,
                "base_frame": self.args.base_frame,
                "occupied_threshold": self.args.occupied_threshold,
                "target_coverage_percent": self.args.target_coverage_percent,
                "ros_domain_id": domain_id,
            },
            "software": {
                "ros_distro": os.environ.get("ROS_DISTRO"),
                "rmw_implementation": rmw_implementation,
                "rmw_source": rmw_source,
                "python_version": sys.version.split()[0],
                "platform": platform.platform(),
                "git": git_info,
                "observer_version": "0.3.0",
            },
        }
        metadata = {
            "git_commit": git_info["commit"],
            "git_dirty": git_info["dirty"],
            "git_changed_files": git_info["changed_files"],
            "parameters": algorithm_parameters,
            "ground_truth_mask": os.path.abspath(self.args.ground_truth_mask) if self.args.ground_truth_mask else None,
            "observer_version": "0.3.0",
        }
        metrics["manifest"] = manifest
        metrics["metadata"] = metadata
        self._atomic_json(out / "results.json", metrics)
        self._write_csv(out / "map_timeseries.csv", self.map_series)
        self._write_csv(out / "algorithm_cycles.csv", self.cycles)
        map_by_time = {t: (x, y) for t, x, y in self.trajectory_map}
        self._write_csv(out / "trajectory.csv", [
            {
                "elapsed_measure_s": t,
                "x_m": x,
                "y_m": y,
                "map_x_m": map_by_time.get(t, (None, None))[0],
                "map_y_m": map_by_time.get(t, (None, None))[1],
            }
            for t, x, y in self.trajectory
        ])

    def _start_state_validation(self) -> dict[str, Any]:
        pose = self.initial_pose_map
        return {
            "pre_run_map_captured": self.initial_map_state is not None,
            "initial_pose_captured": pose is not None,
            "initial_pose_captured_before_explorer_start": bool(
                pose and pose.get("capture_phase") == "before_explorer_start"
            ),
            "observer_ready_gate_passed": self.ready_for_explorer,
            "first_map_state": self.initial_map_state,
            "first_map_capture_phase": self.initial_map_capture_phase,
            "first_map_received_before_explorer_start": (
                self.initial_map_capture_phase == "before_explorer_start"
            ),
            "first_map_to_measurement_start_s": self.map_to_measurement_start_s,
        }

    @staticmethod
    def _parse_parameters(raw: str) -> dict[str, Any]:
        try:
            value = json.loads(raw)
            if not isinstance(value, dict):
                raise ValueError("parameters must be a JSON object")
            return value
        except json.JSONDecodeError as exc:
            raise ValueError(f"Invalid --parameters-json: {exc}") from exc

    @staticmethod
    def _atomic_json(path: Path, data: Any) -> None:
        tmp = path.with_suffix(path.suffix + ".tmp")
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
        os.replace(tmp, path)

    @staticmethod
    def _write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
        if not rows:
            path.write_text("\n", encoding="utf-8")
            return
        fields = list(dict.fromkeys(key for row in rows for key in row))
        with open(path, "w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            writer.writerows(rows)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--algorithm", required=True, choices=sorted(ALGORITHM_NODES))
    parser.add_argument("--scene", required=True, help="RoboCasa layout/style identifier")
    parser.add_argument("--scene-task", default="PnPCounterToCab", help="RoboCasa task name")
    parser.add_argument("--scene-seed", type=int, help="Seed, only if explicitly set by the simulator launch")
    parser.add_argument("--run-id", required=True, help="Unique ID, e.g. kitchenA_ig_r01")
    parser.add_argument("--duration", type=float, default=600.0, help="Measurement budget in wall seconds")
    parser.add_argument("--map-topic", default="/map")
    parser.add_argument("--clock-topic", default="/clock")
    parser.add_argument("--time-source", choices=("sim", "wall"), default="sim", help="Use ROS simulation time for the fixed budget (preferred), or wall time")
    parser.add_argument("--occupied-threshold", type=int, default=65)
    parser.add_argument("--odom-frame", default="odom")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--map-sample-period", type=float, default=1.0)
    parser.add_argument("--out-dir", default="benchmark_results")
    parser.add_argument("--ground-truth-mask", help="Optional fixed-grid JSON traversability mask")
    parser.add_argument("--target-coverage-percent", type=float, help="Predeclared coverage threshold for time-to-target; requires a ground-truth mask")
    parser.add_argument("--git-commit", default="unknown")
    parser.add_argument("--parameters-json", default="{}", help="Exact algorithm parameters as JSON object")
    args = parser.parse_args()
    if args.duration <= 0 or args.map_sample_period <= 0 or not 1 <= args.occupied_threshold <= 100:
        parser.error("duration and map-sample-period must be positive; occupied-threshold must be in [1,100]")
    if args.target_coverage_percent is not None:
        if not 0 < args.target_coverage_percent <= 100 or not args.ground_truth_mask:
            parser.error("target-coverage-percent must be in (0,100] and requires --ground-truth-mask")
    return args


def main() -> None:
    args = parse_args()
    rclpy.init(args=None)
    node = BenchmarkObserver(args)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not node.finished:
            executor.spin_once(timeout_sec=0.2)
    except KeyboardInterrupt:
        if not node.finished:
            node._finish("interrupted")
    finally:
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
