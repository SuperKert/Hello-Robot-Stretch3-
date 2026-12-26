#!/usr/bin/env python3
"""Cancel active NavigateToPose goals and wait for terminal action status.

This is used by the benchmark runner during shutdown. It deliberately keeps
ROS imports inside ``main`` so the status-selection logic can be unit tested
without a sourced ROS installation.
"""
from __future__ import annotations

import argparse
import json
import time
from typing import Iterable


ACTIVE_STATUSES = frozenset({1, 2, 3})  # accepted, executing, canceling
TERMINAL_STATUSES = frozenset({4, 5, 6})  # succeeded, canceled, aborted


def active_goal_ids(statuses: Iterable[tuple[tuple[int, ...], int]]) -> set[tuple[int, ...]]:
    """Return IDs whose action status is accepted, executing, or canceling."""
    return {goal_id for goal_id, status in statuses if status in ACTIVE_STATUSES}


def goals_are_terminal(
    goal_ids: Iterable[tuple[int, ...]],
    statuses: Iterable[tuple[tuple[int, ...], int]],
) -> bool:
    """Check that every requested goal has a terminal status in the snapshot."""
    by_id = dict(statuses)
    return all(by_id.get(goal_id) in TERMINAL_STATUSES for goal_id in goal_ids)


def _status_pairs(message: object) -> list[tuple[tuple[int, ...], int]]:
    return [
        (tuple(item.goal_info.goal_id.uuid), int(item.status))
        for item in message.status_list
    ]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=8.0)
    args = parser.parse_args()

    try:
        import rclpy
        from action_msgs.msg import GoalStatusArray
        from action_msgs.srv import CancelGoal
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    except ImportError as exc:
        print(json.dumps({"ok": False, "error": f"ROS 2 Python modules unavailable: {exc}"}))
        return 2

    rclpy.init()
    node = rclpy.create_node("benchmark_navigation_cleanup")
    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    snapshots: list[list[tuple[tuple[int, ...], int]]] = []
    node.create_subscription(
        GoalStatusArray,
        "/navigate_to_pose/_action/status",
        lambda msg: snapshots.append(_status_pairs(msg)),
        qos,
    )
    client = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and not client.wait_for_service(timeout_sec=0.25):
            if time.monotonic() >= deadline:
                print(json.dumps({"ok": False, "error": "cancel service unavailable"}))
                return 1

        # Give the transient-local status publisher a moment to deliver its
        # current snapshot before deciding whether cancellation is necessary.
        initial_deadline = min(deadline, time.monotonic() + 1.0)
        while rclpy.ok() and not snapshots and time.monotonic() < initial_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        before = snapshots[-1] if snapshots else []
        targets = active_goal_ids(before)
        if not targets:
            print(json.dumps({"ok": True, "phase": "no_active_goals", "goal_count": 0}))
            return 0

        request = CancelGoal.Request()
        request.goal_info.goal_id.uuid = [0] * 16
        request.goal_info.stamp.sec = 0
        request.goal_info.stamp.nanosec = 0
        future = client.call_async(request)
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not future.done():
            print(json.dumps({"ok": False, "error": "cancel request timed out", "goal_count": len(targets)}))
            return 1

        response = future.result()
        if response is None:
            print(json.dumps({"ok": False, "error": "cancel service returned no response"}))
            return 1
        # The response may identify additional matching goals. Track them too.
        targets.update(tuple(item.goal_id.uuid) for item in response.goals_canceling)
        while rclpy.ok() and time.monotonic() < deadline:
            latest = snapshots[-1] if snapshots else []
            if goals_are_terminal(targets, latest):
                print(json.dumps({
                    "ok": True,
                    "phase": "terminal_status_seen",
                    "goal_count": len(targets),
                    "cancel_return_code": int(response.return_code),
                }))
                return 0
            rclpy.spin_once(node, timeout_sec=0.1)

        latest = snapshots[-1] if snapshots else []
        still_active = sorted("".join(f"{byte:02x}" for byte in goal_id)
                              for goal_id in active_goal_ids(latest) & targets)
        print(json.dumps({
            "ok": False,
            "error": "timed out waiting for terminal goal status",
            "goal_count": len(targets),
            "still_active_goal_ids": still_active,
            "cancel_return_code": int(response.return_code),
        }))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
