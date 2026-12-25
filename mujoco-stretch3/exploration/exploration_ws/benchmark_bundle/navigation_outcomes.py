from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable


@dataclass
class RunGoalOutcomes:
    """Ignore stale terminal statuses retained from earlier runs."""

    active_goal_ids: set[str] = field(default_factory=set)
    terminal_goal_ids: set[str] = field(default_factory=set)
    counts: dict[str, int] = field(default_factory=lambda: {
        "succeeded": 0, "aborted": 0, "canceled": 0, "unknown": 0,
    })

    def observe(self, statuses: Iterable[object]) -> None:
        for item in statuses:
            code = int(item.status)
            goal_id = bytes(item.goal_info.goal_id.uuid).hex()
            if not goal_id:
                continue

            # ROS action status: accepted=1, executing=2, canceling=3.
            if code in (1, 2, 3):
                self.active_goal_ids.add(goal_id)
                continue

            label = {4: "succeeded", 5: "canceled", 6: "aborted"}.get(code)
            if label is None or goal_id not in self.active_goal_ids:
                continue
            if goal_id in self.terminal_goal_ids:
                continue

            self.terminal_goal_ids.add(goal_id)
            self.active_goal_ids.discard(goal_id)
            self.counts[label] += 1
