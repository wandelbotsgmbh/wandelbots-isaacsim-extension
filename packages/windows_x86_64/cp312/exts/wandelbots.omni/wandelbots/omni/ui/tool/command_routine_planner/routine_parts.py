"""A routine that changes its TCP, collision setup or payload is planned and run as
several command routines, one part after another."""

from __future__ import annotations

from types import SimpleNamespace
from typing import Any, Optional

import wandelbots_api_client.v2.models as wb_v2_models


def starting_where(routine: Any, plan: Any) -> Any:
    """*routine* starting at the last joints of *plan*. The robot stands exactly there
    once that plan ran; the IK solution of the pose may differ slightly."""
    end = list(plan.joint_trajectory.joint_positions[-1])
    return routine.model_copy(update={"start_joint_position": end})


def stitched_trajectory(plans: list[Any]) -> Any:
    """One trajectory through every part. Times and locations go on where the part
    before ended, and a part's first point, which repeats that end, is left out.

    Times, and likewise locations, are kept only when every part has one per point:
    a list shorter than the joints would shift everything drawn from it.
    """
    if len(plans) == 1:
        return plans[0].joint_trajectory
    trajectories = [plan.joint_trajectory for plan in plans]
    joints: list[list[float]] = []
    for trajectory in trajectories:
        joints.extend(
            list(point) for point in trajectory.joint_positions[1 if joints else 0 :]
        )
    return wb_v2_models.JointTrajectory(
        joint_positions=joints,
        times=_chained(trajectories, "times"),
        locations=_chained(trajectories, "locations"),
    )


def _chained(trajectories: list[Any], name: str) -> list[float]:
    """The values *name* of every part in one rising list, or none when a part
    does not have one per point."""
    chained: list[float] = []
    for trajectory in trajectories:
        values = list(getattr(trajectory, name, None) or [])
        if len(values) != len(trajectory.joint_positions):
            return []
        offset = chained[-1] if chained else 0.0
        chained.extend(offset + value for value in values[1 if chained else 0 :])
    return chained


def stitched_commands(plans: list[Any]) -> Any:
    """The planned commands of every part in order. Each pose belongs to one part,
    so the motions line up with the routine's poses as in a single plan."""
    return SimpleNamespace(
        commands=[
            command for plan in plans for command in getattr(plan, "commands", []) or []
        ]
    )


def last_location(plan: Any) -> float:
    """The end of a planned trajectory on the scale a run reports its location."""
    trajectory = getattr(plan, "joint_trajectory", None)
    locations = getattr(trajectory, "locations", None) or []
    return float(locations[-1]) if locations else 0.0


def overall_progress(
    index: int, progress: Optional[float], lengths: list[float]
) -> Optional[float]:
    """How far the whole routine is, 0 to 1, while part *index* is at *progress*;
    *lengths* are the parts' last locations. None before the robot moved at all."""
    total = sum(lengths)
    if total <= 0 or len(lengths) == 1:
        return progress
    if progress is None and index == 0:
        return None
    done = sum(lengths[:index]) + (progress or 0.0) * lengths[index]
    return min(max(done / total, 0.0), 1.0)


def part_label(index: int, count: int) -> str:
    """The prefix of a status line; empty for a routine of one part."""
    return "" if count <= 1 else f"Part {index + 1} of {count}: "
