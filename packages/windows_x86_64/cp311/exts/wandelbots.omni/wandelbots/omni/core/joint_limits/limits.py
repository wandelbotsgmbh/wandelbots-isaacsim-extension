"""Joint position limits as NOVA plans with them, and where a joint stands in them."""

from __future__ import annotations

import enum
import math
from dataclasses import dataclass
from typing import Optional, Sequence

import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.reachability.envelope_service import auto_joint_limits

__all__ = [
    "NEAR_LIMIT_FRACTION",
    "JointLimit",
    "LimitState",
    "joint_limits_from_description",
]

# A joint within this share of its range from an end counts as near the limit.
NEAR_LIMIT_FRACTION = 0.05
# Tolerance so a joint resting exactly on a limit is not reported as past it.
_EDGE_TOLERANCE_RAD = math.radians(0.01)


class LimitState(enum.Enum):
    WITHIN = "within"
    NEAR = "near"
    OUTSIDE = "outside"
    UNKNOWN = "unknown"


@dataclass(frozen=True)
class JointLimit:
    """Position range of one joint, in radians."""

    name: str
    lower: float
    upper: float

    @property
    def span(self) -> float:
        return self.upper - self.lower

    def fraction(self, position: float) -> float:
        """Where *position* lies in the range: 0 at the lower, 1 at the upper
        limit, outside 0..1 when the joint is past one."""
        if self.span <= 0.0:
            return 0.5
        return (position - self.lower) / self.span

    def state(self, position: Optional[float]) -> LimitState:
        if position is None:
            return LimitState.UNKNOWN
        if (
            position < self.lower - _EDGE_TOLERANCE_RAD
            or position > self.upper + _EDGE_TOLERANCE_RAD
        ):
            return LimitState.OUTSIDE
        distance = min(position - self.lower, self.upper - position)
        if distance <= NEAR_LIMIT_FRACTION * self.span:
            return LimitState.NEAR
        return LimitState.WITHIN


def joint_limits_from_description(
    description: wb_v2_models.MotionGroupDescription,
    joint_names: Sequence[str],
) -> Optional[list[JointLimit]]:
    """The automatic-mode limits, named after the joints of the robot asset.

    Automatic mode is what NOVA plans with. None when the description has no
    limits or their number does not match the joints, because pairing them
    by position would put a limit on the wrong joint.
    """
    ranges = auto_joint_limits(description.operation_limits)
    if not ranges or len(ranges) != len(joint_names):
        return None
    if any(
        limit is None or limit.lower_limit is None or limit.upper_limit is None
        for limit in ranges
    ):
        return None
    return [
        JointLimit(name=name, lower=limit.lower_limit, upper=limit.upper_limit)
        for name, limit in zip(joint_names, ranges)
    ]
