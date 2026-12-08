"""Per-segment motion settings: the values a pose row carries for the motion
into it, and their serialization to the dicts the planner stores."""

from __future__ import annotations

from dataclasses import dataclass, field

import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    PathOptions,
    migrate_blending_dict,
)

BLENDING_NONE = "none"
BLENDING_AUTO = "auto"
BLENDING_POSITION = "position"


@dataclass
class SegmentSettings:
    """Everything the segment dialog edits for one pose, in stored form.

    tcp_name, collision_setup and payload_name override the routine's for the
    motion into the pose; a segment that changes any of them starts a new part of
    the routine. collision_check False
    plans the segment with its motion type instead of searching it through its
    scene. Blending and limits_override are the serialized client models.
    """

    motion_type: str = "PathCartesianPTP"
    path_options: PathOptions = field(default_factory=PathOptions)
    blending: dict | None = None
    limits_override: dict | None = None
    tcp_name: str | None = None
    collision_setup: str | None = None
    collision_check: bool = True
    payload_name: str | None = None

    def effective_collision_setup(self, default: str | None) -> str | None:
        return (self.collision_setup or default) if self.collision_check else None


def blending_from_dict(
    serialized: dict | None,
) -> wb_v2_models.MotionCommandBlending | None:
    if not serialized:
        return None
    return wb_v2_models.MotionCommandBlending.from_dict(
        migrate_blending_dict(serialized)
    )


def blending_to_dict(
    blending: wb_v2_models.MotionCommandBlending | None,
) -> dict | None:
    if not blending:
        return None
    # The oneOf wrapper hands back the wrapped model itself for a primitive
    # variant; only a dict can be stored.
    serialized = blending.to_dict()
    return serialized if isinstance(serialized, dict) else None


def limits_from_dict(serialized: dict | None) -> wb_v2_models.LimitsOverride | None:
    if not serialized:
        return None
    return wb_v2_models.LimitsOverride.from_dict(serialized)


def limits_to_dict(limits: wb_v2_models.LimitsOverride | None) -> dict | None:
    if not limits:
        return None
    return limits.to_dict()


def blending_type(blending: wb_v2_models.MotionCommandBlending | None) -> str:
    instance = blending.actual_instance if blending else None
    if isinstance(instance, wb_v2_models.BlendingAuto):
        return BLENDING_AUTO
    if isinstance(instance, wb_v2_models.BlendingPosition):
        return BLENDING_POSITION
    return BLENDING_NONE
