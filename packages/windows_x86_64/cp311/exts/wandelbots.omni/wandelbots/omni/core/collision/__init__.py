"""Collision setup export: sweep the stage, then store it on NOVA.

The parts live in their own modules, but callers import them from here, so
which module holds what stays an internal detail.
"""

from wandelbots.omni.core.collision.collision_export_service import (
    CollisionExportService,
    get_collision_export_service,
)
from wandelbots.omni.core.collision.link_extras import (
    UnsupportedLinkAttachmentError,
    collect_link_extras,
    is_stage_authored_equipment,
    raise_for_unreachable_link_attachments,
)
from wandelbots.omni.core.collision.prim_colliders import prim_colliders
from wandelbots.omni.core.collision.sweep_parameters import (
    BoxSweepParameters,
    SphereSweepParameters,
    SweepParameters,
    TreeSweepParameters,
)
from wandelbots.omni.core.collision.utils import (
    merge_link_chain_extras,
    to_nova_collider,
    validate_setup_matches_motion_group,
)

__all__ = [
    "BoxSweepParameters",
    "CollisionExportService",
    "SphereSweepParameters",
    "SweepParameters",
    "TreeSweepParameters",
    "UnsupportedLinkAttachmentError",
    "collect_link_extras",
    "get_collision_export_service",
    "is_stage_authored_equipment",
    "merge_link_chain_extras",
    "prim_colliders",
    "raise_for_unreachable_link_attachments",
    "to_nova_collider",
    "validate_setup_matches_motion_group",
]
