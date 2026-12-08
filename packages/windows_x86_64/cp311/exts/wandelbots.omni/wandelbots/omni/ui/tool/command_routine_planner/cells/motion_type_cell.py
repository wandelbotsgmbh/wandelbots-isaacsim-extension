"""Motion type column cell for the pose TreeView."""

from __future__ import annotations

from typing import Callable

import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.cells.index_combo import (
    build_index_combo,
)
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    CONTROL_HEIGHT,
    MOTION_TYPE_WIDTH,
    POSE_COLUMN_GAP,
    POSE_ROW_HEIGHT,
    TABLE_LABEL_STYLE,
)

# NOVA path variants (MotionCommand.path discriminators) in combo order.
# The path types NOVA's command routines service plans; a spline and the
# direction-constrained types answer 501 there.
MOTION_TYPES = [
    "PathCartesianPTP",
    "PathLine",
    "PathJointPTP",
    "PathCircle",
]
MOTION_TYPE_LABELS = [
    "Cartesian PTP",
    "Linear",
    "Joint PTP",
    "Circle",
]
# Variants that need more than the target pose; picking one opens the segment
# settings so the missing input is asked for right away.
MOTION_TYPES_WITH_OPTIONS = {"PathCircle"}
JOINT_TARGET_MOTION_TYPES = {"PathJointPTP"}


def motion_type_choices(motion_type: str) -> tuple[list[str], list[str], int]:
    """The types to pick from, their labels, and the index of *motion_type*.

    A type that is no longer offered, from an older routine file, leads the list
    marked as not supported, so the row does not pretend to be another type.
    """
    if motion_type in MOTION_TYPES:
        return (
            list(MOTION_TYPES),
            list(MOTION_TYPE_LABELS),
            MOTION_TYPES.index(motion_type),
        )
    return (
        [motion_type, *MOTION_TYPES],
        [f"{motion_type} (not supported)", *MOTION_TYPE_LABELS],
        0,
    )


def is_joint_config_editable(
    item_index: int, motion_type: str, collision_free: bool
) -> bool:
    """Whether the joint-config cell is a user choice (dropdown) vs derived (label).

    The configuration is a real planner input only for the START pose (it seeds the
    plan), for collision-free planning (passed as a preference), and for joint
    targets (the move target). For Cartesian targets the planner derives the joints
    from the TCP pose, so the cell is shown as a read-only label.
    """
    if item_index == 0:
        return True
    if collision_free:
        return True
    return motion_type in JOINT_TARGET_MOTION_TYPES


def _pick(on_changed: Callable[[int], None], offered: list[str], index: int) -> None:
    if 0 <= index < len(offered) and offered[index] in MOTION_TYPES:
        on_changed(MOTION_TYPES.index(offered[index]))


def build_motion_type_cell(
    motion_type: str,
    item_index: int,
    collision_free: bool,
    on_changed: Callable[[int], None] | None,
    widgets_out: list,
    subs_out: list,
) -> None:
    with ui.HStack(height=POSE_ROW_HEIGHT, spacing=0):
        ui.Spacer(width=POSE_COLUMN_GAP)
        with ui.VStack(width=MOTION_TYPE_WIDTH):
            ui.Spacer()
            if item_index == 0:
                ui.Label(
                    "START",
                    height=CONTROL_HEIGHT,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style=TABLE_LABEL_STYLE,
                )
            elif collision_free:
                ui.Label(
                    "Collision Free",
                    height=CONTROL_HEIGHT,
                    alignment=ui.Alignment.LEFT_CENTER,
                    style=TABLE_LABEL_STYLE,
                )
            else:
                types, labels, current_idx = motion_type_choices(motion_type)
                # The handler takes an index into MOTION_TYPES; an unsupported
                # type leading the list is no choice of its own.
                on_index = (
                    None
                    if on_changed is None
                    else lambda index: _pick(on_changed, types, index)
                )
                build_index_combo(current_idx, labels, on_index, widgets_out, subs_out)
            ui.Spacer()
