"""Name column cell for the pose TreeView: icon, name and cycle time."""

from __future__ import annotations

import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    POSE_ICON,
)
from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    CYCLE_TIME_WIDTH,
    POSE_NAME_STYLE,
    POSE_COLUMN_GAP,
    POSE_ICON_SIZE,
    POSE_ROW_HEIGHT,
    ROW_ICON_GAP,
)
from wandelbots.omni.ui.wb_theme import (
    build_tooltip,
)
from wandelbots.omni.ui.utils import get_icon
from wandelbots.omni.ui.tool.command_routine_planner.widgets.chip import time_chip


def _build_cycle_time(cycle_time_s: float | None) -> None:
    """The planned duration of the motion into the pose, on a chip behind a timer.
    The start pose has no motion into it and shows a dash."""
    with ui.HStack(width=CYCLE_TIME_WIDTH, spacing=0):
        if cycle_time_s is None:
            ui.Label("--", alignment=ui.Alignment.LEFT_CENTER, style=POSE_NAME_STYLE)
            return
        time_chip(
            f"{cycle_time_s:.2f} sec",
            f"Planned cycle time of the motion into this pose: {cycle_time_s:.3f} s",
        )
        ui.Spacer()


def build_name_cell(
    name: str,
    is_ghost_object: bool,
    cycle_time_s: float | None = None,
    reachable: bool | None = None,
) -> None:
    with ui.HStack(height=POSE_ROW_HEIGHT, spacing=0):
        ui.Spacer(width=ROW_ICON_GAP)
        with ui.VStack(width=POSE_ICON_SIZE):
            ui.Spacer()
            ui.Image(
                get_icon("ghost.svg" if is_ghost_object else POSE_ICON),
                width=POSE_ICON_SIZE,
                height=POSE_ICON_SIZE,
                style={"color": NOVAColor.ACTION_ACTIVE.color},
            )
            ui.Spacer()
        ui.Spacer(width=ROW_ICON_GAP)
        ui.Label(
            name,
            alignment=ui.Alignment.LEFT_CENTER,
            elided_text=True,
            tooltip_fn=lambda n=name: build_tooltip(n),
            tooltip_offset_y=18,
            width=ui.Fraction(1),
            style=POSE_NAME_STYLE,
        )
        ui.Spacer(width=POSE_COLUMN_GAP)
        _build_cycle_time(cycle_time_s)
