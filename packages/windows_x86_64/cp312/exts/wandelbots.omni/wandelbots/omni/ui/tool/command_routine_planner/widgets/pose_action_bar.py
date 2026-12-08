"""Action bar under the command list: add a command, edit the selected pose's
segment, bake its planned collision-free path into poses and move the robot to
the selected pose."""

from __future__ import annotations

from typing import Callable

import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    CONTROL_HEIGHT,
    PRIMARY_BUTTON_STYLE,
    ROW_GAP,
    SECONDARY_BUTTON_STYLE,
    TABLE_PADDING,
)
from wandelbots.omni.ui.wb_theme import build_tooltip


_BAKE_TOOLTIP = (
    "Keep the collision-free path just planned into the selected pose: each via "
    "point becomes a pose with a Joint PTP motion that you can move to fine tune "
    "it, and the selected pose is reached by Joint PTP. To go back, delete the "
    "via rows and tick Collision Free again in the segment settings."
)


class PoseActionBar:
    """Edit and Move to act on the selected pose, which keeps the list rows free
    of buttons. Both start disabled; the owner enables them per selection."""

    def __init__(
        self,
        on_add: Callable[[], None],
        on_edit: Callable[[], None],
        on_move_to: Callable[[], None],
        on_bake: Callable[[], None] | None = None,
    ) -> None:
        self._on_add = on_add
        self._on_edit = on_edit
        self._on_move_to = on_move_to
        self._on_bake = on_bake
        self._bake_button: ui.Button | None = None
        self._edit_button: ui.Button | None = None
        self._move_to_button: ui.Button | None = None

    def build(self, build_leading_fn: Callable[[], None] | None = None) -> None:
        """*build_leading_fn* builds what sits on the left of the bar."""
        with ui.HStack(height=CONTROL_HEIGHT, spacing=0):
            ui.Spacer(width=TABLE_PADDING)
            if build_leading_fn is not None:
                build_leading_fn()
            ui.Spacer()
            with ui.HStack(width=0, spacing=ROW_GAP):
                self._build_buttons()
            ui.Spacer(width=TABLE_PADDING)

    def _build_buttons(self) -> None:
        ui.Button(
            "Add Command",
            width=0,
            height=CONTROL_HEIGHT,
            tooltip_fn=lambda: build_tooltip(
                "Add a motion to picked poses, or insert an I/O write, a wait "
                "or a marker after the selected row."
            ),
            clicked_fn=self._on_add,
            style=PRIMARY_BUTTON_STYLE,
        )
        self._edit_button = ui.Button(
            "Edit",
            width=0,
            height=CONTROL_HEIGHT,
            enabled=False,
            tooltip_fn=lambda: build_tooltip(
                "Segment settings of the motion into the selected pose: path, "
                "blending, limits, TCP, collision setup and payload."
            ),
            clicked_fn=self._on_edit,
            style=SECONDARY_BUTTON_STYLE,
        )
        if self._on_bake is not None:
            self._bake_button = ui.Button(
                "Bake Path",
                width=0,
                height=CONTROL_HEIGHT,
                enabled=False,
                tooltip_fn=lambda: build_tooltip(_BAKE_TOOLTIP),
                clicked_fn=self._on_bake,
                style=SECONDARY_BUTTON_STYLE,
            )
        self._move_to_button = ui.Button(
            "Move to",
            width=0,
            height=CONTROL_HEIGHT,
            enabled=False,
            tooltip_fn=lambda: build_tooltip(
                "Move the virtual robot to the selected pose's joint position."
            ),
            clicked_fn=self._on_move_to,
            style=SECONDARY_BUTTON_STYLE,
        )

    def update(self, can_edit: bool, can_move_to: bool, can_bake: bool = False) -> None:
        if self._edit_button is not None:
            self._edit_button.enabled = can_edit
        if self._bake_button is not None:
            self._bake_button.enabled = can_bake
        if self._move_to_button is not None:
            self._move_to_button.enabled = can_move_to

    @property
    def edit_enabled(self) -> bool:
        return self._edit_button is not None and self._edit_button.enabled

    @property
    def bake_enabled(self) -> bool:
        return self._bake_button is not None and self._bake_button.enabled

    @property
    def move_to_enabled(self) -> bool:
        return self._move_to_button is not None and self._move_to_button.enabled
