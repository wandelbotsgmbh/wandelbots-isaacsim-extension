"""Viewport preview controller for the command routine planner.

Shows a robot ghost overlay at a given joint configuration using the registered RobotOverlay.
"""

from __future__ import annotations

import asyncio

import carb
from omni.kit.async_engine import run_coroutine

from wandelbots.omni.ui.overlay import ROBOT_OVERLAY_NAME, RobotOverlay
from wandelbots.omni.ui.overlay.overlay_registry import get_overlay_registry

#: What a ghost is on screen for. A caller that only wants to take its own ghost
#: down passes the same value back to `hide`.
REASON_PREVIEW = "preview"
REASON_FAILED_PLAN = "failed_plan"


class CommandRoutinePlannerPreview:
    """Manages the robot ghost overlay for the command routine planner widget."""

    def __init__(self) -> None:
        self._motion_group_prim_path: str | None = None
        self._reason: str = REASON_PREVIEW
        self._show_task: asyncio.Task | None = None

    @property
    def motion_group_prim_path(self) -> str | None:
        return self._motion_group_prim_path

    def show(
        self,
        motion_group_prim_path: str,
        joint_positions: list[float],
        color: list[float] | None = None,
        tool_colliders: dict | None = None,
        filled: bool = True,
        reason: str = REASON_PREVIEW,
    ) -> None:
        # A ghost of another motion group would stay in the viewport, because
        # hide only reaches the latest path.
        shown_path = self._motion_group_prim_path
        if shown_path is not None and shown_path != motion_group_prim_path:
            self._remove_ghost(shown_path)
        self._motion_group_prim_path = motion_group_prim_path
        self._reason = reason
        if self._show_task is not None:
            self._show_task.cancel()
        self._show_task = run_coroutine(
            self._show_async(
                motion_group_prim_path, joint_positions, color, tool_colliders, filled
            )
        )

    async def _show_async(
        self,
        motion_group_prim_path: str,
        joint_positions: list[float],
        color: list[float] | None = None,
        tool_colliders: dict | None = None,
        filled: bool = True,
    ) -> None:
        overlay = get_overlay_registry().get_overlay(ROBOT_OVERLAY_NAME)
        if not isinstance(overlay, RobotOverlay):
            carb.log_warn("RobotOverlay not registered; cannot show preview.")
            return
        # A failure is not caught: the overlay raises only on a bug, and the
        # task's error report is how that gets seen.
        try:
            await overlay.show(
                motion_group_prim_path,
                joint_positions,
                color=color,
                tool_colliders=tool_colliders,
                filled=filled,
            )
        finally:
            # A cancelled show ends after the next one started; clearing that one's
            # task would let a third show run beside it and leave two ghosts.
            if self._show_task is asyncio.current_task():
                self._show_task = None

    def hide(self, only_if: str | None = None) -> None:
        """Take the ghost down. With *only_if*, only the one shown for that reason.

        A caller that put up its own ghost passes its reason back, so it cannot
        remove a ghost someone else has since shown in its place.
        """
        if not self._motion_group_prim_path:
            return
        if only_if is not None and self._reason != only_if:
            return
        # A show still loading would put the ghost up after it was taken down.
        if self._show_task is not None:
            self._show_task.cancel()
            self._show_task = None
        self._remove_ghost(self._motion_group_prim_path)
        self._motion_group_prim_path = None
        self._reason = REASON_PREVIEW

    @staticmethod
    def _remove_ghost(motion_group_prim_path: str) -> None:
        overlay = get_overlay_registry().get_overlay(ROBOT_OVERLAY_NAME)
        if isinstance(overlay, RobotOverlay):
            overlay.hide(motion_group_prim_path)

    def destroy(self) -> None:
        self.hide()
        if self._show_task is not None:
            self._show_task.cancel()
            self._show_task = None
