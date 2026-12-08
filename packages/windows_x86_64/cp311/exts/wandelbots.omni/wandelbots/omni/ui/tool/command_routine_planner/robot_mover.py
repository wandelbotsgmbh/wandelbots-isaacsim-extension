"""Move To: place the virtual robot at a pose's joints, without a trajectory."""

from __future__ import annotations

import asyncio
from typing import Callable

import carb
import omni.kit.notification_manager as nm
from omni.kit.async_engine import run_coroutine

from wandelbots.omni.ui.tool.command_routine_planner.routine_runner import (
    ROBOT_ERRORS,
    any_routine_running,
    play_timeline,
)
from wandelbots.omni.ui.tool.command_routine_planner.service import (
    get_command_routine_planner_service,
)
from wandelbots.omni.utils.api import ApiConfiguration


class RobotMover:
    """Places the virtual robot of the selected motion group at joint positions."""

    def __init__(
        self,
        get_api_configuration: Callable[[], ApiConfiguration | None],
        get_stream_parameters: Callable[[], tuple[str, str, str] | None],
    ) -> None:
        self._get_api_configuration = get_api_configuration
        self._get_stream_parameters = get_stream_parameters
        self._task: asyncio.Future | None = None

    def go_to(self, joint_position: list[float]) -> None:
        """Place the robot at *joint_position*; a placement still on its way is
        replaced."""
        if not joint_position:
            return
        if self._task is not None:
            self._task.cancel()
        self._task = run_coroutine(self._place(list(joint_position)))

    def destroy(self) -> None:
        if self._task is not None:
            self._task.cancel()
            self._task = None

    async def _place(self, joint_position: list[float]) -> None:
        api_config = self._get_api_configuration()
        params = self._get_stream_parameters()
        if not api_config or not params:
            carb.log_warn("Cannot go to pose: missing API config or motion group.")
            return
        cell, controller, motion_group = params
        # A placement would switch the controller's mode and move the robot under
        # the run NOVA executes.
        if any_routine_running((api_config.host, cell, controller)):
            nm.post_notification(
                "A routine is running on this robot; stop it before moving.",
                duration=5.0,
                status=nm.NotificationStatus.WARNING,
            )
            return
        play_timeline()
        try:
            await get_command_routine_planner_service().set_virtual_joint_position(
                api_configuration=api_config,
                cell=cell,
                controller=controller,
                motion_group=motion_group,
                joint_position=joint_position,
            )
        # A real controller is refused with a RuntimeError before anything is
        # switched.
        except ROBOT_ERRORS as exc:
            carb.log_warn(f"Go to pose failed: {exc}")
            nm.post_notification(
                f"Moving to the pose failed: {exc}",
                duration=5.0,
                status=nm.NotificationStatus.WARNING,
            )
