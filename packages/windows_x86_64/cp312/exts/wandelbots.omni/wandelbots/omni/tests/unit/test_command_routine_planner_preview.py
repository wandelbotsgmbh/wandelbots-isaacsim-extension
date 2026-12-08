"""The planner's robot ghost: one at a time, whatever order the shows come in."""

from __future__ import annotations

from unittest.mock import MagicMock, patch

import omni.kit.app
import omni.kit.test

import wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_preview as preview_module
from wandelbots.omni.ui.overlay import RobotOverlay
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_preview import (
    REASON_FAILED_PLAN,
    REASON_PREVIEW,
    CommandRoutinePlannerPreview,
)

_ROBOT = "/World/robot"


async def _settle(updates: int) -> None:
    for _ in range(updates):
        await omni.kit.app.get_app().next_update_async()


class _SlowOverlay:
    """Takes a few updates to show a ghost, like a robot loading its meshes."""

    def __init__(self) -> None:
        self.loading = 0
        self.most_loading_at_once = 0
        self.shown: list[list[float]] = []

    async def show(self, _path, joint_positions, **_kwargs) -> None:
        self.loading += 1
        self.most_loading_at_once = max(self.most_loading_at_once, self.loading)
        try:
            await _settle(4)
            self.shown.append(joint_positions)
        finally:
            self.loading -= 1


class TestCommandRoutinePlannerPreview(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.overlay = _SlowOverlay()
        mock_overlay = MagicMock(spec=RobotOverlay)
        mock_overlay.show.side_effect = self.overlay.show
        self.mock_overlay = mock_overlay
        registry = MagicMock()
        registry.get_overlay.return_value = mock_overlay
        self.patch = patch.object(
            preview_module, "get_overlay_registry", lambda: registry
        )
        self.patch.start()
        self.preview = CommandRoutinePlannerPreview()

    async def tearDown(self):
        self.preview.destroy()
        self.patch.stop()

    async def test_shows_in_quick_succession_load_one_ghost_at_a_time(self):
        # A selected pose, then the slider moving on while the ghost still loads.
        self.preview.show(_ROBOT, [0.0])
        await _settle(1)
        self.preview.show(_ROBOT, [1.0])
        await _settle(1)
        self.preview.show(_ROBOT, [2.0])
        await _settle(10)

        self.assertEqual(1, self.overlay.most_loading_at_once)
        self.assertEqual([[2.0]], self.overlay.shown)

    async def test_a_hide_while_the_ghost_loads_keeps_it_down(self):
        self.preview.show(_ROBOT, [0.0])
        await _settle(1)

        self.preview.hide()
        await _settle(10)

        self.assertEqual([], self.overlay.shown)
        self.mock_overlay.hide.assert_called_once_with(_ROBOT)

    async def test_hide_only_if_another_reason_leaves_the_ghost_shown(self):
        self.preview.show(_ROBOT, [0.0], reason=REASON_FAILED_PLAN)
        await _settle(10)

        self.preview.hide(only_if=REASON_PREVIEW)

        self.mock_overlay.hide.assert_not_called()
        self.assertEqual(_ROBOT, self.preview.motion_group_prim_path)

    async def test_hide_only_if_the_same_reason_hides_the_ghost(self):
        self.preview.show(_ROBOT, [0.0], reason=REASON_FAILED_PLAN)
        await _settle(10)

        self.preview.hide(only_if=REASON_FAILED_PLAN)

        self.mock_overlay.hide.assert_called_once_with(_ROBOT)
        self.assertIsNone(self.preview.motion_group_prim_path)

    async def test_a_show_for_another_motion_group_takes_the_first_ghost_down(self):
        self.preview.show(_ROBOT, [0.0])
        await _settle(10)

        self.preview.show("/World/other_robot", [0.0])
        await _settle(10)

        self.mock_overlay.hide.assert_called_once_with(_ROBOT)
        self.assertEqual("/World/other_robot", self.preview.motion_group_prim_path)

    async def test_a_missing_robot_overlay_shows_nothing_and_does_not_raise(self):
        registry = MagicMock()
        registry.get_overlay.return_value = None
        with patch.object(preview_module, "get_overlay_registry", lambda: registry):
            self.preview.show(_ROBOT, [0.0])
            await _settle(10)

        self.assertEqual([], self.overlay.shown)
