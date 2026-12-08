"""The planner controller reacts to setting changes and places new rows."""

from unittest.mock import AsyncMock, MagicMock

import omni.kit.app
import omni.kit.test

from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_controller import (
    CommandRoutinePlannerController,
)
from wandelbots.omni.ui.tool.command_routine_planner.events import (
    CommandRoutinePlannerEvents,
)


class TestCommandRoutinePlannerController(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.events = CommandRoutinePlannerEvents()
        self.planner = MagicMock()
        self.planner.visualize_trajectory = AsyncMock()
        self.planner.planned_joint_trajectory = [[0.0] * 6]
        self.pose_model = MagicMock()
        self.pose_delegate = MagicMock()
        self.rendering_settings = MagicMock()
        self.preview = MagicMock()
        self.controller = CommandRoutinePlannerController(
            events=self.events,
            pose_model=self.pose_model,
            pose_delegate=self.pose_delegate,
            motion_group_setup=MagicMock(),
            settings=MagicMock(),
            rendering_settings=self.rendering_settings,
            controls=MagicMock(),
            execution_time=MagicMock(),
            progress=MagicMock(),
            preview=self.preview,
            planner=self.planner,
            ik_manager=MagicMock(),
            mover=MagicMock(),
            pose_list=MagicMock(),
            on_selection_changed=MagicMock(),
            rebuild_fn=MagicMock(),
            update_poses_title_fn=MagicMock(),
            get_planning_pose=MagicMock(),
        )

    async def tearDown(self):
        self.controller.destroy()

    async def _settle(self):
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

    async def test_a_new_row_goes_after_the_selected_one(self):
        self.pose_delegate.selected_item = object()
        self.pose_model.get_item_index.return_value = 2

        self.assertEqual(3, self.controller.insert_index())

    async def test_a_new_row_is_appended_without_a_selection(self):
        self.pose_delegate.selected_item = None

        self.assertIsNone(self.controller.insert_index())

    async def test_a_new_trajectory_color_recolors_the_plan_and_keeps_it(self):
        self.events.setting_changed.emit("trajectory_color", (1.0, 0.0, 0.0))

        self.planner.update_trajectory_color.assert_called_once_with(
            self.rendering_settings.trajectory_color
        )
        self.planner.invalidate.assert_not_called()

    async def test_a_new_mounting_moves_the_curve_without_a_new_plan(self):
        self.planner.move_trajectory_to_placement.return_value = True

        self.events.setting_changed.emit("mounting", None)
        await self._settle()

        self.planner.move_trajectory_to_placement.assert_called_once()
        self.planner.visualize_trajectory.assert_not_awaited()
        self.planner.invalidate.assert_not_called()

    async def test_a_curve_that_cannot_move_is_drawn_again(self):
        self.planner.move_trajectory_to_placement.return_value = False

        self.events.setting_changed.emit("mounting", None)
        await self._settle()

        self.planner.visualize_trajectory.assert_awaited_once()
        self.planner.invalidate.assert_not_called()

    async def test_a_new_reference_frame_draws_the_curve_again(self):
        self.events.setting_changed.emit("reference_frame", "/World/Table")
        await self._settle()

        self.planner.visualize_trajectory.assert_awaited_once()
        self.planner.invalidate.assert_not_called()

    async def test_the_overlay_color_leaves_the_plan_alone(self):
        self.events.setting_changed.emit("overlay_color", (0.0, 1.0, 0.0))
        await self._settle()

        self.planner.invalidate.assert_not_called()
        self.planner.visualize_trajectory.assert_not_awaited()

    async def test_a_planning_setting_drops_the_plan(self):
        self.events.setting_changed.emit("joint_velocity", 50.0)

        self.planner.invalidate.assert_called_once()
        self.preview.hide.assert_called_once()
