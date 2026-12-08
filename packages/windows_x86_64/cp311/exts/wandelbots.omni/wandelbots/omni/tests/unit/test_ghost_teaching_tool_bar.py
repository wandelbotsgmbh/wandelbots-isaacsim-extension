"""Unit tests for the ghost teaching toolbar's target.

The pose the TCP row and Move to act on follows the stage selection, also
across a pose that has no robot yet and gets one assigned.
"""

from unittest import mock

import omni.kit.app
import omni.kit.test
import omni.usd
from pxr import UsdGeom

import wandelbots.usd as wb_schema
import wandelbots.omni.ui.tool.ghost_teaching.ghost_teaching_tool_bar as tool_bar_module
from wandelbots.omni.ui.tool.ghost_teaching.ghost_teaching_tool_bar import (
    GhostTeachingToolBar,
)
from wandelbots.omni.utils.pose_prim import (
    get_motion_group_prim_path,
    mark_as_pose_marker,
    set_motion_group_prim_path,
)

ROBOT = "/World/TargetTestRobot"
FIRST_POSE = "/World/TargetTestFirst"
SECOND_POSE = "/World/TargetTestSecond"


class TestGhostTeachingToolBarTarget(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(stage, "/World")
        UsdGeom.Xform.Define(stage, ROBOT).GetPrim().ApplyAPI(wb_schema.MotionGroupAPI)
        first_pose = UsdGeom.Xform.Define(stage, FIRST_POSE).GetPrim()
        mark_as_pose_marker(first_pose)
        set_motion_group_prim_path(first_pose, ROBOT)
        mark_as_pose_marker(UsdGeom.Xform.Define(stage, SECOND_POSE).GetPrim())
        await self._settle()
        # The robot prim is not connected to NOVA. The toolbar then shows
        # "Robot not configured" instead of reaching out to it.
        self._configuration_patch = mock.patch.object(
            tool_bar_module,
            "get_motion_group_configuration_from_prim",
            return_value=None,
        )
        self._configuration_patch.start()
        self.toolbar = GhostTeachingToolBar()

    async def tearDown(self):
        self.toolbar.destroy()
        self.toolbar = None
        self._configuration_patch.stop()
        omni.usd.get_context().get_selection().clear_selected_prim_paths()
        await omni.usd.get_context().new_stage_async()

    async def _settle(self) -> None:
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

    async def _select(self, prim_path: str) -> None:
        omni.usd.get_context().get_selection().set_selected_prim_paths(
            [prim_path], True
        )
        await self._settle()

    async def test_the_target_follows_the_stage_selection(self):
        await self._select(FIRST_POSE)
        self.assertEqual(FIRST_POSE, self.toolbar.target.prim_path)

        await self._select(SECOND_POSE)
        self.assertIsNone(self.toolbar.target)

    async def test_assigning_a_robot_targets_the_assigned_pose(self):
        await self._select(FIRST_POSE)
        await self._select(SECOND_POSE)

        self.toolbar.assign_robot_to_pose(SECOND_POSE, ROBOT)
        await self._settle()

        stage = omni.usd.get_context().get_stage()
        self.assertEqual(
            ROBOT, get_motion_group_prim_path(stage.GetPrimAtPath(SECOND_POSE))
        )
        self.assertEqual(SECOND_POSE, self.toolbar.target.prim_path)
