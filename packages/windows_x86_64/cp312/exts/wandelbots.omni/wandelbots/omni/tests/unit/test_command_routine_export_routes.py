"""The export routes read the stage's routines, also under the planner's former name."""

from __future__ import annotations

from unittest.mock import AsyncMock, patch

import omni.kit.test
import omni.usd
from fastapi import HTTPException
from pxr import UsdGeom

import wandelbots.usd as wb_schema

import wandelbots.omni.router.v2.teaching as teaching_module
from wandelbots.omni.core.planning_setup import CollisionSetupNotFoundError
from wandelbots.omni.router.v2.base import omniservice_app
from wandelbots.omni.router.v2.teaching import export_trajectory_plan_skill
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_window import (
    CommandRoutinePlannerWindow,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_prims import (
    write_routine,
)
from wandelbots.omni.ui.tool.trajectory_planner.pose_utils import (
    embed_gizmo as embed_gizmo_by_its_former_path,
)
from wandelbots.omni.utils.pose_prim import embed_gizmo

_WELD = "/World/CommandRoutines/Weld_seam"
_ROBOT = "/World/robot"
# The class replaces build_skill with a double; this is the real one.
_BUILD_SKILL = teaching_module.build_skill


class TestCommandRoutineExportRoutes(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        stage.SetDefaultPrim(stage.DefinePrim("/World", "Xform"))
        # A routine without a robot is not published, so the stage needs one.
        UsdGeom.Xform.Define(stage, _ROBOT).GetPrim().ApplyAPI(wb_schema.MotionGroupAPI)
        write_routine(
            None,
            _WELD,
            CommandRoutinePlannerConfig(name="Weld seam", robot_prim_path=_ROBOT),
        )
        self.built = AsyncMock(side_effect=lambda config, _stage: config.name)
        self.patches = [
            patch.object(teaching_module, "build_skill", self.built),
            # No card is open: the routine is only on the stage.
            patch.object(CommandRoutinePlannerWindow, "get_live_configs", lambda: None),
        ]
        for item in self.patches:
            item.start()

    async def tearDown(self):
        for item in self.patches:
            item.stop()
        await omni.usd.get_context().new_stage_async()

    async def test_a_routine_of_the_stage_is_exported_without_its_card(self):
        self.assertEqual("Weld seam", await export_trajectory_plan_skill("Weld seam"))

    async def test_a_routine_the_stage_does_not_hold_is_not_found(self):
        with self.assertRaises(HTTPException) as raised:
            await export_trajectory_plan_skill("Glue seam")

        self.assertEqual(404, raised.exception.status_code)

    async def test_a_collision_setup_the_instance_lacks_is_no_server_error(self):
        missing = CollisionSetupNotFoundError("Collision setup 'cell' was not found.")
        config = CommandRoutinePlannerConfig(name="Weld seam")
        with patch.object(
            teaching_module, "_build_normal_skill", AsyncMock(side_effect=missing)
        ):
            with self.assertRaises(HTTPException) as raised:
                await _BUILD_SKILL(config, omni.usd.get_context().get_stage())

        self.assertEqual(422, raised.exception.status_code)
        self.assertIn("Weld seam", raised.exception.detail)

    async def test_the_routes_answer_under_the_planner_s_former_name_too(self):
        paths = {route.path for route in omniservice_app.routes}

        for prefix in ("/command-routine-planner", "/trajectory-planner"):
            self.assertIn(f"{prefix}/export", paths)
            self.assertIn(f"{prefix}/{{skill_name}}/export", paths)

    async def test_embed_gizmo_is_still_found_at_its_former_path(self):
        self.assertIs(embed_gizmo, embed_gizmo_by_its_former_path)
