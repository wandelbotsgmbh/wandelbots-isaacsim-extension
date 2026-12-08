"""Bake a planned collision-free segment's generated path into Joint PTP poses."""

from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

import omni.kit.test
import omni.usd
from pxr import UsdGeom

import wandelbots.omni.ui.tool.command_routine_planner.path_baking as baking_module
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.ui.tool.command_routine_planner.path_baking import (
    JOINT_PTP,
    PathBaker,
    generated_paths_by_pose,
)
from wandelbots.omni.ui.tool.command_routine_planner.pose_tree_widget import PoseModel
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.utils.teaching import GhostObjectUtils

_VIA_JOINTS = [0.7, -1.6, 1.3, -0.2, 1.8, 2.9]
_TARGET_JOINTS = [1.6, -1.571, 1.571, 0.0, 1.571, 3.142]
_BLENDING = {
    "blending_name": "BlendingPosition",
    "space": "JOINT",
    "joints_zone_percentage": 50.0,
}


def _step(joints, blending=None) -> dict:
    step = {
        "path": {"path_definition_name": JOINT_PTP, "target_joint_position": joints}
    }
    if blending:
        step["blending"] = blending
    return step


_STEPS = [_step(_VIA_JOINTS, _BLENDING), _step(_TARGET_JOINTS, _BLENDING)]


def _motion(generated=None) -> dict:
    entry = {"location": 0.0, "command": {"type": "motion_command"}}
    if generated:
        entry["generated_path"] = generated
    return entry


class TestGeneratedPathsByPose(omni.kit.test.AsyncTestCase):
    """Which pose each planned collision-free motion moves into."""

    async def test_the_kth_motion_moves_into_the_pose_after_it(self):
        plan = SimpleNamespace(
            commands=[
                _motion(),
                {"location": 1.0, "command": {"type": "set_io"}},
                _motion(_STEPS),
            ]
        )

        self.assertEqual({2: _STEPS}, generated_paths_by_pose(plan, 3))

    async def test_motions_that_do_not_match_the_poses_map_nothing(self):
        plan = SimpleNamespace(commands=[_motion(_STEPS)])

        self.assertEqual({}, generated_paths_by_pose(plan, 3))

    async def test_a_plan_that_lists_no_motions_maps_nothing(self):
        # A service before the generated path listed only the commands that are
        # not motions.
        plan = SimpleNamespace(
            commands=[{"location": 1.0, "command": {"type": "set_io"}}]
        )

        self.assertEqual({}, generated_paths_by_pose(plan, 2))


class TestPathBaker(omni.kit.test.AsyncTestCase):
    """A via of the planned path becomes a pose before the target, both by Joint PTP."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        for path in ("/World", "/World/poses", "/World/poses/start"):
            UsdGeom.Xform.Define(self.stage, path)
        UsdGeom.Xform.Define(self.stage, "/World/poses/target")
        self.model = PoseModel()
        self.start = self.model.add_pose(
            "/World/poses/start", "start", WSPose(pose=[0.0] * 6)
        )
        self.target = self.model.add_pose(
            "/World/poses/target", "target", WSPose(pose=[0.0] * 6)
        )
        self.target.blending = {
            "blending_name": "BlendingAuto",
            "min_velocity_in_percent": 30,
        }
        self.service = SimpleNamespace(
            forward_kinematics=AsyncMock(
                return_value=[[1000.0, 200.0, 500.0, 0.0, 0.0, 0.0]]
            )
        )
        self.baked: list = []
        self.reports: list[str] = []
        self.baker = PathBaker(
            pose_model=self.model,
            generated_path_into=lambda index: list(_STEPS) if index == 1 else [],
            get_api_configuration=lambda: object(),
            get_stream_parameters=lambda: ("cell", "kuka", "0@kuka"),
            get_tcp_for_item=lambda _item: "Flange",
            get_motion_group_prim_path=lambda: None,
            on_baked=self.baked.append,
            report=self.reports.append,
        )
        self.patch = patch.object(
            baking_module, "get_command_routine_planner_service", lambda: self.service
        )
        self.patch.start()

    async def tearDown(self):
        self.patch.stop()
        await omni.usd.get_context().new_stage_async()

    async def test_only_a_collision_free_segment_through_a_via_can_be_baked(self):
        self.assertTrue(self.baker.can_bake(self.target))
        self.assertFalse(self.baker.can_bake(self.start))
        self.target.collision_check = False
        self.assertFalse(self.baker.can_bake(self.target))

    async def test_a_via_becomes_a_joint_ptp_pose_before_the_target(self):
        await self.baker.bake(self.target)

        start, via, target = self.model.items
        self.assertIs(self.start, start)
        self.assertIs(self.target, target)
        self.assertEqual("/World/poses/target_via_1", via.prim_path)
        self.assertEqual(JOINT_PTP, via.motion_type)
        self.assertFalse(via.collision_check)
        self.assertEqual(_BLENDING, via.blending)
        for planned, kept in zip(_VIA_JOINTS, via.selected_joint_config):
            self.assertAlmostEqual(planned, kept, places=6)
        self.assertEqual([[via, target]], self.baked)

    async def test_the_via_pose_stands_where_its_joints_put_the_tcp(self):
        await self.baker.bake(self.target)

        world = PrimUtils.get_prim_pose(
            prim_path="/World/poses/target_via_1",
            coordinate_system="world",
            stage=self.stage,
        )
        for expected, actual in zip([1000.0, 200.0, 500.0], world.pose[:3]):
            self.assertAlmostEqual(expected, actual, places=3)
        prim = self.stage.GetPrimAtPath("/World/poses/target_via_1")
        joints = GhostObjectUtils.read_preferred_configuration(prim).joint_values
        for planned, stored in zip(_VIA_JOINTS, joints):
            self.assertAlmostEqual(planned, stored, places=5)
        kwargs = self.service.forward_kinematics.call_args.kwargs
        self.assertTrue(kwargs["mounting"])
        self.assertEqual([_VIA_JOINTS], kwargs["joint_positions"])

    async def test_the_target_is_reached_by_joint_ptp_with_its_own_blending(self):
        blending = dict(self.target.blending)

        await self.baker.bake(self.target)

        self.assertEqual(JOINT_PTP, self.target.motion_type)
        self.assertFalse(self.target.collision_check)
        self.assertEqual(blending, self.target.blending)

    def _baker(self, generated_path_into) -> PathBaker:
        return PathBaker(
            pose_model=self.model,
            generated_path_into=generated_path_into,
            get_api_configuration=lambda: object(),
            get_stream_parameters=lambda: ("cell", "kuka", "0@kuka"),
            get_tcp_for_item=lambda _item: "Flange",
            get_motion_group_prim_path=lambda: None,
            on_baked=self.baked.append,
            report=self.reports.append,
        )

    async def test_a_plan_changed_while_the_vias_are_read_bakes_nothing(self):
        paths = {1: list(_STEPS)}

        async def replanned_meanwhile(**_kwargs):
            paths.clear()
            return [[1000.0, 200.0, 500.0, 0.0, 0.0, 0.0]]

        self.service.forward_kinematics = replanned_meanwhile

        await self._baker(lambda index: list(paths.get(index, []))).bake(self.target)

        self.assertEqual([self.start, self.target], self.model.items)
        self.assertTrue(self.target.collision_check)
        self.assertTrue(any("Plan the routine again" in text for text in self.reports))
        self.assertEqual([], self.baked)

    async def test_a_via_that_cannot_be_created_leaves_the_segment_searched(self):
        with patch.object(baking_module, "create_pose_prim", lambda *_args: None):
            await self.baker.bake(self.target)

        self.assertEqual([self.start, self.target], self.model.items)
        self.assertTrue(self.target.collision_check)
        self.assertTrue(any("stopped after 0 of 1" in text for text in self.reports))
        self.assertEqual([], self.baked)

    def _three_step_baker(self) -> PathBaker:
        steps = [
            _step(_VIA_JOINTS, _BLENDING),
            _step(_VIA_JOINTS, _BLENDING),
            _step(_TARGET_JOINTS, _BLENDING),
        ]
        self.service.forward_kinematics = AsyncMock(
            return_value=[[1000.0, 200.0, 500.0, 0.0, 0.0, 0.0]] * 2
        )
        return self._baker(lambda index: list(steps) if index == 1 else [])

    async def test_several_vias_come_in_order_before_the_target(self):
        await self._three_step_baker().bake(self.target)

        start, first, second, target = self.model.items
        self.assertEqual("/World/poses/target_via_1", first.prim_path)
        self.assertEqual("/World/poses/target_via_2", second.prim_path)
        self.assertEqual([self.start, self.target], [start, target])
        self.assertEqual([[first, second, target]], self.baked)

    async def test_vias_made_before_a_failure_stay_and_are_reported(self):
        real_create = baking_module.create_pose_prim
        calls: list[str] = []

        def fails_on_the_second(*args):
            calls.append(args[2])
            return real_create(*args) if len(calls) == 1 else None

        with patch.object(baking_module, "create_pose_prim", fails_on_the_second):
            await self._three_step_baker().bake(self.target)

        via = self.model.items[1]
        self.assertEqual("/World/poses/target_via_1", via.prim_path)
        self.assertEqual([self.start, via, self.target], self.model.items)
        self.assertTrue(self.target.collision_check)
        self.assertEqual([[via]], self.baked)
        self.assertTrue(any("stopped after 1 of 2" in text for text in self.reports))

    async def test_a_failed_forward_kinematics_changes_nothing(self):
        self.service.forward_kinematics = AsyncMock(side_effect=ValueError("no pose"))

        await self.baker.bake(self.target)

        self.assertEqual([self.start, self.target], self.model.items)
        self.assertTrue(self.target.collision_check)
        self.assertTrue(any("Baking the path failed" in text for text in self.reports))
        self.assertEqual([], self.baked)
