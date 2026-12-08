"""Unit tests for the pose prim helpers.

A ghost object and a pose prim answer the same questions about their kind, their
robot, their TCP and their taught posture, and a ghost object converts into a pose
prim without losing any of them.
"""

from __future__ import annotations

import asyncio
from unittest import mock

import omni.kit.app
import omni.kit.test
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, Vt

import wandelbots.usd as wb_schema
from wandelbots.omni.datatypes import PosePrimKind, WSPose
from wandelbots.omni.ui.create_context_menu.pose import (
    ConvertPoseService,
    convert_prims_to_poses,
    is_pose_convertible_prim,
)
from wandelbots.omni.ui.create_context_menu.pose.convert_pose_service import (
    ghost_has_hull,
)
from wandelbots.omni.core.teaching_datasets.pose_export import (
    FRAME_PRIM_STAMP,
    FRAME_STAMP,
    POSE_NAME_STAMP,
)
from wandelbots.omni.ui.tool.dataset_manager.export_service import collect_pose_sources
from wandelbots.omni.ui.tool.dataset_manager.import_service import (
    IMPORT_CONTAINER_CUSTOM_DATA,
    read_import_stamps,
    write_import_stamps,
)
from wandelbots.omni.ui.tool.dataset_manager.merge_service import read_existing_poses
from wandelbots.omni.utils.pose_prim import add_pose_xform_ops
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.utils.pose_prim import (
    MOTION_GROUP_PRIM_PATH_KEY,
    get_motion_group_prim_path,
    get_pose_tcp_name,
    is_ghost_object,
    is_pose_marker,
    is_pose_prim,
    make_tcp_matcher,
    mark_as_pose_marker,
    read_pose_prim,
    resolve_motion_group_prim,
    resolve_tcp_name,
    set_motion_group_prim_path,
    set_pose_tcp_name,
    pose_prim_kind,
)
from wandelbots.omni.utils.teaching import GhostObjectUtils

ROBOT = "/World/Robot"
OTHER_ROBOT = "/World/OtherRobot"
POSE = "/World/Pose"
SECOND_POSE = "/World/SecondPose"
GHOST = "/World/Ghost"
PLAIN = "/World/Plain"
TCP = "/World/Tool/tcp_grip"
JOINTS = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6]
NOVA_TCPS = {"grip": object(), "flange": object()}
WORLD_POSE = WSPose(pose=[1500.0, 200.0, 300.0, 0.0, 0.0, 0.0])
# The import a dataset pose came from, and what it stamps on the pose.
CONTAINER = "/World/ImportedPoses"
HOME_STAMPS = {
    IMPORT_CONTAINER_CUSTOM_DATA: CONTAINER,
    POSE_NAME_STAMP: "Home",
    FRAME_STAMP: "fixture",
}
WELD_STAMPS = {IMPORT_CONTAINER_CUSTOM_DATA: CONTAINER, POSE_NAME_STAMP: "Weld"}
# The prim an import placed a pose under for its frame "fixture".
FIXTURE = "/World/fixture"
IN_FIXTURE = f"{FIXTURE}/Home"


def _make_stage() -> Usd.Stage:
    """The caller keeps the stage; a prim expires once its stage is collected."""
    stage = Usd.Stage.CreateInMemory("TestPosePrim")
    UsdGeom.Xform.Define(stage, "/World")
    return stage


def _define_motion_group(stage: Usd.Stage, path: str = ROBOT) -> Usd.Prim:
    xform = UsdGeom.Xform.Define(stage, path)
    add_pose_xform_ops(xform)
    prim = xform.GetPrim()
    prim.ApplyAPI(wb_schema.MotionGroupAPI)
    return prim


def _define_pose(stage: Usd.Stage, path: str = POSE) -> Usd.Prim:
    xform = UsdGeom.Xform.Define(stage, path)
    add_pose_xform_ops(xform)
    prim = xform.GetPrim()
    mark_as_pose_marker(prim)
    return prim


def _define_ghost(stage: Usd.Stage, path: str = GHOST) -> Usd.Prim:
    """A ghost object linked to a tool TCP prim, without the tool itself."""
    UsdGeom.Xform.Define(stage, TCP)
    mesh = UsdGeom.Mesh.Define(stage, path)
    add_pose_xform_ops(mesh)
    prim = mesh.GetPrim()
    prim.ApplyAPI(wb_schema.GhostObjectAPI)
    ghost_api = wb_schema.GhostObjectAPI.Get(stage, prim.GetPath())
    ghost_api.GetSourceTcpRel().AddTarget(Sdf.Path(TCP))
    return prim


def _rounded(values) -> list[float]:
    return [round(value, 6) for value in values]


class TestPosePrimKinds(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stage = _make_stage()

    async def test_pose_prim_and_ghost_object_are_the_two_kinds(self):
        pose = _define_pose(self.stage)
        ghost = _define_ghost(self.stage)
        plain = UsdGeom.Xform.Define(self.stage, PLAIN).GetPrim()

        self.assertIs(PosePrimKind.MARKER, pose_prim_kind(pose))
        self.assertIs(PosePrimKind.GHOST_OBJECT, pose_prim_kind(ghost))
        self.assertIsNone(pose_prim_kind(plain))
        self.assertTrue(is_pose_prim(pose))
        self.assertTrue(is_pose_prim(ghost))
        self.assertFalse(is_pose_prim(plain))
        self.assertTrue(is_pose_marker(pose))
        self.assertFalse(is_pose_marker(ghost))
        self.assertTrue(is_ghost_object(ghost))
        self.assertFalse(is_ghost_object(pose))

    async def test_missing_prims_are_no_pose_prim(self):
        missing = self.stage.GetPrimAtPath("/World/Missing")

        self.assertFalse(is_pose_prim(None))
        self.assertFalse(is_pose_prim(missing))
        self.assertIsNone(pose_prim_kind(missing))
        self.assertIsNone(resolve_motion_group_prim(missing))
        self.assertIsNone(read_pose_prim(missing))

    async def test_marking_keeps_the_other_pose_metadata(self):
        prim = UsdGeom.Xform.Define(self.stage, POSE).GetPrim()
        set_pose_tcp_name(prim, "grip")

        mark_as_pose_marker(prim)

        self.assertTrue(is_pose_marker(prim))
        self.assertEqual("grip", get_pose_tcp_name(prim))


class TestPosePrimMetadata(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stage = _make_stage()

    async def test_tcp_name_round_trip_keeps_the_pose_tag(self):
        pose = _define_pose(self.stage)
        self.assertIsNone(get_pose_tcp_name(pose))

        set_pose_tcp_name(pose, "grip")
        self.assertEqual("grip", get_pose_tcp_name(pose))
        self.assertTrue(is_pose_marker(pose))

        set_pose_tcp_name(pose, None)
        self.assertIsNone(get_pose_tcp_name(pose))
        self.assertTrue(is_pose_marker(pose))

    async def test_motion_group_link_uses_the_dataset_import_key(self):
        pose = _define_pose(self.stage)

        set_motion_group_prim_path(pose, ROBOT)
        self.assertEqual(ROBOT, get_motion_group_prim_path(pose))
        self.assertEqual(ROBOT, pose.GetCustomDataByKey(MOTION_GROUP_PRIM_PATH_KEY))

        set_motion_group_prim_path(pose, None)
        self.assertIsNone(get_motion_group_prim_path(pose))


class TestResolveMotionGroupPrim(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stage = _make_stage()

    async def test_linked_motion_group_wins_over_the_parent(self):
        parent = _define_motion_group(self.stage, ROBOT)
        linked = _define_motion_group(self.stage, OTHER_ROBOT)
        pose = _define_pose(self.stage, f"{ROBOT}/Pose")

        self.assertEqual(parent, resolve_motion_group_prim(pose))
        set_motion_group_prim_path(pose, OTHER_ROBOT)
        self.assertEqual(linked, resolve_motion_group_prim(pose))

    async def test_link_to_a_prim_without_motion_group_api_is_ignored(self):
        parent = _define_motion_group(self.stage, ROBOT)
        pose = _define_pose(self.stage, f"{ROBOT}/Pose")
        set_motion_group_prim_path(pose, "/World")

        self.assertEqual(parent, resolve_motion_group_prim(pose))

    async def test_world_pose_has_no_motion_group(self):
        pose = _define_pose(self.stage)

        self.assertIsNone(resolve_motion_group_prim(pose))
        set_motion_group_prim_path(pose, "/World/Gone")
        self.assertIsNone(resolve_motion_group_prim(pose))

    async def test_ghost_object_follows_its_source_tcp(self):
        linked = _define_motion_group(self.stage, ROBOT)
        _define_motion_group(self.stage, OTHER_ROBOT)
        ghost = _define_ghost(self.stage)
        set_motion_group_prim_path(ghost, OTHER_ROBOT)

        with mock.patch.object(
            GhostObjectUtils,
            "get_linked_motion_group_to_ghost_object_prim",
            return_value=linked,
        ):
            self.assertEqual(linked, resolve_motion_group_prim(ghost))


class TestResolveTcpName(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.stage = _make_stage()

    async def test_pose_prim_names_its_stored_tcp(self):
        pose = _define_pose(self.stage)
        self.assertIsNone(resolve_tcp_name(pose))

        set_pose_tcp_name(pose, "grip")
        self.assertEqual("grip", resolve_tcp_name(pose))

    async def test_ghost_object_names_the_tcp_it_was_taught_on(self):
        ghost = _define_ghost(self.stage)
        self.assertEqual("grip", resolve_tcp_name(ghost))

    async def test_other_prims_name_no_tcp(self):
        plain = UsdGeom.Xform.Define(self.stage, PLAIN).GetPrim()
        self.assertIsNone(resolve_tcp_name(plain))

    async def test_pose_matcher_only_accepts_the_stored_name(self):
        pose = _define_pose(self.stage)
        self.assertIsNone(make_tcp_matcher(pose)(NOVA_TCPS))

        set_pose_tcp_name(pose, "grip")
        self.assertEqual("grip", make_tcp_matcher(pose)(NOVA_TCPS))
        self.assertIsNone(make_tcp_matcher(pose)({"flange": object()}))


class TestReadPosePrim(omni.kit.test.AsyncTestCase):
    """Relative poses are read through the context stage, so these use it."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(self.stage, "/World")

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()

    async def test_pose_prim_is_read_with_robot_tcp_and_posture(self):
        _define_motion_group(self.stage)
        PrimUtils.set_prim_pose(
            ROBOT, WSPose(pose=[1000.0, 0.0, 0.0, 0.0, 0.0, 0.0]), self.stage
        )
        pose = _define_pose(self.stage)
        PrimUtils.set_prim_pose(POSE, WORLD_POSE, self.stage)
        set_motion_group_prim_path(pose, ROBOT)
        set_pose_tcp_name(pose, "grip")
        GhostObjectUtils.set_preferred_joint_values(pose, JOINTS)

        pose_prim = read_pose_prim(pose)

        self.assertIs(PosePrimKind.MARKER, pose_prim.kind)
        self.assertEqual(POSE, pose_prim.prim_path)
        self.assertEqual("Pose", pose_prim.name)
        self.assertEqual(ROBOT, pose_prim.robot_prim_path)
        self.assertEqual("grip", pose_prim.tcp_name)
        self.assertEqual(JOINTS, _rounded(pose_prim.preferred_joint_values))
        self.assertIsNone(pose_prim.preferred_kinematic_configuration)
        expected = PrimUtils.get_relative_prim_pose(ROBOT, POSE)
        for actual, wanted in zip(pose_prim.pose.pose, expected.pose):
            self.assertAlmostEqual(wanted, actual, places=6)

    async def test_world_pose_is_read_in_world_coordinates(self):
        pose = _define_pose(self.stage)
        PrimUtils.set_prim_pose(POSE, WORLD_POSE, self.stage)

        pose_prim = read_pose_prim(pose)

        self.assertIsNone(pose_prim.robot_prim_path)
        self.assertIsNone(pose_prim.tcp_name)
        self.assertIsNone(pose_prim.preferred_joint_values)
        for actual, wanted in zip(pose_prim.pose.pose, WORLD_POSE.pose):
            self.assertAlmostEqual(wanted, actual, places=3)

    async def test_other_prims_are_not_read(self):
        plain = UsdGeom.Xform.Define(self.stage, PLAIN).GetPrim()
        self.assertIsNone(read_pose_prim(plain))


class TestConvertGhostObjectToPose(omni.kit.test.AsyncTestCase):
    """Convert to Pose keeps what the ghost object knew; only the mesh goes."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(self.stage, "/World")

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()

    async def test_ghost_object_becomes_a_pose_prim_with_its_data(self):
        robot = _define_motion_group(self.stage)
        ghost = _define_ghost(self.stage)
        PrimUtils.set_prim_pose(
            GHOST, WSPose(pose=[100.0, 200.0, 300.0, 0.0, 0.0, 1.0]), self.stage
        )
        GhostObjectUtils.set_preferred_joint_values(ghost, JOINTS)
        local_before = PrimUtils.get_prim_pose(
            GHOST, coordinate_system="local", stage=self.stage
        )
        self.assertTrue(is_pose_convertible_prim(ghost))

        with mock.patch.object(
            GhostObjectUtils,
            "get_linked_motion_group_to_ghost_object_prim",
            return_value=robot,
        ):
            converted = convert_prims_to_poses([GHOST], self.stage)

        self.assertEqual(1, converted)
        prim = self.stage.GetPrimAtPath(GHOST)
        self.assertIs(PosePrimKind.MARKER, pose_prim_kind(prim))
        self.assertFalse(prim.HasAPI(wb_schema.GhostObjectAPI))
        self.assertTrue(prim.IsInstance())
        self.assertEqual("grip", get_pose_tcp_name(prim))
        self.assertEqual(ROBOT, get_motion_group_prim_path(prim))
        self.assertEqual(robot, resolve_motion_group_prim(prim))
        self.assertEqual(
            JOINTS, _rounded(GhostObjectUtils.get_preferred_joint_values(prim))
        )
        local_after = PrimUtils.get_prim_pose(
            GHOST, coordinate_system="local", stage=self.stage
        )
        for actual, wanted in zip(local_after.pose, local_before.pose):
            self.assertAlmostEqual(wanted, actual, places=3)

    async def test_an_imported_ghost_stays_part_of_its_import(self):
        robot = _define_motion_group(self.stage)
        UsdGeom.Xform.Define(self.stage, CONTAINER)
        # Beside its robot, so only its stamps tie it to the import.
        ghost = _define_ghost(self.stage)
        write_import_stamps(ghost, HOME_STAMPS)
        self.assertEqual(1, len(read_existing_poses(CONTAINER, self.stage)))

        with mock.patch.object(
            GhostObjectUtils,
            "get_linked_motion_group_to_ghost_object_prim",
            return_value=robot,
        ):
            convert_prims_to_poses([GHOST], self.stage)

        self.assertEqual(
            HOME_STAMPS, read_import_stamps(self.stage.GetPrimAtPath(GHOST))
        )
        self.assertEqual(1, len(read_existing_poses(CONTAINER, self.stage)))

    async def test_an_imported_ghost_is_published_in_its_frame_after_conversion(self):
        robot = _define_motion_group(self.stage)
        UsdGeom.Xform.Define(self.stage, CONTAINER)
        fixture = UsdGeom.Xform.Define(self.stage, FIXTURE).GetPrim()
        ghost = _define_ghost(self.stage, IN_FIXTURE)
        write_import_stamps(
            ghost, {**HOME_STAMPS, FRAME_PRIM_STAMP: fixture.GetPath().pathString}
        )

        with mock.patch.object(
            GhostObjectUtils,
            "get_linked_motion_group_to_ghost_object_prim",
            return_value=robot,
        ):
            convert_prims_to_poses([IN_FIXTURE], self.stage)

        sources = {
            source.prim_path: source
            for source in collect_pose_sources(self.stage).sources
        }
        self.assertEqual("fixture", sources[IN_FIXTURE].dataset_frame)

    async def test_pose_prims_are_not_converted_again(self):
        pose = _define_pose(self.stage)

        self.assertFalse(is_pose_convertible_prim(pose))
        self.assertEqual(0, convert_prims_to_poses([POSE], self.stage))

    async def test_a_plain_prim_keeps_its_taught_posture(self):
        plain = UsdGeom.Xform.Define(self.stage, PLAIN).GetPrim()
        GhostObjectUtils.set_preferred_joint_values(plain, JOINTS)

        self.assertEqual(1, convert_prims_to_poses([PLAIN], self.stage))

        prim = self.stage.GetPrimAtPath(PLAIN)
        self.assertTrue(is_pose_marker(prim))
        self.assertIsNone(get_motion_group_prim_path(prim))
        self.assertEqual(
            JOINTS, _rounded(GhostObjectUtils.get_preferred_joint_values(prim))
        )


class TestConvertPoseToGhostObject(omni.kit.test.AsyncTestCase):
    """Convert to Ghost Object swaps the ghost in without waiting for its mesh."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(self.stage, "/World")
        self.tool = UsdGeom.Xform.Define(self.stage, "/World/Tool").GetPrim()
        self.tcp = UsdGeom.Xform.Define(self.stage, TCP).GetPrim()
        self.wait_flags: list[bool] = []

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()

    async def _add_ghost_like_a_build_in_progress(
        self, source_prim, tcp_world_pose, target_path, tcp_prim, wait_for_mesh
    ) -> None:
        """Stands in for GhostObjectUtils.add_ghost_object: the prim exists at
        once, its mesh is still being built."""
        self.wait_flags.append(wait_for_mesh)
        mesh = UsdGeom.Mesh.Define(self.stage, target_path)
        add_pose_xform_ops(mesh)
        prim = mesh.GetPrim()
        prim.ApplyAPI(wb_schema.GhostObjectAPI)
        wb_schema.GhostObjectAPI.Get(
            self.stage, prim.GetPath()
        ).GetSourceTcpRel().AddTarget(tcp_prim.GetPath())

    async def test_the_pose_becomes_a_ghost_before_its_mesh_is_built(self):
        pose = _define_pose(self.stage)
        PrimUtils.set_prim_pose(POSE, WORLD_POSE, self.stage)
        GhostObjectUtils.set_preferred_joint_values(pose, JOINTS)

        with mock.patch.object(
            GhostObjectUtils,
            "add_ghost_object",
            side_effect=self._add_ghost_like_a_build_in_progress,
        ):
            result = await ConvertPoseService.create_ghost_override(
                self.stage, POSE, self.tcp, self.tool
            )

        self.assertEqual(POSE, result)
        self.assertEqual([False], self.wait_flags)
        prim = self.stage.GetPrimAtPath(POSE)
        self.assertIs(PosePrimKind.GHOST_OBJECT, pose_prim_kind(prim))
        self.assertEqual("grip", resolve_tcp_name(prim))
        self.assertEqual(
            JOINTS, _rounded(GhostObjectUtils.get_preferred_joint_values(prim))
        )
        self.assertFalse(self.stage.GetPrimAtPath(f"{POSE}_convert_tmp").IsValid())

    async def _convert_the_first_pose(self) -> str:
        _define_pose(self.stage)
        _define_pose(self.stage, SECOND_POSE)
        with mock.patch.object(
            GhostObjectUtils,
            "add_ghost_object",
            side_effect=self._add_ghost_like_a_build_in_progress,
        ):
            template = await ConvertPoseService.create_ghost_override(
                self.stage, POSE, self.tcp, self.tool
            )
        self.assertEqual(POSE, template)
        self.assertFalse(ghost_has_hull(self.stage, template))
        return template

    async def _land_the_hull(self, prim_path: str, after_updates: int) -> None:
        """The hull preview of a build in progress, a few frames late."""
        for _ in range(after_updates):
            await omni.kit.app.get_app().next_update_async()
        mesh = UsdGeom.Mesh(self.stage.GetPrimAtPath(prim_path))
        mesh.CreatePointsAttr().Set(
            Vt.Vec3fArray([Gf.Vec3f(0, 0, 0), Gf.Vec3f(1, 0, 0), Gf.Vec3f(0, 1, 0)])
        )

    async def test_a_batch_copy_waits_for_the_template_hull(self):
        template = await self._convert_the_first_pose()
        # The hull lands a few frames later; the refinement never does.
        hull = asyncio.ensure_future(self._land_the_hull(template, after_updates=2))

        copied = await ConvertPoseService.copy_ghost_to_pose(
            self.stage, template, SECOND_POSE, hull_timeout_s=2.0
        )

        await hull
        self.assertTrue(copied)
        self.assertTrue(ghost_has_hull(self.stage, SECOND_POSE))
        second = self.stage.GetPrimAtPath(SECOND_POSE)
        self.assertIs(PosePrimKind.GHOST_OBJECT, pose_prim_kind(second))

    async def test_each_ghost_keeps_the_import_stamps_of_its_own_pose(self):
        write_import_stamps(_define_pose(self.stage), HOME_STAMPS)
        write_import_stamps(_define_pose(self.stage, SECOND_POSE), WELD_STAMPS)
        with mock.patch.object(
            GhostObjectUtils,
            "add_ghost_object",
            side_effect=self._add_ghost_like_a_build_in_progress,
        ):
            template = await ConvertPoseService.create_ghost_override(
                self.stage, POSE, self.tcp, self.tool
            )

        await ConvertPoseService.copy_ghost_to_pose(
            self.stage, template, SECOND_POSE, hull_timeout_s=0.1
        )

        self.assertEqual(
            HOME_STAMPS, read_import_stamps(self.stage.GetPrimAtPath(POSE))
        )
        self.assertEqual(
            WELD_STAMPS, read_import_stamps(self.stage.GetPrimAtPath(SECOND_POSE))
        )

    async def test_a_batch_copy_without_a_hull_is_still_a_ghost(self):
        template = await self._convert_the_first_pose()

        copied = await ConvertPoseService.copy_ghost_to_pose(
            self.stage, template, SECOND_POSE, hull_timeout_s=0.1
        )

        self.assertTrue(copied)
        self.assertFalse(ghost_has_hull(self.stage, SECOND_POSE))
        second = self.stage.GetPrimAtPath(SECOND_POSE)
        self.assertIs(PosePrimKind.GHOST_OBJECT, pose_prim_kind(second))
