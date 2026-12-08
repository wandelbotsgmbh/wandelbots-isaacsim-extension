"""Unit tests for kinematic configurations: resolving, storing on prims, previewing."""

from __future__ import annotations

import omni.kit.test
import omni.usd
import wandelbots_api_client.v2.models as wb_v2_models
from pxr import Usd, UsdGeom
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.core.teaching_datasets import (
    PoseSource,
    PostureResolution,
    PrimFrame,
    known_postures,
    resolve_postures,
)
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    DEFAULT_JOINTS,
    MOTION_GROUP,
    MOTION_GROUP_MODEL,
    POSE_WELD,
    fixture,
)
from wandelbots.omni.tests.unit.test_teaching_kinematics import (
    _configuration_response,
    _kinematics,
)
from wandelbots.omni.ui.tool.dataset_manager.pose_preview_tree import (
    build_pose_nodes,
    build_source_nodes,
    configuration_text,
    count_rows,
    filter_nodes,
    included_payloads,
    pose_text,
)
from wandelbots.omni.ui.tool.dataset_manager.export_service import (
    collect_pose_sources,
    store_postures,
)
from wandelbots.omni.utils.teaching import GhostObjectUtils

_CONFIGURATION = wb_v2_models.KinematicConfiguration(
    kinematic_branch=wb_v2_models.KinematicBranch(
        shoulder_branch="FRONT", elbow_branch="DOWN", wrist_branch="NO_FLIP"
    )
)


_POSES = PrimFrame("/World/poses", "poses", WSPose(pose=[0.0] * 6))


def _source(name: str, **kwargs) -> PoseSource:
    return PoseSource(
        prim_path=f"/World/poses/{name}",
        name=name,
        world_pose=kwargs.pop(
            "world_pose", WSPose(pose=[1500.0, 200.0, 800.0, 0, 0, 0])
        ),
        motion_group=kwargs.pop("motion_group", MOTION_GROUP),
        frame_prim=kwargs.pop("frame_prim", _POSES),
        **kwargs,
    )


def _stage(meters_per_unit: float = 1.0) -> Usd.Stage:
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, meters_per_unit)
    return stage


class TestPostureResolution(omni.kit.test.AsyncTestCase):
    async def test_a_stored_configuration_needs_no_request(self):
        kinematics, stub = _kinematics(configurations=_configuration_response(1))
        source = _source(
            "Weld", joint_values=DEFAULT_JOINTS, kinematic_configuration=_CONFIGURATION
        )

        resolution = await resolve_postures(
            [source], kinematics, {MOTION_GROUP: MOTION_GROUP_MODEL}
        )

        self.assertEqual(resolution.configurations[source.prim_path], _CONFIGURATION)
        self.assertEqual(stub.calls, [])

    async def test_a_ghost_without_joints_is_a_pose_without_posture(self):
        resolution = known_postures([_source("Weld", is_ghost=True)])

        self.assertEqual(resolution.missing, {})
        self.assertEqual(resolution.pending, set())

    async def test_a_plain_pose_without_joints_is_not_missing(self):
        resolution = known_postures([_source("Marker")])

        self.assertEqual(resolution.missing, {})
        self.assertEqual(resolution.pending, set())

    async def test_joints_without_a_client_are_pending(self):
        source = _source("Weld", joint_values=DEFAULT_JOINTS, is_ghost=True)

        resolution = await resolve_postures([source], None, {})

        self.assertEqual(resolution.pending, {source.prim_path})
        self.assertEqual(resolution.missing, {})

    async def test_an_unknown_robot_model_is_missing(self):
        kinematics, _ = _kinematics(configurations=_configuration_response(1))
        source = _source("Weld", joint_values=DEFAULT_JOINTS, is_ghost=True)

        resolution = await resolve_postures([source], kinematics, {})

        self.assertIn("unknown", resolution.missing[source.prim_path])
        self.assertEqual(resolution.pending, set())

    async def test_an_unsupported_robot_is_missing_with_the_reason(self):
        kinematics, _ = _kinematics(configurations=ApiException(status=422))
        source = _source("Weld", joint_values=DEFAULT_JOINTS, is_ghost=True)

        resolution = await resolve_postures(
            [source], kinematics, {MOTION_GROUP: MOTION_GROUP_MODEL}
        )

        self.assertIn(MOTION_GROUP_MODEL, resolution.missing[source.prim_path])
        self.assertEqual(len(resolution.warnings), 1)

    async def test_taught_joints_resolve_to_a_configuration(self):
        kinematics, _ = _kinematics(configurations=_configuration_response(1))
        source = _source("Weld", joint_values=DEFAULT_JOINTS, is_ghost=True)

        resolution = await resolve_postures(
            [source], kinematics, {MOTION_GROUP: MOTION_GROUP_MODEL}
        )

        self.assertIn(source.prim_path, resolution.configurations)
        self.assertEqual(resolution.missing, {})


class TestStorePostures(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.Xform.Define(stage, "/World/poses/Weld")
        self._prim = stage.GetPrimAtPath("/World/poses/Weld")

    async def test_a_resolved_configuration_lands_on_the_prim(self):
        source = _source("Weld", joint_values=DEFAULT_JOINTS, is_ghost=True)
        resolution = PostureResolution(
            configurations={source.prim_path: _CONFIGURATION}
        )

        (stored,) = store_postures([source], resolution)

        preferred = GhostObjectUtils.read_preferred_configuration(self._prim)
        self.assertEqual(preferred.kinematic_configuration, _CONFIGURATION)
        self.assertEqual(stored.kinematic_configuration, _CONFIGURATION)

    async def test_a_pose_without_joints_is_left_alone(self):
        source = _source("Weld")
        resolution = PostureResolution(
            configurations={source.prim_path: _CONFIGURATION}
        )

        (stored,) = store_postures([source], resolution)

        self.assertIsNone(
            GhostObjectUtils.read_preferred_configuration(
                self._prim
            ).kinematic_configuration
        )
        self.assertIsNone(stored.kinematic_configuration)


class TestPosePreviewValues(omni.kit.test.AsyncTestCase):
    async def test_poses_are_shown_in_stage_units(self):
        pose = [1500.0, 200.0, 800.0, 0.0, 3.14159, 0.0]
        self.assertEqual(pose_text(pose, _stage(1.0)), "(1.5, 0.2, 0.8, 0, 3.14159, 0)")
        self.assertEqual(pose_text(pose, _stage(0.01)), "(150, 20, 80, 0, 3.14159, 0)")

    async def test_positions_are_not_rounded_to_millimetres(self):
        self.assertEqual(
            pose_text([516.655, 0, 0, 0, 0, 0], _stage(1.0)),
            "(0.516655, 0, 0, 0, 0, 0)",
        )

    async def test_the_configuration_names_each_branch(self):
        self.assertEqual(configuration_text(_CONFIGURATION), "FRONT / DOWN / NO_FLIP")

    async def test_prims_holding_poses_are_frames_under_world(self):
        (world,) = build_source_nodes(
            [_source("Weld"), _source("Marker", frame_prim=None)], None, _stage()
        )

        self.assertEqual(world.label, "world")
        self.assertEqual([child.kind for child in world.children], ["frame", "pose"])
        self.assertEqual(count_rows([world], "frame"), 1)
        self.assertEqual(count_rows([world], "pose"), 2)

    async def test_an_incomplete_pose_is_marked_and_explained(self):
        source = _source("Weld", joint_values=DEFAULT_JOINTS)
        resolution = PostureResolution(
            missing={source.prim_path: "NOVA computed no posture."}
        )
        (world,) = build_source_nodes([source], resolution, _stage())
        (pose,) = world.children[0].children

        self.assertTrue(pose.issue)
        self.assertIn("missing", dict(pose.details)["Kinematic configuration"])

    async def test_the_details_carry_joints_and_configuration(self):
        source = _source(
            "Weld",
            joint_values=DEFAULT_JOINTS,
            is_ghost=True,
            kinematic_configuration=_CONFIGURATION,
        )

        (world,) = build_source_nodes([source], None, _stage())
        (pose,) = world.children[0].children
        details = dict(pose.details)

        self.assertEqual(pose.prim_path, source.prim_path)
        self.assertIn("Joints [rad]", details)
        self.assertEqual(details["Kinematic configuration"], "FRONT / DOWN / NO_FLIP")

    async def test_the_details_name_the_tcp_a_stage_pose_is_published_with(self):
        (world,) = build_source_nodes(
            [_source("Weld", tcp="torch"), _source("Marker", frame_prim=None)],
            None,
            _stage(),
        )
        (weld,) = world.children[0].children
        marker = world.children[1]

        self.assertEqual("torch", dict(weld.details)["TCP"])
        self.assertEqual("Flange", dict(marker.details)["TCP"])

    async def test_the_details_name_the_tcp_of_a_dataset_pose(self):
        pose = wb_v2_models.DatasetPose.from_dict(fixture(POSE_WELD))

        (world,) = build_pose_nodes([pose], None, _stage())
        (weld,) = (node for node in world.children[0].children if node.kind == "pose")

        self.assertEqual("torch", dict(weld.details)["TCP"])

    async def test_a_cleared_frame_leaves_its_poses_out(self):
        weld = _source("Weld")
        marker = _source("Marker", frame_prim=None)
        (world,) = build_source_nodes([weld, marker], None, _stage())

        world.children[0].check_model.set_value(False)

        self.assertEqual(included_payloads([world], "pose"), [marker])

    async def test_clearing_world_clears_every_frame(self):
        (world,) = build_source_nodes([_source("Weld")], None, _stage())

        world.check_model.set_value(False)

        self.assertFalse(world.children[0].checked)

    async def test_frames_nest_like_the_prims_that_hold_them(self):
        fixture = PrimFrame(
            "/World/poses/fixture",
            "fixture",
            WSPose(pose=[0.0] * 6),
            parent_frame_path="/World/poses",
        )
        (world,) = build_source_nodes(
            [_source("Weld"), _source("Pick", frame_prim=fixture)], None, _stage()
        )

        (poses,) = world.children
        self.assertEqual(poses.label, "poses")
        self.assertEqual(
            [(child.kind, child.label) for child in poses.children],
            [("frame", "fixture"), ("pose", "Weld")],
        )

    async def test_frames_and_poses_show_where_they_stand_in_their_frame(self):
        table = PrimFrame("/World/table", "table", WSPose(pose=[2000.0, 0, 0, 0, 0, 0]))
        fixture = PrimFrame(
            "/World/table/fixture",
            "fixture",
            WSPose(pose=[2200.0, 0, 0, 0, 0, 0]),
            parent_frame_path="/World/table",
        )
        pick = _source(
            "pick",
            frame_prim=fixture,
            world_pose=WSPose(pose=[2200.0, 0, 100.0, 0, 0, 0]),
        )
        approach = _source(
            "approach",
            frame_prim=table,
            world_pose=WSPose(pose=[2000.0, 0, 500.0, 0, 0, 0]),
        )

        (world,) = build_source_nodes([pick, approach], None, _stage())

        (table_node,) = world.children
        fixture_node, approach_node = table_node.children
        self.assertEqual(table_node.detail, "(2, 0, 0, 0, 0, 0)")
        self.assertEqual(fixture_node.detail, "(0.2, 0, 0, 0, 0, 0)")
        self.assertEqual(fixture_node.children[0].detail, "(0, 0, 0.1, 0, 0, 0)")
        self.assertEqual(approach_node.detail, "(0, 0, 0.5, 0, 0, 0)")

    async def test_search_keeps_the_ticks_of_the_full_tree(self):
        (world,) = build_source_nodes([_source("Weld")], None, _stage())

        (filtered,) = filter_nodes([world], "weld")
        filtered.check_model.set_value(False)

        self.assertFalse(world.checked)


class TestPlainPoseCarriesGhostData(omni.kit.test.AsyncTestCase):
    """A plain pose publishes the joint values and configuration stored on it."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self._stage = omni.usd.get_context().get_stage()
        prim = UsdGeom.Xform.Define(self._stage, "/World/poses/Weld").GetPrim()
        prim.SetCustomDataByKey("wandelbots", {"type": "POSE"})
        self._prim = prim

    async def test_joints_and_configuration_are_collected(self):
        GhostObjectUtils.set_preferred_joint_values(
            self._prim, DEFAULT_JOINTS, _CONFIGURATION
        )

        (source,) = collect_pose_sources(self._stage).sources

        self.assertFalse(source.is_ghost)
        self.assertEqual(
            list(DEFAULT_JOINTS), [round(v, 5) for v in source.joint_values]
        )
        self.assertEqual(_CONFIGURATION, source.kinematic_configuration)

    async def test_a_configuration_alone_is_collected(self):
        GhostObjectUtils.set_preferred_kinematic_configuration(
            self._prim, _CONFIGURATION
        )

        (source,) = collect_pose_sources(self._stage).sources

        self.assertIsNone(source.joint_values)
        self.assertEqual(_CONFIGURATION, source.kinematic_configuration)
