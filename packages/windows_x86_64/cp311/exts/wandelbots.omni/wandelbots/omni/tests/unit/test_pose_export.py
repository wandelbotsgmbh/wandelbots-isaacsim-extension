"""Unit tests for assembling a dataset creation request from taught poses.

Includes the idempotency check that stands in for a live round trip: exporting, reading
back and exporting again has to produce the same payload. If any part of the export
depended on something the format does not carry, the second payload would differ.
"""

from __future__ import annotations

import dataclasses
from unittest.mock import patch

import omni.kit.test
import omni.usd
from pxr import Gf, UsdGeom
from wandelbots_api_client.v2.models import GetDatasetResponse

from wandelbots.omni.utils import kinematics as kinematics_module
from wandelbots.omni.core.teaching_datasets.frames import (
    MOTION_GROUP_KEY,
    PRIM_PATH_KEY as FRAME_PRIM_PATH_KEY,
)
from wandelbots.omni.core.teaching_datasets.anchoring import (
    configuration_of,
    frame_id_of,
)
from wandelbots.omni.core.teaching_datasets.frames import FrameBuilder, PrimFrame
from wandelbots.omni.utils.kinematics import Kinematics
from wandelbots.omni.core.teaching_datasets.anchoring import UNKNOWN_TCP_KEY
from wandelbots.omni.core.teaching_datasets.pose_export import (
    FRAME_BUILT_STAMP,
    FRAME_PRIM_STAMP,
    FRAME_STAMP,
    POSE_ID_STAMP,
    POSE_NAME_STAMP,
    PRIM_PATH_KEY,
    DatasetOrigin,
    FrameOnStage,
    PoseSource,
    build_create_request,
    unique_pose_names,
)
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    CELL,
    DATASET,
    DEFAULT_JOINTS,
    FRAME_ID,
    MOTION_GROUP,
    MOTION_GROUP_MODEL,
    UNSPECIFIED,
    frame_ref,
)
from wandelbots.omni.tests.unit.test_teaching_kinematics import (
    StubKinematicsApi,
    _configuration_response,
)
from wandelbots.omni.ui.tool.dataset_manager.export_service import (
    collect_pose_sources,
)
from wandelbots.omni.ui.tool.dataset_manager.import_service import (
    DATASET_CUSTOM_DATA,
    IMPORT_CONTAINER_CUSTOM_DATA,
    record_frame_anchors,
)
from wandelbots.omni.utils.math import compose_pose

HOST = "nova-a.example"
# Where the published dataset lives: an import from here keeps its identifiers.
ORIGIN = DatasetOrigin(host=HOST, cell=CELL, dataset=DATASET)

# The robot base sits a metre out and half a metre up; poses are given in world.
LINK0 = WSPose(pose=[1000.0, 0.0, 500.0, 0.0, 0.0, 0.0])
POSE_WORLD = WSPose(pose=[1500.0, 200.0, 800.0, 0.0, 1.57, 0.0])
# A pose taught inside the robot is stored in the robot's base frame.
ROBOT_FRAME = PrimFrame("/World/ur10e", "ur10e", LINK0, frame_id=FRAME_ID)


def _source(name: str, *, framed: bool = True, joints=None, **kwargs) -> PoseSource:
    return PoseSource(
        prim_path=f"/World/poses/{name}",
        name=name,
        world_pose=kwargs.pop("world_pose", POSE_WORLD),
        is_ghost=kwargs.pop("is_ghost", joints is not None),
        motion_group=MOTION_GROUP if framed else None,
        motion_group_prim_path="/World/ur10e" if framed else None,
        frame_prim=ROBOT_FRAME if framed else None,
        joint_values=joints,
        **kwargs,
    )


def _frame_builder() -> FrameBuilder:
    """Frames need no server: they are written in the same request as the poses."""
    return FrameBuilder(DATASET)


def _routine(slug: str):
    """A minimal I/O-only routine; the builder tests cover the real shapes."""
    from wandelbots_api_client.v2.models import CommandRoutine

    return CommandRoutine.from_dict(
        {
            "command_routine": slug,
            "dataset": DATASET,
            "motion_group_setup": None,
            "commands": [{"type": "wait_for_time", "duration_ms": 10}],
        }
    )


def _kinematics(count: int):
    stub = StubKinematicsApi(configurations=_configuration_response(count))
    with patch.object(kinematics_module.wb, "KinematicsApi", lambda _c: stub):
        return Kinematics(api_client=object(), cell=CELL), stub


class TestFramesWithoutPoses(omni.kit.test.AsyncTestCase):
    async def test_a_frame_without_poses_is_published_with_the_frame_above_it(self):
        cell = PrimFrame("/World/cell", "cell", WSPose(pose=[0.0] * 6))
        table = PrimFrame(
            "/World/cell/table",
            "table",
            WSPose(pose=[100.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            parent_frame_path=cell.prim_path,
            parent_frame=cell,
        )

        plan = await build_create_request(
            [], dataset=DATASET, frame_builder=_frame_builder(), frame_prims=[table]
        )

        self.assertEqual([], plan.request.poses)
        self.assertEqual(
            ["/World/cell", "/World/cell/table"],
            [frame.metadata[FRAME_PRIM_PATH_KEY] for frame in plan.request.frames],
        )


class TestPoseGeometry(omni.kit.test.AsyncTestCase):
    async def test_framed_pose_is_stored_relative_to_the_robot_base(self):
        plan = await build_create_request(
            [_source("Approach")],
            dataset=DATASET,
            name="Welding cell",
            frame_builder=_frame_builder(),
        )

        pose = plan.request.poses[0]
        self.assertEqual(frame_id_of(pose.frame), FRAME_ID)
        # 1500 - 1000 in x, 800 - 500 in z.
        self.assertEqual(list(pose.pose.position), [500.0, 200.0, 300.0])

    async def test_composing_the_frame_reproduces_the_world_pose(self):
        """The stored pose has to be exact, or NOVA reconstructs a different place."""
        plan = await build_create_request(
            [_source("Approach")],
            dataset=DATASET,
            name="Welding cell",
            frame_builder=_frame_builder(),
        )

        stored = WSPose.from_nova_pose(plan.request.poses[0].pose)
        reconstructed = compose_pose(LINK0.pose, stored.pose)
        for actual, expected in zip(reconstructed, POSE_WORLD.pose):
            self.assertAlmostEqual(actual, expected, places=6)

    async def test_pose_without_a_robot_is_stored_in_world(self):
        plan = await build_create_request(
            [_source("Marker", framed=False)],
            dataset=DATASET,
            name="Welding cell",
            frame_builder=_frame_builder(),
        )

        pose = plan.request.poses[0]
        self.assertIsNone(frame_id_of(pose.frame))
        self.assertEqual(list(pose.pose.position), list(POSE_WORLD.pose[:3]))

    async def test_positions_stay_in_millimetres(self):
        plan = await build_create_request(
            [_source("Approach", framed=False)], dataset=DATASET, name="d"
        )
        self.assertEqual(
            list(plan.request.poses[0].pose.position), [1500.0, 200.0, 800.0]
        )


class TestPoseIdentity(omni.kit.test.AsyncTestCase):
    async def test_names_are_kept_as_taught(self):
        names = unique_pose_names([_source("Approach"), _source("Weld")])
        self.assertEqual(list(names.values()), ["Approach", "Weld"])

    async def test_duplicate_names_are_made_unique(self):
        """Two poses with one name would be indistinguishable on import and merge."""
        sources = [
            PoseSource("/a", "Weld", POSE_WORLD),
            PoseSource("/b", "Weld", POSE_WORLD),
            PoseSource("/c", "Weld", POSE_WORLD),
        ]
        self.assertEqual(
            list(unique_pose_names(sources).values()), ["Weld", "Weld_2", "Weld_3"]
        )

    async def test_unnamed_pose_gets_a_name(self):
        names = unique_pose_names([PoseSource("/a", "", POSE_WORLD)])
        self.assertEqual(list(names.values()), ["Pose"])

    async def test_names_reach_the_payload(self):
        plan = await build_create_request(
            [_source("Approach", framed=False), _source("Weld", framed=False)],
            dataset=DATASET,
            name="d",
        )
        self.assertEqual([p.name for p in plan.request.poses], ["Approach", "Weld"])

    async def test_prim_path_travels_as_a_hint(self):
        """A suggestion for the import's target picker, never a binding.

        The dataset still has to import into a scene laid out differently, which is what
        the frame resolution - not this - guarantees.
        """
        plan = await build_create_request(
            [_source("Approach")], dataset=DATASET, name="d"
        )
        self.assertEqual(
            plan.request.poses[0].metadata[PRIM_PATH_KEY], "/World/poses/Approach"
        )

    async def test_the_robots_prim_path_belongs_to_the_frame(self):
        """One entry per robot rather than one per pose.

        It also means a frame keeps its hint even when nothing references it directly,
        which the per-pose form could not manage.
        """
        plan = await build_create_request(
            [_source("Approach")],
            dataset=DATASET,
            name="d",
            frame_builder=_frame_builder(),
        )
        frame = plan.request.frames[0]
        self.assertEqual(frame.metadata[FRAME_PRIM_PATH_KEY], "/World/ur10e")
        # The pose says where the pose was, not where the robot was.
        self.assertNotIn("/World/ur10e", plan.request.poses[0].metadata.values())

    async def test_geometry_does_not_depend_on_the_prim_path(self):
        """Metadata must stay decorative: clearing it may not move a pose."""
        plan = await build_create_request(
            [_source("Approach")],
            dataset=DATASET,
            name="d",
            frame_builder=_frame_builder(),
        )
        pose = plan.request.poses[0]
        before = list(pose.pose.position)
        pose.metadata = {}
        self.assertEqual(list(pose.pose.position), before)
        self.assertEqual(frame_id_of(pose.frame), FRAME_ID)

    async def test_identifier_is_the_prim_name_with_hyphens(self):
        plan = await build_create_request(
            [PoseSource("/World/up1_P3", "folge1 P3", POSE_WORLD)],
            dataset=DATASET,
            name="d",
        )
        self.assertEqual(plan.request.poses[0].dataset_pose, "up1-P3")
        self.assertEqual(plan.request.poses[0].name, "folge1 P3")

    async def test_identifiers_are_unique_within_the_dataset(self):
        """The server keys poses on this, so a duplicate would lose one of them."""
        sources = [
            PoseSource("/a/weld", "Weld", POSE_WORLD),
            PoseSource("/b/weld", "Weld", POSE_WORLD),
        ]
        plan = await build_create_request(sources, dataset=DATASET, name="d")
        self.assertEqual(
            [p.dataset_pose for p in plan.request.poses], ["weld", "weld-2"]
        )

    async def test_a_prim_keeps_its_own_identifier_over_a_suffixed_duplicate(self):
        sources = [
            PoseSource("/a/weld", "Weld", POSE_WORLD),
            PoseSource("/b/weld", "Weld", POSE_WORLD),
            PoseSource("/c/weld_2", "Weld 2", POSE_WORLD),
        ]
        plan = await build_create_request(sources, dataset=DATASET, name="d")
        self.assertEqual(
            [p.dataset_pose for p in plan.request.poses], ["weld", "weld-3", "weld-2"]
        )

    async def test_identifier_never_collides_with_a_carried_routine(self):
        """Routines carried into the revision already own their identifiers."""
        routine = _routine("weld")
        plan = await build_create_request(
            [PoseSource("/a/weld", "Weld", POSE_WORLD)],
            dataset=DATASET,
            name="d",
            command_routines=[routine],
        )
        self.assertEqual(plan.request.poses[0].dataset_pose, "weld-2")


class TestPosture(omni.kit.test.AsyncTestCase):
    async def test_taught_joints_become_a_kinematic_configuration(self):
        kinematics, stub = _kinematics(1)
        plan = await build_create_request(
            [_source("Approach", joints=DEFAULT_JOINTS)],
            dataset=DATASET,
            name="d",
            kinematics=kinematics,
            motion_group_models={MOTION_GROUP: MOTION_GROUP_MODEL},
        )

        configuration = configuration_of(plan.request.poses[0].kinematic_configuration)
        self.assertIsNotNone(configuration)
        self.assertEqual(configuration.kinematic_branch.shoulder_branch, "FRONT")
        self.assertTrue(plan.bindings["/World/poses/Approach"].carries_posture)

    async def test_one_request_per_motion_group_model(self):
        kinematics, stub = _kinematics(3)
        sources = [_source(f"p{i}", joints=DEFAULT_JOINTS) for i in range(3)]
        await build_create_request(
            sources,
            dataset=DATASET,
            name="d",
            kinematics=kinematics,
            motion_group_models={MOTION_GROUP: MOTION_GROUP_MODEL},
        )
        self.assertEqual(len(stub.calls), 1)
        self.assertEqual(len(stub.calls[0][1].joint_positions), 3)

    async def test_pose_without_joints_carries_no_posture(self):
        kinematics, stub = _kinematics(0)
        plan = await build_create_request(
            [_source("Marker", framed=False)],
            dataset=DATASET,
            name="d",
            kinematics=kinematics,
            motion_group_models={MOTION_GROUP: MOTION_GROUP_MODEL},
        )
        self.assertIsNone(
            configuration_of(plan.request.poses[0].kinematic_configuration)
        )
        self.assertEqual(stub.calls, [])

    async def test_unsupported_motion_group_is_reported_and_marked(self):
        """The routine builder then pins the posture on the command target instead."""
        from wandelbots_api_client.v2.exceptions import ApiException

        stub = StubKinematicsApi(configurations=ApiException(status=422))
        with patch.object(kinematics_module.wb, "KinematicsApi", lambda _c: stub):
            kinematics = Kinematics(api_client=object(), cell=CELL)
        plan = await build_create_request(
            [_source("Approach", joints=DEFAULT_JOINTS)],
            dataset=DATASET,
            name="d",
            kinematics=kinematics,
            motion_group_models={MOTION_GROUP: MOTION_GROUP_MODEL},
        )

        self.assertIsNone(
            configuration_of(plan.request.poses[0].kinematic_configuration)
        )
        self.assertFalse(plan.bindings["/World/poses/Approach"].carries_posture)
        self.assertTrue(any(MOTION_GROUP_MODEL in w for w in plan.warnings))

    async def test_mismatched_configuration_count_is_reported(self):
        kinematics, _ = _kinematics(1)
        sources = [_source(f"p{i}", joints=DEFAULT_JOINTS) for i in range(2)]
        plan = await build_create_request(
            sources,
            dataset=DATASET,
            name="d",
            kinematics=kinematics,
            motion_group_models={MOTION_GROUP: MOTION_GROUP_MODEL},
        )
        self.assertTrue(any("but got" in w for w in plan.warnings))

    async def test_without_a_kinematics_client_no_posture_is_stored(self):
        plan = await build_create_request(
            [_source("Approach", joints=DEFAULT_JOINTS)], dataset=DATASET, name="d"
        )
        self.assertIsNone(
            configuration_of(plan.request.poses[0].kinematic_configuration)
        )


class TestEveryPoseStatesItsFrameTcpAndPosture(omni.kit.test.AsyncTestCase):
    """The dataset service reads nothing into a missing value, so every published pose
    names its frame, its TCP and its posture explicitly."""

    async def _published(self, source: PoseSource, **kwargs) -> dict:
        plan = await build_create_request(
            [source], dataset=DATASET, frame_builder=_frame_builder(), **kwargs
        )
        return plan.request.poses[0].to_dict()

    async def test_a_pose_of_a_robot_names_the_robot_frame(self):
        pose = await self._published(_source("Approach"))

        self.assertEqual({"type": "dataset_frame", "frame": FRAME_ID}, pose["frame"])

    async def test_a_pose_without_a_robot_names_the_world(self):
        pose = await self._published(_source("Marker", framed=False))

        self.assertEqual({"type": "world"}, pose["frame"])

    async def test_the_tcp_the_stage_names_is_published(self):
        pose = await self._published(_source("Approach", tcp="torch"))

        self.assertEqual("torch", pose["tcp"])

    async def test_a_pose_the_stage_names_no_tcp_for_is_published_on_the_flange(self):
        pose = await self._published(_source("Approach"))

        self.assertEqual("Flange", pose["tcp"])
        self.assertEqual("true", pose["metadata"][UNKNOWN_TCP_KEY])

    async def test_a_pose_the_stage_names_a_tcp_for_is_not_marked(self):
        pose = await self._published(_source("Approach", tcp="torch"))

        self.assertNotIn(UNKNOWN_TCP_KEY, pose["metadata"] or {})

    async def test_a_taught_posture_is_specified(self):
        kinematics, _ = _kinematics(1)

        pose = await self._published(
            _source("Approach", joints=DEFAULT_JOINTS),
            kinematics=kinematics,
            motion_group_models={MOTION_GROUP: MOTION_GROUP_MODEL},
        )

        self.assertEqual("specified", pose["kinematic_configuration"]["type"])
        self.assertIn("kinematic_branch", pose["kinematic_configuration"])

    async def test_a_pose_without_a_posture_leaves_it_to_the_planner(self):
        pose = await self._published(_source("Marker", framed=False))

        self.assertEqual({"type": "unspecified"}, pose["kinematic_configuration"])


class TestRequestEnvelope(omni.kit.test.AsyncTestCase):
    async def test_description_is_optional(self):
        plan = await build_create_request([], dataset=DATASET, name="Welding cell")
        self.assertEqual(plan.request.name, "Welding cell")
        self.assertIsNone(plan.request.description)

    async def test_dataset_slug_addresses_the_request(self):
        """This is what the server versions on: posting it again adds a revision."""
        plan = await build_create_request([], dataset=DATASET, name="Welding cell")
        self.assertEqual(plan.request.dataset, DATASET)

    async def test_command_routines_are_passed_through_untouched(self):
        """A pose publish must not drop the dataset's routines."""
        plan = await build_create_request(
            [], dataset=DATASET, name="d", command_routines=[_routine("r1")]
        )
        self.assertEqual(
            [r.command_routine for r in plan.request.command_routines], ["r1"]
        )

    async def test_bindings_cover_every_source(self):
        sources = [_source("a", framed=False), _source("b", framed=False)]
        plan = await build_create_request(sources, dataset=DATASET, name="d")
        self.assertEqual(set(plan.bindings), {"/World/poses/a", "/World/poses/b"})
        self.assertEqual(
            [b.pose_id for b in plan.bindings.values()],
            [p.dataset_pose for p in plan.request.poses],
        )

    async def test_empty_stage_produces_an_empty_request(self):
        plan = await build_create_request([], dataset=DATASET, name="d")
        self.assertEqual(plan.pose_count, 0)
        self.assertEqual(plan.warnings, [])


class TestIdempotentReExport(omni.kit.test.AsyncTestCase):
    """Exporting, reading back and exporting again must produce the same payload.

    This is the offline stand-in for a live round trip: if the export depended on anything
    the format does not carry, the second payload would differ from the first.
    """

    async def _export(self):
        kinematics, _ = _kinematics(2)
        return await build_create_request(
            [
                _source("Approach", joints=DEFAULT_JOINTS),
                _source(
                    "Weld",
                    joints=DEFAULT_JOINTS,
                    world_pose=WSPose(pose=[1600.0, 250.0, 800.0, 0.0, 1.57, 0.0]),
                ),
            ],
            dataset=DATASET,
            name="Welding cell",
            frame_builder=_frame_builder(),
            kinematics=kinematics,
            motion_group_models={MOTION_GROUP: MOTION_GROUP_MODEL},
        )

    async def test_two_exports_of_the_same_scene_are_identical(self):
        first = (await self._export()).request.to_dict()
        second = (await self._export()).request.to_dict()
        self.assertEqual(first, second)

    async def test_pose_identifiers_are_stable_across_exports(self):
        first = [p.dataset_pose for p in (await self._export()).request.poses]
        second = [p.dataset_pose for p in (await self._export()).request.poses]
        self.assertEqual(first, second)

    async def test_the_frame_travels_with_the_poses(self):
        """Frames are part of the request now, so a revision is self-contained."""
        plan = await self._export()
        self.assertEqual([f.frame for f in plan.request.frames], [FRAME_ID])
        self.assertEqual(plan.request.frames[0].dataset, DATASET)

    async def test_reimported_geometry_matches_what_was_taught(self):
        """Frame plus stored pose has to give back the world pose that was taught."""
        plan = await self._export()
        expected = [POSE_WORLD.pose, [1600.0, 250.0, 800.0, 0.0, 1.57, 0.0]]
        for pose, taught in zip(plan.request.poses, expected):
            stored = WSPose.from_nova_pose(pose.pose)
            for actual, want in zip(compose_pose(LINK0.pose, stored.pose), taught):
                self.assertAlmostEqual(actual, want, places=6)


class TestRelativePoseMath(omni.kit.test.AsyncTestCase):
    async def test_relative_and_compose_are_inverses(self):
        from wandelbots.omni.utils.math import relative_pose

        reference = [100.0, -200.0, 300.0, 0.3, -0.4, 1.1]
        target = [50.0, 75.0, -25.0, -0.2, 0.9, 0.5]
        local = relative_pose(reference, target)
        for actual, want in zip(compose_pose(reference, local), target):
            self.assertAlmostEqual(actual, want, places=6)

    async def test_translation_is_rotated_into_the_reference_frame(self):
        """Component subtraction would give the wrong answer for a rotated frame."""
        import math

        from wandelbots.omni.utils.math import relative_pose

        # Reference rotated 90 degrees about z, one metre along x.
        reference = [1000.0, 0.0, 0.0, 0.0, 0.0, math.pi / 2]
        target = [1000.0, 500.0, 0.0, 0.0, 0.0, math.pi / 2]
        local = relative_pose(reference, target)
        # In the reference frame the offset is along its local x, not the world y.
        self.assertAlmostEqual(local[0], 500.0, places=6)
        self.assertAlmostEqual(local[1], 0.0, places=6)

    async def test_identical_poses_give_the_identity(self):
        from wandelbots.omni.utils.math import relative_pose

        pose = [10.0, 20.0, 30.0, 0.1, 0.2, 0.3]
        for value in relative_pose(pose, pose):
            self.assertAlmostEqual(value, 0.0, places=6)


def _previous(poses, frames) -> GetDatasetResponse:
    return GetDatasetResponse.from_dict(
        {
            "dataset": DATASET,
            "name": "VW cell",
            "revision": 2,
            "created_at": "2026-10-14T08:00:00Z",
            "updated_at": "2026-10-14T08:00:00Z",
            "poses": poses,
            "frames": frames,
            "command_routines": [],
        }
    )


KRL_BASE = WSPose(pose=[2250.0, 0.0, 0.0, 0.0, 0.0, 0.0])
PREVIOUS = _previous(
    [
        {
            "dataset_pose": "up51-p3",
            "dataset": DATASET,
            "name": "up51 P3",
            "frame": frame_ref("base-9"),
            "tcp": "Flange",
            "kinematic_configuration": UNSPECIFIED,
            "pose": {"position": [0.0, 0.0, 0.0], "orientation": [0.0, 0.0, 0.0]},
            "metadata": {"krl_point": "P3"},
        }
    ],
    [
        {
            "frame": "base-0",
            "name": "$WORLD",
            "dataset": DATASET,
            "pose": {"position": [0.0, 0.0, 0.0], "orientation": [0.0, 0.0, 0.0]},
        },
        {
            "frame": "base-9",
            "name": "BASE_DATA[9]",
            "dataset": DATASET,
            "reference_frame": "base-0",
            "pose": {"position": [250.0, 0.0, 0.0], "orientation": [0.0, 0.0, 0.0]},
        },
    ],
)


class TestImportedPoseIdentity(omni.kit.test.AsyncTestCase):
    """A pose that came in through an import is published under the identity it had."""

    def _imported(self, **kwargs) -> PoseSource:
        source = _source(
            "up51 P3",
            dataset_frame="base-9",
            dataset_frame_world_pose=KRL_BASE,
            world_pose=WSPose(pose=[2260.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            imported_pose="up51-p3",
            imported_from=ORIGIN,
            **kwargs,
        )
        # The import names the prim after the identifier.
        return dataclasses.replace(source, prim_path="/World/poses/up51_p3")

    async def _export(self, *sources):
        return await build_create_request(
            list(sources),
            dataset=DATASET,
            host=HOST,
            cell=CELL,
            frame_builder=_frame_builder(),
            previous=PREVIOUS,
        )

    async def test_the_identifier_comes_back_from_the_prim_name(self):
        plan = await self._export(self._imported())
        self.assertEqual("up51-p3", plan.request.poses[0].dataset_pose)

    async def test_the_pose_stays_in_its_krl_base(self):
        plan = await self._export(self._imported())
        pose = plan.request.poses[0]
        self.assertEqual("base-9", frame_id_of(pose.frame))
        self.assertAlmostEqual(10.0, pose.pose.position[0], places=6)

    async def test_the_base_and_the_frames_it_hangs_from_travel_along(self):
        plan = await self._export(self._imported())
        self.assertEqual({"base-9", "base-0"}, {f.frame for f in plan.request.frames})

    async def test_imported_metadata_survives_beside_the_prim_path(self):
        plan = await self._export(self._imported())
        metadata = plan.request.poses[0].metadata
        self.assertEqual("P3", metadata["krl_point"])
        self.assertEqual("/World/poses/up51_p3", metadata[PRIM_PATH_KEY])

    async def test_a_copy_under_another_parent_gets_a_new_identifier(self):
        copy = dataclasses.replace(self._imported(), prim_path="/World/robot/up51_p3")
        plan = await self._export(self._imported(), copy)
        ids = [pose.dataset_pose for pose in plan.request.poses]
        self.assertEqual("up51-p3", ids[0])
        self.assertNotEqual("up51-p3", ids[1])


def _stored_pose(pose_id: str, prim_path: str, frame=None) -> dict:
    return {
        "dataset_pose": pose_id,
        "dataset": DATASET,
        "name": pose_id,
        "frame": frame_ref(frame),
        "tcp": "Flange",
        "kinematic_configuration": UNSPECIFIED,
        "pose": {"position": [0.0, 0.0, 0.0], "orientation": [0.0, 0.0, 0.0]},
        "metadata": {PRIM_PATH_KEY: prim_path},
    }


class TestIdentifiersStayBoundAcrossRevisions(omni.kit.test.AsyncTestCase):
    """A pose keeps the identifier the previous revision gave its prim."""

    PREVIOUS = _previous(
        [_stored_pose("weld", "/a/weld"), _stored_pose("weld-2", "/b/weld")], []
    )

    async def _ids(self, *prim_paths):
        sources = [
            dataclasses.replace(
                _source(path.rsplit("/", 1)[-1], framed=False), prim_path=path
            )
            for path in prim_paths
        ]
        plan = await build_create_request(
            sources, dataset=DATASET, previous=self.PREVIOUS
        )
        return {
            source.prim_path: plan.bindings[source.prim_path].pose_id
            for source in sources
        }

    async def test_a_new_prim_named_like_a_suffix_does_not_take_a_bound_identifier(
        self,
    ):
        ids = await self._ids("/a/weld", "/b/weld", "/c/weld_2")

        self.assertEqual("weld", ids["/a/weld"])
        self.assertEqual("weld-2", ids["/b/weld"])
        self.assertNotIn(ids["/c/weld_2"], {"weld", "weld-2"})

    async def test_removing_the_first_duplicate_keeps_the_survivors_identifier(self):
        ids = await self._ids("/b/weld")

        self.assertEqual("weld-2", ids["/b/weld"])

    async def test_a_prim_of_an_unknown_path_still_gets_its_own_name(self):
        ids = await self._ids("/b/weld", "/d/grind")

        self.assertEqual("grind", ids["/d/grind"])

    async def test_a_new_prim_named_like_a_deleted_pose_takes_its_place(self):
        ids = await self._ids("/b/weld", "/c/weld")

        self.assertEqual("weld-2", ids["/b/weld"])
        self.assertEqual("weld", ids["/c/weld"])

    async def test_a_name_with_a_suffix_takes_the_pose_of_that_name(self):
        ids = await self._ids("/c/weld_2")

        self.assertEqual("weld-2", ids["/c/weld_2"])


class TestAnUnknownTcpStaysUnknown(omni.kit.test.AsyncTestCase):
    """A pose a dataset gave no TCP is published with an unknown TCP again, until the stage names
    a TCP for it."""

    PREVIOUS = _previous(
        [
            {
                **_stored_pose("weld", "/stage-a/weld"),
                "metadata": {PRIM_PATH_KEY: "/stage-a/weld", UNKNOWN_TCP_KEY: "true"},
            }
        ],
        [],
    )

    async def _published(self, **kwargs):
        source = dataclasses.replace(
            _source("weld", framed=False, **kwargs),
            prim_path="/stage-b/robot/weld",
            imported_pose="weld",
            imported_from=ORIGIN,
        )
        plan = await build_create_request(
            [source], dataset=DATASET, host=HOST, cell=CELL, previous=self.PREVIOUS
        )
        return plan.request.poses[0]

    async def test_a_stage_without_a_tcp_keeps_the_marker(self):
        pose = await self._published()

        self.assertEqual("true", pose.metadata[UNKNOWN_TCP_KEY])

    async def test_a_tcp_the_stage_names_ends_the_marker(self):
        pose = await self._published(tcp="torch")

        self.assertEqual("torch", pose.tcp)
        self.assertNotIn(UNKNOWN_TCP_KEY, pose.metadata)


class TestIdentifiersOfImportedPoses(omni.kit.test.AsyncTestCase):
    """A pose named like a pose of the dataset takes its place, wherever it came
    from: the export overwrites, it never adds a suffix."""

    PREVIOUS = _previous([_stored_pose("weld", "/stage-a/weld")], [])

    def _imported(self, prim_path: str, origin: DatasetOrigin) -> PoseSource:
        return dataclasses.replace(
            _source("weld", framed=False),
            prim_path=prim_path,
            imported_pose="weld",
            imported_from=origin,
        )

    async def _id(self, source: PoseSource) -> str:
        plan = await build_create_request(
            [source], dataset=DATASET, host=HOST, cell=CELL, previous=self.PREVIOUS
        )
        return plan.bindings[source.prim_path].pose_id

    async def test_a_pose_imported_from_this_dataset_keeps_its_identifier(self):
        pose_id = await self._id(self._imported("/stage-b/robot/weld", ORIGIN))

        self.assertEqual("weld", pose_id)

    async def test_a_pose_imported_from_another_dataset_takes_its_place(self):
        other = dataclasses.replace(ORIGIN, dataset="other")
        pose_id = await self._id(self._imported("/stage-b/robot/weld", other))

        self.assertEqual("weld", pose_id)

    async def test_a_pose_imported_from_another_instance_takes_its_place(self):
        elsewhere = DatasetOrigin(host="nova-b.example", cell="cell-b", dataset=DATASET)
        pose_id = await self._id(self._imported("/stage-b/robot/weld", elsewhere))

        self.assertEqual("weld", pose_id)

    async def test_a_pose_imported_from_another_cell_takes_its_place(self):
        elsewhere = dataclasses.replace(ORIGIN, cell="cell-b")
        pose_id = await self._id(self._imported("/stage-b/robot/weld", elsewhere))

        self.assertEqual("weld", pose_id)

    async def test_a_taught_pose_of_the_same_name_takes_its_place(self):
        taught = dataclasses.replace(
            _source("weld", framed=False), prim_path="/stage-b/robot/weld"
        )

        self.assertEqual("weld", await self._id(taught))


class TestImportedPoseWhoseFrameTheTargetLacks(omni.kit.test.AsyncTestCase):
    """Frame ids are only kept where the dataset being written defines them."""

    FIXTURE_WORLD = WSPose(pose=[1000.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    def _imported(self, **kwargs) -> PoseSource:
        return _source(
            "Weld",
            dataset_frame="fixture",
            dataset_frame_world_pose=self.FIXTURE_WORLD,
            world_pose=WSPose(pose=[1500.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            **kwargs,
        )

    async def test_a_new_dataset_gets_no_pose_in_an_undefined_frame(self):
        plan = await build_create_request(
            [self._imported()], dataset=DATASET, frame_builder=_frame_builder()
        )

        frames = {frame.frame for frame in plan.request.frames}
        (pose,) = plan.request.poses
        frame_id = frame_id_of(pose.frame)
        self.assertNotEqual("fixture", frame_id)
        self.assertTrue(frame_id is None or frame_id in frames)

    async def test_the_pose_keeps_its_world_position(self):
        plan = await build_create_request(
            [self._imported()], dataset=DATASET, frame_builder=_frame_builder()
        )

        (pose,) = plan.request.poses
        local = list(WSPose.from_nova_pose(pose.pose).pose)
        origin = LINK0.pose if frame_id_of(pose.frame) else [0.0] * 6
        self.assertAlmostEqual(1500.0, compose_pose(origin, local)[0], places=6)

    async def test_the_user_is_told_which_frame_was_left(self):
        plan = await build_create_request(
            [self._imported()], dataset=DATASET, frame_builder=_frame_builder()
        )

        self.assertTrue(any("fixture" in warning for warning in plan.warnings))

    async def test_another_dataset_that_lacks_the_frame_gets_the_same_treatment(self):
        other = _previous([], [])
        plan = await build_create_request(
            [self._imported()],
            dataset=DATASET,
            frame_builder=_frame_builder(),
            previous=other,
        )

        self.assertNotEqual("fixture", frame_id_of(plan.request.poses[0].frame))

    async def test_a_frame_the_target_defines_is_kept(self):
        plan = await build_create_request(
            [self._imported()],
            dataset=DATASET,
            frame_builder=_frame_builder(),
            previous=_previous([], [_stored_frame("fixture", [1000.0, 0.0, 0.0])]),
        )

        self.assertEqual("fixture", frame_id_of(plan.request.poses[0].frame))


class TestARobotTakingTheIdentifierOfAKeptFrame(omni.kit.test.AsyncTestCase):
    """The previous revision gave a robot's base identifier to another prim, and an
    imported pose still sits in that frame."""

    # The prim the previous revision stored under the robot's base identifier.
    NAMESAKE = PrimFrame("/World/mg_base", "mg_base", WSPose(pose=[0.0] * 6))

    async def _plan(self):
        previous = _previous(
            [],
            [
                {
                    **_stored_frame(FRAME_ID, [0.0, 0.0, 0.0]),
                    "metadata": {FRAME_PRIM_PATH_KEY: self.NAMESAKE.prim_path},
                }
            ],
        )
        home = PoseSource(
            prim_path="/World/mg_base/home",
            name="home",
            world_pose=WSPose(pose=[0.0] * 6),
            frame_prim=self.NAMESAKE,
            dataset_frame=FRAME_ID,
            dataset_frame_world_pose=WSPose(pose=[0.0] * 6),
        )
        return await build_create_request(
            [home, _source("weld")],
            dataset=DATASET,
            frame_builder=FrameBuilder(DATASET, previous.frames),
            previous=previous,
        )

    async def test_the_pose_stays_where_it_stands(self):
        plan = await self._plan()

        frames = {frame.frame: frame for frame in plan.request.frames}
        home = next(pose for pose in plan.request.poses if pose.name == "home")
        home_frame = frame_id_of(home.frame)
        self.assertNotEqual(FRAME_ID, home_frame)
        frame = frames[str(home_frame)]
        world = compose_pose(
            list(WSPose.from_nova_pose(frame.pose).pose),
            list(WSPose.from_nova_pose(home.pose).pose),
        )
        self.assertEqual([0.0, 0.0, 0.0], [round(v, 6) for v in world[:3]])
        self.assertEqual(
            [round(v, 3) for v in LINK0.pose[:3]],
            [round(v, 3) for v in frames[FRAME_ID].pose.position],
        )

    async def test_the_user_is_told(self):
        plan = await self._plan()

        self.assertTrue(
            any("base of the robot" in warning for warning in plan.warnings),
            plan.warnings,
        )


class TestARobotTakingTheIdentifierAboveAKeptFrame(omni.kit.test.AsyncTestCase):
    """The previous revision hung a frame from another prim under a robot's base
    identifier, and an imported pose sits in that child frame."""

    NAMESAKE = PrimFrame("/World/mg_base", "mg_base", WSPose(pose=[0.0] * 6))
    CHILD = PrimFrame(
        "/World/mg_base/child",
        "child",
        WSPose(pose=[200.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        parent_frame_path="/World/mg_base",
    )

    async def _plan(self):
        previous = _previous(
            [],
            [
                {
                    **_stored_frame(FRAME_ID, [0.0, 0.0, 0.0]),
                    "metadata": {FRAME_PRIM_PATH_KEY: self.NAMESAKE.prim_path},
                },
                _stored_frame("child", [200.0, 0.0, 0.0], reference_frame=FRAME_ID),
            ],
        )
        home = PoseSource(
            prim_path="/World/mg_base/child/home",
            name="home",
            world_pose=WSPose(pose=[300.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            frame_prim=self.CHILD,
            dataset_frame="child",
            dataset_frame_world_pose=self.CHILD.world_pose,
        )
        return await build_create_request(
            [home, _source("weld")],
            dataset=DATASET,
            frame_builder=FrameBuilder(DATASET, previous.frames),
            previous=previous,
        )

    async def test_the_pose_stays_where_it_stands(self):
        plan = await self._plan()

        frames = {frame.frame: frame for frame in plan.request.frames}
        home = next(pose for pose in plan.request.poses if pose.name == "home")
        world = list(WSPose.from_nova_pose(home.pose).pose)
        frame_id = frame_id_of(home.frame)
        while frame_id:
            frame = frames[frame_id]
            world = compose_pose(list(WSPose.from_nova_pose(frame.pose).pose), world)
            frame_id = frame.reference_frame

        self.assertEqual([300.0, 0.0, 0.0], [round(v, 6) for v in world[:3]])

    async def test_the_user_is_told(self):
        plan = await self._plan()

        self.assertTrue(
            any(f"hangs from '{FRAME_ID}'" in warning for warning in plan.warnings),
            plan.warnings,
        )


def _stored_frame(frame_id: str, position, reference_frame=None) -> dict:
    return {
        "frame": frame_id,
        "name": frame_id,
        "dataset": DATASET,
        "reference_frame": reference_frame,
        "pose": {"position": list(position), "orientation": [0.0, 0.0, 0.0]},
    }


class TestPublishedFramesFollowTheStage(omni.kit.test.AsyncTestCase):
    """A frame moved on the stage is published where it stands now."""

    PREVIOUS = _previous([], [_stored_frame("fixture", [1000.0, 0.0, 0.0])])

    def _source(self, frame_poses=None) -> PoseSource:
        return _source(
            "Weld",
            dataset_frame="fixture",
            dataset_frame_world_pose=WSPose(pose=[2000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            dataset_frame_poses=frame_poses or {},
            world_pose=WSPose(pose=[2500.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        )

    async def _plan(self, source, previous=None):
        return await build_create_request(
            [source],
            dataset=DATASET,
            frame_builder=_frame_builder(),
            previous=previous or self.PREVIOUS,
        )

    def _frame(self, plan, frame_id):
        return next(f for f in plan.request.frames if f.frame == frame_id)

    async def test_the_moved_frame_is_published_at_its_new_pose(self):
        moved = FrameOnStage(
            pose=WSPose(pose=[2000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            world_pose=WSPose(pose=[2000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        )

        plan = await self._plan(self._source({"fixture": moved}))

        frame = self._frame(plan, "fixture")
        self.assertAlmostEqual(2000.0, frame.pose.position[0], places=6)
        self.assertAlmostEqual(500.0, plan.request.poses[0].pose.position[0], places=6)

    async def test_without_a_reading_from_the_stage_the_stored_frame_stays(self):
        plan = await self._plan(self._source())

        self.assertAlmostEqual(
            1000.0, self._frame(plan, "fixture").pose.position[0], places=6
        )

    async def test_a_frame_under_a_prim_of_no_frame_is_published_in_the_world(self):
        elsewhere = FrameOnStage(
            pose=WSPose(pose=[300.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            world_pose=WSPose(pose=[2000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            stage_reference="another-frame",
        )
        previous = _previous(
            [],
            [
                _stored_frame("base", [0.0, 0.0, 0.0]),
                _stored_frame("fixture", [1000.0, 0.0, 0.0], "base"),
            ],
        )

        plan = await self._plan(self._source({"fixture": elsewhere}), previous)

        frame = self._frame(plan, "fixture")
        self.assertIsNone(frame.reference_frame)
        self.assertAlmostEqual(2500.0, _published_world_x(plan), places=6)

    async def test_the_frame_keeps_its_name_and_reference_frame(self):
        moved = FrameOnStage(
            pose=WSPose(pose=[300.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            world_pose=WSPose(pose=[2000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            stage_reference="base",
        )
        previous = _previous(
            [],
            [
                _stored_frame("base", [1700.0, 0.0, 0.0]),
                _stored_frame("fixture", [100.0, 0.0, 0.0], "base"),
            ],
        )

        plan = await self._plan(self._source({"fixture": moved}), previous)

        frame = self._frame(plan, "fixture")
        self.assertEqual("base", frame.reference_frame)
        self.assertEqual("fixture", frame.name)
        self.assertAlmostEqual(300.0, frame.pose.position[0], places=6)


class TestFramePosesReadFromTheStage(omni.kit.test.AsyncTestCase):
    """The export reads where the frames an import built stand relative to their parent."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)

    def _frame_prim(self, path: str, frame_id: str, x: float, built: bool = True):
        xform = UsdGeom.Xform.Define(self.stage, path)
        xform.AddTranslateOp().Set(Gf.Vec3d(x, 0.0, 0.0))
        if built:
            xform.GetPrim().SetCustomDataByKey(FRAME_BUILT_STAMP, frame_id)
        return xform.GetPrim()

    def _pose_prim(self, path: str, frame_id: str, frame_path: str):
        prim = UsdGeom.Xform.Define(self.stage, path).GetPrim()
        prim.SetCustomDataByKey("wandelbots", {"type": "POSE"})
        prim.SetCustomDataByKey(FRAME_STAMP, frame_id)
        prim.SetCustomDataByKey(FRAME_PRIM_STAMP, frame_path)

    async def test_a_built_frame_reports_its_pose_in_its_parent(self):
        UsdGeom.Xform.Define(self.stage, "/World/import")
        self._frame_prim("/World/import/frame__fixture", "fixture", 2.0)
        self._pose_prim(
            "/World/import/frame__fixture/Weld",
            "fixture",
            "/World/import/frame__fixture",
        )

        (source,) = collect_pose_sources(self.stage).sources

        reported = source.dataset_frame_poses["fixture"]
        self.assertAlmostEqual(2000.0, reported.pose.pose[0], places=3)
        self.assertIsNone(reported.stage_reference)

    async def test_a_frame_below_another_frame_names_it_as_its_reference(self):
        UsdGeom.Xform.Define(self.stage, "/World/import")
        self._frame_prim("/World/import/frame__base", "base", 1.0)
        self._frame_prim("/World/import/frame__base/frame__fixture", "fixture", 0.5)
        self._pose_prim(
            "/World/import/frame__base/frame__fixture/Weld",
            "fixture",
            "/World/import/frame__base/frame__fixture",
        )

        (source,) = collect_pose_sources(self.stage).sources

        self.assertAlmostEqual(
            500.0, source.dataset_frame_poses["fixture"].pose.pose[0], places=3
        )
        self.assertEqual("base", source.dataset_frame_poses["fixture"].stage_reference)
        self.assertAlmostEqual(
            1000.0, source.dataset_frame_poses["base"].pose.pose[0], places=3
        )

    async def test_a_frame_the_import_did_not_build_reports_nothing(self):
        self._frame_prim("/World/robot", "fixture", 2.0, built=False)
        self._pose_prim("/World/robot/Weld", "fixture", "/World/robot")

        (source,) = collect_pose_sources(self.stage).sources

        self.assertEqual({}, source.dataset_frame_poses)


class TestImportedIdentityReadFromTheStage(omni.kit.test.AsyncTestCase):
    """The export reads which identifier and dataset an imported pose came with."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        container = UsdGeom.Xform.Define(self.stage, "/World/import").GetPrim()
        container.SetCustomDataByKey(
            DATASET_CUSTOM_DATA, {"dataset": DATASET, "host": HOST, "cell": CELL}
        )
        UsdGeom.Xform.Define(self.stage, "/World/robot")

    def _pose(self, path: str, **stamps):
        prim = UsdGeom.Xform.Define(self.stage, path).GetPrim()
        prim.SetCustomDataByKey("wandelbots", {"type": "POSE"})
        for key, value in stamps.items():
            prim.SetCustomDataByKey(key, value)

    def _source(self) -> PoseSource:
        (source,) = collect_pose_sources(self.stage).sources
        return source

    async def test_a_pose_under_a_robot_names_its_import_by_the_stamp(self):
        self._pose(
            "/World/robot/up1_p3",
            **{
                POSE_NAME_STAMP: "up1 P3",
                IMPORT_CONTAINER_CUSTOM_DATA: "/World/import",
            },
        )

        source = self._source()
        self.assertEqual("up1-p3", source.imported_pose)
        self.assertEqual(ORIGIN, source.imported_from)

    async def test_a_pose_of_an_older_import_is_found_below_its_container(self):
        self._pose("/World/import/Weld", **{POSE_ID_STAMP: "weld-7"})

        source = self._source()
        self.assertEqual("weld-7", source.imported_pose)
        self.assertEqual(ORIGIN, source.imported_from)

    async def test_an_import_that_recorded_only_the_dataset_has_no_origin(self):
        container = self.stage.GetPrimAtPath("/World/import")
        container.SetCustomDataByKey(DATASET_CUSTOM_DATA, {"dataset": DATASET})
        self._pose("/World/import/Weld", **{POSE_ID_STAMP: "weld-7"})

        self.assertIsNone(self._source().imported_from)

    async def test_a_taught_pose_has_no_import(self):
        self._pose("/World/robot/Weld")

        source = self._source()
        self.assertIsNone(source.imported_pose)
        self.assertIsNone(source.imported_from)


def _published_world_x(plan) -> float:
    """Where the first pose of *plan* lands when its frame chain is resolved."""
    frames = {frame.frame: frame for frame in plan.request.frames}
    pose = plan.request.poses[0]
    world = list(WSPose.from_nova_pose(pose.pose).pose)
    current = frame_id_of(pose.frame)
    while current:
        frame = frames[current]
        world = compose_pose(list(WSPose.from_nova_pose(frame.pose).pose), world)
        current = frame.reference_frame
    return world[0]


class TestReparentedFramesArePublishedWhereTheyStand(omni.kit.test.AsyncTestCase):
    """A built frame hung under another frame on the stage takes that frame as its
    reference, so the published chain puts its poses where the stage shows them."""

    PREVIOUS = _previous(
        [],
        [
            _stored_frame("fixture", [1000.0, 0.0, 0.0]),
            _stored_frame("base", [700.0, 0.0, 0.0], "fixture"),
            _stored_frame("table", [0.0, 0.0, 0.0]),
        ],
    )

    def _source(self, base: FrameOnStage, **frames) -> PoseSource:
        return _source(
            "Weld",
            dataset_frame="base",
            dataset_frame_world_pose=base.world_pose,
            dataset_frame_poses={"base": base, **frames},
            world_pose=WSPose(pose=[2500.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        )

    async def _plan(self, source):
        return await build_create_request(
            [source],
            dataset=DATASET,
            frame_builder=_frame_builder(),
            previous=self.PREVIOUS,
        )

    async def test_a_frame_moved_under_another_frame_hangs_from_it(self):
        table = FrameOnStage(
            pose=WSPose(pose=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            world_pose=WSPose(pose=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        )
        base = FrameOnStage(
            pose=WSPose(pose=[2000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            world_pose=WSPose(pose=[2000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            stage_reference="table",
        )

        plan = await self._plan(self._source(base, table=table))

        frames = {frame.frame: frame for frame in plan.request.frames}
        self.assertEqual("table", frames["base"].reference_frame)
        self.assertNotIn("fixture", frames)
        self.assertAlmostEqual(2500.0, _published_world_x(plan), places=6)

    async def test_the_old_reference_chain_is_not_mixed_in(self):
        # Hung under a plain prim 500 mm out, which stands for no frame.
        base = FrameOnStage(
            pose=WSPose(pose=[1500.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            world_pose=WSPose(pose=[2000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        )

        plan = await self._plan(self._source(base))

        self.assertAlmostEqual(2500.0, _published_world_x(plan), places=6)

    async def test_a_frame_still_under_its_reference_keeps_it(self):
        fixture = FrameOnStage(
            pose=WSPose(pose=[1000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            world_pose=WSPose(pose=[1000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        )
        base = FrameOnStage(
            pose=WSPose(pose=[1000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            world_pose=WSPose(pose=[2000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            stage_reference="fixture",
        )

        plan = await self._plan(self._source(base, fixture=fixture))

        frames = {frame.frame: frame for frame in plan.request.frames}
        self.assertEqual("fixture", frames["base"].reference_frame)
        self.assertAlmostEqual(1000.0, frames["base"].pose.position[0], places=6)
        self.assertAlmostEqual(2500.0, _published_world_x(plan), places=6)


class TestFramesOnTheirAnchorReadFromTheStage(omni.kit.test.AsyncTestCase):
    """A built frame directly on the prim its reference frame was anchored on stands in
    that reference frame."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        container = UsdGeom.Xform.Define(self.stage, "/World/import").GetPrim()
        container.SetCustomDataByKey(DATASET_CUSTOM_DATA, {"dataset": DATASET})
        record_frame_anchors(
            "/World/import", {"fixture": "/World/fixture"}, stage=self.stage
        )
        fixture = UsdGeom.Xform.Define(self.stage, "/World/fixture")
        fixture.AddTranslateOp().Set(Gf.Vec3d(3.0, 0.0, 0.0))
        UsdGeom.Xform.Define(self.stage, "/World/elsewhere")

    def _base_under(self, parent: str) -> PoseSource:
        base = UsdGeom.Xform.Define(self.stage, f"{parent}/_frame__base")
        base.AddTranslateOp().Set(Gf.Vec3d(0.5, 0.0, 0.0))
        base.GetPrim().SetCustomDataByKey(FRAME_BUILT_STAMP, "base")
        pose = UsdGeom.Xform.Define(self.stage, f"{parent}/_frame__base/Weld")
        prim = pose.GetPrim()
        prim.SetCustomDataByKey("wandelbots", {"type": "POSE"})
        prim.SetCustomDataByKey(FRAME_STAMP, "base")
        prim.SetCustomDataByKey(FRAME_PRIM_STAMP, f"{parent}/_frame__base")
        prim.SetCustomDataByKey(IMPORT_CONTAINER_CUSTOM_DATA, "/World/import")
        (source,) = collect_pose_sources(self.stage).sources
        return source

    async def test_a_frame_on_the_anchor_of_its_reference_names_it(self):
        source = self._base_under("/World/fixture")

        self.assertEqual("fixture", source.dataset_frame_poses["base"].stage_reference)

    async def test_a_frame_moved_off_the_anchor_names_no_reference(self):
        source = self._base_under("/World/elsewhere")

        self.assertIsNone(source.dataset_frame_poses["base"].stage_reference)


class TestEveryPrimHoldingPosesIsAFrame(omni.kit.test.AsyncTestCase):
    """A pose is stored in the frame of the prim it sits under, not in the world."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.Xform.Define(self.stage, "/World")

    def _xform(self, path: str, x: float = 0.0, y: float = 0.0):
        xform = UsdGeom.Xform.Define(self.stage, path)
        if x or y:
            xform.AddTranslateOp().Set(Gf.Vec3d(x, y, 0.0))
        return xform.GetPrim()

    def _pose_prim(self, path: str, x: float = 0.0):
        prim = self._xform(path, x)
        prim.SetCustomDataByKey("wandelbots", {"type": "POSE"})
        return prim

    async def _request(self):
        sources = collect_pose_sources(self.stage).sources
        plan = await build_create_request(
            sources, dataset=DATASET, frame_builder=_frame_builder()
        )
        return sources, plan.request

    async def test_a_pose_is_stored_in_the_prim_it_sits_under(self):
        self._xform("/World/poses", 1.0, 1.0)
        self._pose_prim("/World/poses/home", 0.5)

        (source,), request = await self._request()

        self.assertEqual("/World/poses", source.frame_prim.prim_path)
        (frame,) = request.frames
        self.assertEqual("poses", frame.frame)
        self.assertEqual(
            [1000.0, 1000.0, 0.0], [round(v, 3) for v in frame.pose.position]
        )
        self.assertEqual("/World/poses", frame.metadata[FRAME_PRIM_PATH_KEY])
        (pose,) = request.poses
        self.assertEqual("poses", frame_id_of(pose.frame))
        self.assertEqual([500.0, 0.0, 0.0], [round(v, 3) for v in pose.pose.position])

    async def test_a_prim_without_a_transform_of_its_own_is_a_frame_too(self):
        self._xform("/World/poses")
        self._pose_prim("/World/poses/home")

        _, request = await self._request()

        self.assertEqual(["poses"], [frame.frame for frame in request.frames])

    async def test_frames_nest_like_the_prims_on_the_stage(self):
        self._xform("/World/table", 1.0)
        self._pose_prim("/World/table/approach")
        self._xform("/World/table/clamp")
        self._xform("/World/table/clamp/fixture", 0.2)
        self._pose_prim("/World/table/clamp/fixture/pick")

        _, request = await self._request()

        # The clamp holds no pose but stays in the chain, so the import rebuilds it.
        frames = {frame.frame: frame for frame in request.frames}
        self.assertEqual({"table", "clamp", "fixture"}, set(frames))
        self.assertEqual("table", frames["clamp"].reference_frame)
        self.assertEqual("clamp", frames["fixture"].reference_frame)
        self.assertEqual(
            [200.0, 0.0, 0.0], [round(v, 3) for v in frames["fixture"].pose.position]
        )

    async def test_a_pose_on_the_root_stays_in_the_world(self):
        self._pose_prim("/home")

        (source,), request = await self._request()

        self.assertIsNone(source.frame_prim)
        self.assertEqual([], request.frames)

    async def test_a_pose_an_import_placed_in_the_world_stays_there(self):
        container = self._xform("/World/import")
        container.SetCustomDataByKey(DATASET_CUSTOM_DATA, {"dataset": DATASET})
        self._xform("/World/import/world")
        self._pose_prim("/World/import/world/home")

        (source,), _ = await self._request()

        self.assertIsNone(source.frame_prim)

    async def test_the_group_an_import_owns_stands_for_the_prim_it_sits_on(self):
        self._xform("/World/table", 1.0)
        self._xform("/World/table/_import__import_0123abcd")
        self._pose_prim("/World/table/_import__import_0123abcd/home")

        (source,), _ = await self._request()

        self.assertEqual("/World/table", source.frame_prim.prim_path)

    async def test_a_pose_names_the_robot_it_was_taught_on(self):
        plan = await build_create_request(
            [_source("Weld"), _source("Marker", framed=False)],
            dataset=DATASET,
            frame_builder=_frame_builder(),
        )

        metadata = {pose.name: pose.metadata for pose in plan.request.poses}
        self.assertEqual(MOTION_GROUP, metadata["Weld"][MOTION_GROUP_KEY])
        self.assertNotIn(MOTION_GROUP_KEY, metadata["Marker"])


class TestPoseDescriptionExport(omni.kit.test.AsyncTestCase):
    """The description travels with the pose, and a publish never drops one."""

    PREVIOUS = _previous(
        [
            {
                **_stored_pose("weld", "/World/poses/weld"),
                "description": "Written in the NOVA app",
            }
        ],
        [],
    )

    async def _description(self, description=None, previous=None):
        source = _source("weld", framed=False, description=description)
        plan = await build_create_request([source], dataset=DATASET, previous=previous)
        return plan.request.poses[0].description

    async def test_the_description_on_the_prim_is_published(self):
        self.assertEqual("Approach", await self._description("Approach"))

    async def test_a_pose_without_a_description_keeps_the_previous_one(self):
        self.assertEqual(
            "Written in the NOVA app",
            await self._description(previous=self.PREVIOUS),
        )

    async def test_a_cleared_description_is_cleared_on_nova(self):
        self.assertIsNone(await self._description("", previous=self.PREVIOUS))

    async def test_the_description_on_the_prim_replaces_the_previous_one(self):
        self.assertEqual(
            "Approach", await self._description("Approach", previous=self.PREVIOUS)
        )
