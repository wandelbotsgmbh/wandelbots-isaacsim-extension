"""Placing a dataset's frames on the stage and solving its poses for the robot.

The data mirrors a dataset converted from KUKA programs: ``base-0`` is the robot base,
named by its prim path, and the KRL bases ``base-N`` hang from it. No pose names a TCP;
the routines that move to a pose do.
"""

from __future__ import annotations

import dataclasses
import math

import omni.kit.test
from pxr import Gf, Usd, UsdGeom
import wandelbots.usd as wb_schema

from wandelbots_api_client.v2.models import GetDatasetResponse

from wandelbots.omni.core.teaching_datasets.frames import (
    MOTION_GROUP_KEY,
    PRIM_PATH_KEY,
)
from wandelbots.omni.tests.stage_utils import use_stage
from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    DATASET,
    frame_ref,
    specified,
)
from wandelbots.omni.utils.math import rotvec_angle_between
from wandelbots.omni.utils.pose_prim import get_pose_description
from wandelbots.omni.utils.teaching import GhostObjectUtils
from wandelbots.omni.ui.tool.dataset_manager.import_service import (
    build_frame_hierarchy,
    can_hold_frame,
    frame_anchors_of,
    frame_of_pose,
    frames_for_dataset,
    import_dataset,
    joints_for_dataset_poses,
    planned_frame_paths,
)

ROBOT_PATH = "/World/cell/robot"
MOTION_GROUP = "0@vw-r4"
MODEL = "KUKA_KR10_R1100"
TCP_OFFSET = {"position": [0.0, 0.0, 95.0], "orientation": [0.0, 0.0, 0.0]}
KINEMATIC_CONFIGURATION = {
    "kinematic_branch": {
        "shoulder_branch": "FRONT",
        "elbow_branch": "DOWN",
        "wrist_branch": "FLIP",
    },
    "axis_ranges": [{"axis": 0, "range": {"upper_limit": 0.0}}],
}


def _pose(pose_id: str, frame: str, position) -> dict:
    return {
        "dataset_pose": pose_id,
        "dataset": DATASET,
        "name": f"folge1 {pose_id}",
        "frame": frame_ref(frame),
        "tcp": "T10",
        "pose": {"position": list(position), "orientation": [0.0, 0.0, 0.0]},
        "kinematic_configuration": specified(KINEMATIC_CONFIGURATION),
    }


def _dataset(poses, routines=(), prim_path=ROBOT_PATH) -> GetDatasetResponse:
    return GetDatasetResponse.from_dict(
        {
            "dataset": DATASET,
            "name": "VW cell",
            "revision": 2,
            "created_at": "2026-10-14T08:00:00Z",
            "updated_at": "2026-10-14T08:00:00Z",
            "frames": [
                {
                    "frame": "base-0",
                    "name": "$WORLD",
                    "dataset": DATASET,
                    "pose": {
                        "position": [0.0, 0.0, 0.0],
                        "orientation": [0.0, 0.0, 0.0],
                    },
                    "metadata": {PRIM_PATH_KEY: prim_path} if prim_path else None,
                },
                {
                    "frame": "base-9",
                    "name": "BASE_DATA[9]",
                    "dataset": DATASET,
                    "reference_frame": "base-0",
                    "pose": {
                        "position": [250.0, 0.0, 0.0],
                        "orientation": [0.0, 0.0, math.pi / 2],
                    },
                },
            ],
            "poses": list(poses),
            "command_routines": list(routines),
        }
    )


def _routine(pose_ids, mounting=None) -> dict:
    setup = {
        "motion_group_model": MODEL,
        "cycle_time": 12,
        "tcp_offset": TCP_OFFSET,
    }
    if mounting is not None:
        setup["mounting"] = mounting
    return {
        "command_routine": "up1",
        "dataset": DATASET,
        "name": "up1",
        "motion_group": {"type": "id", "id": MOTION_GROUP},
        "motion_group_setup": setup,
        "tcp": "T10",
        "commands": [
            {
                "type": "motion_command",
                "target": {"type": "local_pose", "dataset_pose": pose_id},
                "path_type": {"path_definition_name": "PathLine"},
            }
            for pose_id in pose_ids
        ],
    }


def _stage_with_robot() -> Usd.Stage:
    """A robot prim 2 m along x, turned a quarter about z. No motion group schema."""
    stage = Usd.Stage.CreateInMemory("TestDatasetImportFrames")
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, "/World/cell")
    robot = UsdGeom.Xformable(UsdGeom.Xform.Define(stage, ROBOT_PATH))
    robot.AddTranslateOp().Set(Gf.Vec3d(2.0, 0.0, 0.0))
    robot.AddRotateZOp().Set(90.0)
    return stage


#: A robot hanging from the ceiling, as KUKA describes it: turned half about x.
UPSIDE_DOWN = {"position": [0.0, 0.0, 0.0], "orientation": [math.pi, 0.0, 0.0]}


def _stage_with_hanging_robot() -> Usd.Stage:
    """A configured robot 2.5 m up, turned half about x, so it hangs upside down."""
    stage = Usd.Stage.CreateInMemory("TestDatasetImportHangingRobot")
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, "/World/cell")
    robot = UsdGeom.Xformable(UsdGeom.Xform.Define(stage, ROBOT_PATH))
    robot.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 2.5))
    robot.AddRotateXOp().Set(180.0)
    motion_group = wb_schema.MotionGroupAPI.Apply(robot.GetPrim())
    motion_group.CreateMotionGroupAttr().Set(MOTION_GROUP)
    return stage


class _RecordingKinematics:
    """Answers inverse kinematics with fixed joints and records every request.

    A batch that contains a pose listed in *unreachable* is answered with nothing, the
    way the server answers when one pose of a batch is out of reach.
    """

    api_client = None
    cell = "cell"

    def __init__(self, unreachable=()):
        self.unreachable = set(unreachable)
        self.requests: list[dict] = []

    async def joints_for_poses(
        self, model, configured_poses, *, tcp_offset=None, mounting=None
    ):
        positions = [list(pose.pose.position) for pose in configured_poses]
        self.requests.append(
            {
                "model": model,
                "positions": positions,
                "tcp_offset": tcp_offset,
                "mounting": mounting,
            }
        )
        if any(tuple(round(v, 3) for v in p) in self.unreachable for p in positions):
            return None
        return [[0.1] * 6 for _ in configured_poses]


class TestFramesOnNamedPrims(omni.kit.test.AsyncTestCase):
    async def test_base_frame_is_placed_on_the_prim_its_metadata_names(self):
        stage = _stage_with_robot()
        with use_stage(stage):
            frames = frames_for_dataset(
                stage, _dataset([_pose("p0", "base-0", (100.0, 0.0, 0.0))]), []
            )

        self.assertEqual(ROBOT_PATH, frames["base-0"].prim_path)
        self.assertAlmostEqual(2000.0, frames["base-0"].world_pose.pose[0], places=3)

    async def test_a_frame_hanging_from_it_follows_the_robot(self):
        stage = _stage_with_robot()
        with use_stage(stage):
            frames = frames_for_dataset(
                stage, _dataset([_pose("p3", "base-9", (0.0, 0.0, 0.0))]), []
            )

        # 250 mm along the robot's x, which the quarter turn points along world y.
        world = frames["base-9"].world_pose.pose
        self.assertAlmostEqual(2000.0, world[0], places=3)
        self.assertAlmostEqual(250.0, world[1], places=3)
        self.assertAlmostEqual(math.pi, world[5], places=5)

    async def test_the_frame_chain_is_built_in_the_imports_group_on_the_robot(self):
        stage = _stage_with_robot()
        dataset = _dataset([_pose("p3", "base-9", (0.0, 0.0, 0.0))])
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            paths = build_frame_hierarchy(stage, "/World/import", dataset, frames)

        self.assertEqual(ROBOT_PATH, paths["base-0"])
        parent, group, frame = paths["base-9"].rsplit("/", 2)
        self.assertEqual(ROBOT_PATH, parent)
        self.assertTrue(group.startswith("_import__import_"), group)
        self.assertEqual("base_9", frame)

    async def test_a_missing_prim_falls_back_to_the_stored_pose(self):
        stage = Usd.Stage.CreateInMemory("TestDatasetImportFramesEmpty")
        warnings: list[str] = []
        with use_stage(stage):
            frames = frames_for_dataset(
                stage, _dataset([_pose("p0", "base-0", (0.0, 0.0, 0.0))]), warnings
            )

        self.assertFalse(frames["base-0"].on_stage)
        self.assertEqual([], warnings)


class TestJointsForImportedPoses(omni.kit.test.AsyncTestCase):
    async def _solve(self, dataset, kinematics):
        stage = _stage_with_robot()
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
        # The robot prim here carries no motion group schema, so the frames are told
        # which robot they belong to, as a configured robot would tell them.
        frames = {
            frame_id: dataclasses.replace(frame, motion_group=MOTION_GROUP)
            for frame_id, frame in frames.items()
        }
        warnings: list[str] = []
        joints = await joints_for_dataset_poses(
            stage, dataset, frames, kinematics, warnings
        )
        return joints, warnings

    async def test_poses_are_solved_with_the_routines_model_and_tcp(self):
        kinematics = _RecordingKinematics()
        dataset = _dataset(
            [_pose("p0", "base-0", (100.0, 0.0, 0.0))], [_routine(["p0"])]
        )

        joints, _ = await self._solve(dataset, kinematics)

        self.assertIn("p0", joints)
        request = kinematics.requests[0]
        self.assertEqual(MODEL, request["model"])
        self.assertEqual(TCP_OFFSET["position"], list(request["tcp_offset"].position))

    async def test_a_pose_in_a_krl_base_is_solved_in_the_robot_base(self):
        kinematics = _RecordingKinematics()
        dataset = _dataset(
            [_pose("p3", "base-9", (10.0, 0.0, 0.0))], [_routine(["p3"])]
        )

        await self._solve(dataset, kinematics)

        # base-9 is 250 mm out and turned a quarter: its x is the base's y.
        position = kinematics.requests[0]["positions"][0]
        self.assertAlmostEqual(250.0, position[0], places=3)
        self.assertAlmostEqual(10.0, position[1], places=3)

    async def test_one_unreachable_pose_costs_only_that_pose(self):
        kinematics = _RecordingKinematics(unreachable={(200.0, 0.0, 0.0)})
        dataset = _dataset(
            [
                _pose("p0", "base-0", (100.0, 0.0, 0.0)),
                _pose("p1", "base-0", (200.0, 0.0, 0.0)),
            ],
            [_routine(["p0", "p1"])],
        )

        joints, warnings = await self._solve(dataset, kinematics)

        self.assertIn("p0", joints)
        self.assertNotIn("p1", joints)
        self.assertEqual(1, len(warnings))


class TestMountedRobot(omni.kit.test.AsyncTestCase):
    """The routines say the robot hangs upside down; the poses are taught in the
    frame that mounting sits in, so a point below the robot has a negative z."""

    def _dataset(self):
        return _dataset(
            [_pose("p0", "base-0", (100.0, 0.0, -700.0))],
            [_routine(["p0"], mounting=UPSIDE_DOWN)],
        )

    async def test_a_pose_below_the_robot_lands_below_it(self):
        stage = _stage_with_hanging_robot()
        dataset = self._dataset()
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            paths = build_frame_hierarchy(stage, "/World/import", dataset, frames)

        group, frame = paths["base-0"].rsplit("/", 2)[1:]
        self.assertEqual("/World/cell", paths["base-0"].rsplit("/", 2)[0])
        self.assertTrue(group.startswith("_import__import_"), group)
        self.assertEqual("base_0", frame)
        world = frames["base-0"].world_pose.pose
        # The robot is turned half about x and the mounting turns it back.
        self.assertAlmostEqual(2500.0, world[2], places=3)
        self.assertAlmostEqual(0.0, rotvec_angle_between(world[3:], [0.0, 0.0, 0.0]))

    async def test_inverse_kinematics_is_told_the_mounting(self):
        stage = _stage_with_hanging_robot()
        dataset = self._dataset()
        kinematics = _RecordingKinematics()
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            await joints_for_dataset_poses(stage, dataset, frames, kinematics, [])

        mounting = kinematics.requests[0]["mounting"]
        self.assertAlmostEqual(math.pi, mounting.orientation[0], places=6)


FIXTURE_PATH = "/World/fixture"


def _stage_with_fixture() -> Usd.Stage:
    """The robot stage plus a fixture 3 m along y that no dataset names."""
    stage = _stage_with_robot()
    fixture = UsdGeom.Xformable(UsdGeom.Xform.Define(stage, FIXTURE_PATH))
    fixture.AddTranslateOp().Set(Gf.Vec3d(0.0, 3.0, 0.0))
    return stage


class TestFrameAnchors(omni.kit.test.AsyncTestCase):
    """Where the frames sit when the import is told."""

    async def test_a_chosen_anchor_carries_the_frames_hanging_from_it(self):
        stage = _stage_with_fixture()
        dataset = _dataset([_pose("p3", "base-9", (0.0, 0.0, 0.0))], prim_path=None)
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [], {"base-0": FIXTURE_PATH})

        self.assertEqual(FIXTURE_PATH, frames["base-0"].prim_path)
        # base-9 is 250 mm along x of base-0, which sits on the fixture.
        world = frames["base-9"].world_pose.pose
        self.assertAlmostEqual(250.0, world[0], places=3)
        self.assertAlmostEqual(3000.0, world[1], places=3)

    async def test_a_removed_anchor_overrides_the_prim_the_frame_names(self):
        stage = _stage_with_robot()
        dataset = _dataset([_pose("p0", "base-0", (0.0, 0.0, 0.0))])
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [], {})

        self.assertFalse(frames["base-0"].on_stage)

    async def test_the_import_records_its_anchors_for_a_later_merge(self):
        stage = _stage_with_fixture()
        dataset = _dataset([_pose("p0", "base-0", (0.0, 0.0, 0.0))], prim_path=None)
        with use_stage(stage):
            result = await import_dataset(
                dataset, cell="cell", stage=stage, anchors={"base-0": FIXTURE_PATH}
            )

            self.assertEqual(
                {"base-0": FIXTURE_PATH},
                frame_anchors_of(result.container_path, stage),
            )


class TestPlannedFramePaths(omni.kit.test.AsyncTestCase):
    """The paths the frames get before anything is imported."""

    async def test_a_follower_is_placed_below_its_anchor(self):
        stage = _stage_with_fixture()
        dataset = _dataset([_pose("p3", "base-9", (0.0, 0.0, 0.0))], prim_path=None)
        with use_stage(stage):
            paths = planned_frame_paths(
                stage, dataset, {"base-0": FIXTURE_PATH}, "/World"
            )

        self.assertEqual(FIXTURE_PATH, paths["base-0"])
        parent, group, frame = paths["base-9"].rsplit("/", 2)
        self.assertEqual(FIXTURE_PATH, parent)
        self.assertTrue(group.startswith("_import__welding_cell_v2_"), group)
        self.assertEqual("base_9", frame)

    async def test_without_anchors_the_frames_are_rebuilt_under_the_parent(self):
        stage = _stage_with_fixture()
        dataset = _dataset([_pose("p3", "base-9", (0.0, 0.0, 0.0))], prim_path=None)
        with use_stage(stage):
            paths = planned_frame_paths(stage, dataset, {}, "/World")

        self.assertEqual("/World/welding_cell_v2/base_0", paths["base-0"])
        self.assertEqual("/World/welding_cell_v2/base_0/base_9", paths["base-9"])

    async def test_the_import_creates_the_planned_paths(self):
        stage = _stage_with_fixture()
        dataset = _dataset([_pose("p3", "base-9", (0.0, 0.0, 0.0))], prim_path=None)
        anchors = {"base-0": FIXTURE_PATH}
        with use_stage(stage):
            planned = planned_frame_paths(stage, dataset, anchors, "/World")
            await import_dataset(dataset, cell="cell", stage=stage, anchors=anchors)

        for path in planned.values():
            self.assertTrue(stage.GetPrimAtPath(path).IsValid(), path)


class TestPoseDataWithoutItsRobot(omni.kit.test.AsyncTestCase):
    async def test_the_configuration_is_kept_on_the_pose(self):
        stage = _stage_with_fixture()
        dataset = _dataset([_pose("p0", "base-0", (0.0, 0.0, 0.0))], prim_path=None)
        with use_stage(stage):
            result = await import_dataset(
                dataset, cell="cell", stage=stage, anchors={"base-0": FIXTURE_PATH}
            )

        (prim,) = [
            prim
            for prim in stage.Traverse()
            if prim.GetCustomDataByKey("wandelbots:pose_name")
        ]
        preferred = GhostObjectUtils.read_preferred_configuration(prim)
        self.assertIsNone(preferred.joint_values)
        self.assertEqual(
            "FRONT",
            preferred.kinematic_configuration.kinematic_branch.shoulder_branch,
        )
        self.assertTrue(result.container_path)

    async def test_the_description_is_written_to_the_pose(self):
        stage = _stage_with_fixture()
        pose = {**_pose("p0", "base-0", (0.0, 0.0, 0.0)), "description": "Weld start"}
        dataset = _dataset([pose], prim_path=None)
        with use_stage(stage):
            await import_dataset(
                dataset, cell="cell", stage=stage, anchors={"base-0": FIXTURE_PATH}
            )

        (prim,) = [
            prim
            for prim in stage.Traverse()
            if prim.GetCustomDataByKey("wandelbots:pose_name")
        ]
        self.assertEqual("Weld start", get_pose_description(prim))


POSES_PATH = "/World/cell/poses"


def _stage_with_poses_beside_a_robot() -> Usd.Stage:
    """A configured robot 2 m along x and a pose folder beside it at (1 m, 1 m)."""
    stage = Usd.Stage.CreateInMemory("TestDatasetImportPosesBesideARobot")
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, "/World/cell")
    robot = UsdGeom.Xformable(UsdGeom.Xform.Define(stage, ROBOT_PATH))
    robot.AddTranslateOp().Set(Gf.Vec3d(2.0, 0.0, 0.0))
    motion_group = wb_schema.MotionGroupAPI.Apply(robot.GetPrim())
    motion_group.CreateMotionGroupAttr().Set(MOTION_GROUP)
    poses = UsdGeom.Xformable(UsdGeom.Xform.Define(stage, POSES_PATH))
    poses.AddTranslateOp().Set(Gf.Vec3d(1.0, 1.0, 0.0))
    return stage


def _dataset_in_a_pose_folder() -> GetDatasetResponse:
    taught = {**_pose("p0", "poses", (100.0, 0.0, 0.0))}
    taught["metadata"] = {MOTION_GROUP_KEY: MOTION_GROUP}
    return GetDatasetResponse.from_dict(
        {
            "dataset": DATASET,
            "name": "Pose folder",
            "revision": 1,
            "created_at": "2026-10-26T08:00:00Z",
            "updated_at": "2026-10-26T08:00:00Z",
            "frames": [
                {
                    "frame": "poses",
                    "name": "poses",
                    "dataset": DATASET,
                    "pose": {
                        "position": [1000.0, 1000.0, 0.0],
                        "orientation": [0.0, 0.0, 0.0],
                    },
                    "metadata": {PRIM_PATH_KEY: POSES_PATH},
                }
            ],
            "poses": [taught, _pose("p1", "poses", (200.0, 0.0, 0.0))],
            "command_routines": [_routine(["p0"])],
        }
    )


class TestPosesInAFrameOfTheirOwnKeepTheirRobot(omni.kit.test.AsyncTestCase):
    """A pose taught in a folder beside its robot names the robot, so the import still
    builds it for that robot."""

    async def test_a_pose_naming_its_robot_is_tied_to_it(self):
        stage = _stage_with_poses_beside_a_robot()
        dataset = _dataset_in_a_pose_folder()
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])

        taught, plain = (frame_of_pose(pose, frames) for pose in dataset.poses)
        self.assertEqual(POSES_PATH, taught.prim_path)
        self.assertEqual(MOTION_GROUP, taught.motion_group)
        self.assertEqual(ROBOT_PATH, taught.motion_group_prim_path)
        self.assertIsNone(plain.motion_group)
        self.assertIsNone(frames["poses"].motion_group)

    async def test_it_is_solved_in_the_robots_base(self):
        stage = _stage_with_poses_beside_a_robot()
        dataset = _dataset_in_a_pose_folder()
        kinematics = _RecordingKinematics()
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            joints = await joints_for_dataset_poses(
                stage, dataset, frames, kinematics, []
            )

        self.assertEqual({"p0"}, set(joints))
        # The folder is 1 m behind the robot and 1 m to its left.
        position = kinematics.requests[0]["positions"][0]
        self.assertEqual([-900.0, 1000.0, 0.0], [round(v, 3) for v in position])


class TestFramesInsideARobot(omni.kit.test.AsyncTestCase):
    """Nothing is imported into a robot: a frame anchored inside one follows the
    frame it hangs from, and the import says why."""

    def _stage(self) -> Usd.Stage:
        stage = _stage_with_poses_beside_a_robot()
        UsdGeom.Xform.Define(stage, f"{ROBOT_PATH}/inner")
        return stage

    async def test_only_a_robot_or_a_prim_outside_one_can_hold_a_frame(self):
        stage = self._stage()

        self.assertTrue(can_hold_frame(stage.GetPrimAtPath(ROBOT_PATH)))
        self.assertTrue(can_hold_frame(stage.GetPrimAtPath(POSES_PATH)))
        self.assertFalse(can_hold_frame(stage.GetPrimAtPath(f"{ROBOT_PATH}/inner")))

    async def test_an_import_anchored_inside_a_robot_says_why_it_is_not_there(self):
        stage = self._stage()
        warnings: list[str] = []
        with use_stage(stage):
            frames = frames_for_dataset(
                stage,
                _dataset_in_a_pose_folder(),
                warnings,
                {"poses": f"{ROBOT_PATH}/inner"},
            )

        self.assertNotEqual(f"{ROBOT_PATH}/inner", frames["poses"].prim_path)
        self.assertTrue(any("inside a robot" in text for text in warnings), warnings)
