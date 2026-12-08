"""Importing and merging datasets: where frames, poses and robots end up on the stage.

The stage is a robot 1 m along x with its ``link_0`` 200 mm further out, and a fixture
that no dataset names; the datasets are built here, since the cases need frames that the
shared fixtures do not have.
"""

from __future__ import annotations

import math
from typing import Optional

import omni.kit.test
import omni.usd
import wandelbots.usd as wb_schema
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from wandelbots_api_client.v2.models import GetDatasetResponse

from wandelbots.omni.core.teaching_datasets.anchoring import UNKNOWN_TCP_KEY
from wandelbots.omni.core.teaching_datasets.datasets import parse_dataset
from wandelbots.omni.core.teaching_datasets.frames import (
    MOTION_GROUP_KEY,
    PRIM_PATH_KEY,
    frame_id_for_motion_group,
)
from wandelbots.omni.core.teaching_datasets.pose_export import (
    FRAME_BUILT_STAMP,
    FRAME_PRIM_STAMP,
    POSE_ID_STAMP,
    POSE_NAME_STAMP,
)
from wandelbots.omni.tests.stage_utils import use_stage
from wandelbots.omni.ui.tool.dataset_manager.export_service import collect_pose_sources
from wandelbots.omni.ui.tool.dataset_manager.import_service import (
    DATASET_CUSTOM_DATA,
    IMPORT_CONTAINER_CUSTOM_DATA,
    dataset_pose_of_import_path,
    find_existing_import,
    find_import_to_replace,
    imported_revision,
    frame_anchors_of,
    frames_for_dataset,
    import_dataset,
    joints_for_dataset_poses,
    matching_tcp,
    named_tcp_offset,
    planned_frame_paths,
)
from wandelbots.omni.core.teaching_datasets import DiffKind
from wandelbots.omni.core.teaching_datasets.anchoring import anchored_configuration
from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    UNSPECIFIED,
    frame_ref,
    specified,
)
from wandelbots.omni.ui.tool.dataset_manager.merge_service import (
    apply_merge,
    diff_import,
)
from wandelbots.omni.datatypes import TCPSource, WSPose
from wandelbots.omni.utils.math import compose_pose
from wandelbots.omni.utils.pose_prim import get_pose_description, get_pose_tcp_name
from wandelbots.omni.utils.prims import PrimUtils
from wandelbots.omni.utils.teaching import GhostObjectUtils

DATASET = "review-dataset"
ROBOT_PATH = "/World/cell/robot"
FIXTURE_PATH = "/World/cell/fixture"
OTHER_PATH = "/World/other"
MOTION_GROUP = "0@review-robot"
ZERO = [0.0, 0.0, 0.0]
ROBOT_FRAME = frame_id_for_motion_group(MOTION_GROUP)
MODEL = "KUKA_KR10_R1100"
CONFIGURATION = {
    "kinematic_branch": {
        "shoulder_branch": "FRONT",
        "elbow_branch": "DOWN",
        "wrist_branch": "FLIP",
    },
    "axis_ranges": [{"axis": 0, "range": {"upper_limit": 0.0}}],
}


def _frame(
    frame_id: str,
    reference: Optional[str] = None,
    position=ZERO,
    orientation=ZERO,
    prim_path: Optional[str] = None,
) -> dict:
    return {
        "frame": frame_id,
        "name": frame_id,
        "dataset": DATASET,
        "reference_frame": reference,
        "pose": {"position": list(position), "orientation": list(orientation)},
        "metadata": {PRIM_PATH_KEY: prim_path} if prim_path else None,
    }


def _pose(
    pose_id: str, frame: Optional[str], position=ZERO, tcp: str = "Flange"
) -> dict:
    return {
        "dataset_pose": pose_id,
        "dataset": DATASET,
        "name": pose_id,
        "frame": frame_ref(frame),
        "tcp": tcp,
        "kinematic_configuration": dict(UNSPECIFIED),
        "pose": {"position": list(position), "orientation": ZERO},
    }


def _dataset(frames, poses, routines=(), revision: int = 1) -> GetDatasetResponse:
    return parse_dataset(
        {
            "dataset": DATASET,
            "name": "Review dataset",
            "revision": revision,
            "created_at": "2026-10-14T08:00:00Z",
            "updated_at": "2026-10-14T08:00:00Z",
            "frames": list(frames),
            "poses": list(poses),
            "command_routines": list(routines),
        },
        action="Reading the test dataset",
    )


def _new_stage(name: str) -> Usd.Stage:
    return _prepare(Usd.Stage.CreateInMemory(name))


def _prepare(stage: Usd.Stage) -> Usd.Stage:
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.Xform.Define(stage, "/World")
    UsdGeom.Xform.Define(stage, "/World/cell")
    return stage


def _place(stage: Usd.Stage, path: str, position) -> Usd.Prim:
    xform = UsdGeom.Xformable(UsdGeom.Xform.Define(stage, path))
    xform.AddTranslateOp().Set(Gf.Vec3d(*position))
    return xform.GetPrim()


def _fixture_stage(name: str) -> Usd.Stage:
    """A fixture 3 m along y and another 5 m along y; no dataset names either."""
    stage = _new_stage(name)
    _place(stage, FIXTURE_PATH, (0.0, 3.0, 0.0))
    _place(stage, OTHER_PATH, (0.0, 5.0, 0.0))
    return stage


def _robot_stage(name: str, link_0_offset=(0.2, 0.0, 0.0)) -> Usd.Stage:
    """A configured robot 1 m along x whose ``link_0`` sits *link_0_offset* from it."""
    return _add_robot(_new_stage(name), link_0_offset)


def _add_robot(stage: Usd.Stage, link_0_offset=(0.2, 0.0, 0.0)) -> Usd.Stage:
    robot = _place(stage, ROBOT_PATH, (1.0, 0.0, 0.0))
    wb_schema.MotionGroupAPI.Apply(robot).CreateMotionGroupAttr().Set(MOTION_GROUP)
    link_0 = _place(stage, f"{ROBOT_PATH}/link_0", link_0_offset)
    UsdPhysics.RigidBodyAPI.Apply(link_0)
    return stage


def _world(stage: Usd.Stage, path: str) -> list[float]:
    return list(
        PrimUtils.get_prim_pose(
            prim_path=path, coordinate_system="world", stage=stage
        ).pose
    )


def _imported_poses(stage: Usd.Stage) -> dict[str, Usd.Prim]:
    return {
        str(prim.GetCustomDataByKey(POSE_NAME_STAMP)): prim
        for prim in stage.Traverse()
        if prim.GetCustomDataByKey(POSE_NAME_STAMP)
    }


class TestPoseNamesNeverCollideWithFrames(omni.kit.test.AsyncTestCase):
    async def test_a_pose_named_like_a_child_frame_keeps_the_frame(self):
        stage = _new_stage("TestPoseNamesNeverCollideWithFrames")
        dataset = _dataset(
            [_frame("frame"), _frame("child", "frame", (100.0, 0.0, 0.0))],
            [_pose("p0", "child"), _pose("frame--child", "frame")],
        )
        with use_stage(stage):
            result = await import_dataset(dataset, cell="cell", stage=stage)

        poses = _imported_poses(stage)
        self.assertEqual({"p0", "frame--child"}, set(poses))
        self.assertEqual(2, result.created_count)
        # The pose in the child frame still stands 100 mm along x of its parent.
        self.assertAlmostEqual(
            100.0, _world(stage, poses["p0"].GetPath().pathString)[0]
        )
        self.assertAlmostEqual(
            0.0, _world(stage, poses["frame--child"].GetPath().pathString)[0]
        )


class TestFramesAreNamedAfterTheirId(omni.kit.test.AsyncTestCase):
    async def test_a_frame_prim_is_named_after_its_frame(self):
        stage = _new_stage("TestFramesAreNamedAfterTheirId")
        dataset = _dataset([_frame("frame"), _frame("child", "frame")], [])
        with use_stage(stage):
            paths = planned_frame_paths(stage, dataset, {}, "/World")

        self.assertEqual("/World/review_dataset_v1/frame", paths["frame"])
        self.assertEqual("/World/review_dataset_v1/frame/child", paths["child"])

    async def test_a_frame_named_like_a_pose_of_the_dataset_gets_a_suffix(self):
        stage = _new_stage("TestFrameNamedLikeAPose")
        dataset = _dataset([_frame("home")], [_pose("home", "home", (100.0, 0.0, 0.0))])
        with use_stage(stage):
            result = await import_dataset(dataset, cell="cell", stage=stage)

        pose = _imported_poses(stage)["home"]
        self.assertEqual(
            f"{result.container_path}/home_frame/home", pose.GetPath().pathString
        )


def _as_an_older_import(stage: Usd.Stage, container_path: str) -> None:
    """Name the frame the way imports did before frames were named by their id."""
    legacy_path = f"{container_path}/_frame__table"
    editor = Usd.NamespaceEditor(stage)
    editor.MovePrimAtPath(f"{container_path}/table", legacy_path)
    editor.ApplyEdits()
    for prim in _imported_poses(stage).values():
        prim.SetCustomDataByKey(FRAME_PRIM_STAMP, legacy_path)


class TestMergeRenamesTheContainer(omni.kit.test.AsyncTestCase):
    """Merging revision 2 into an import of revision 1 renames ``_v1`` to ``_v2``."""

    async def _merge(self, name: str, older_import: bool = False):
        stage = _new_stage(name)
        first = _dataset(
            [_frame("table", position=(1000.0, 0.0, 0.0))],
            [
                _pose("a", "table", (500.0, 0.0, 0.0)),
                _pose("b", "table", (600.0, 0.0, 0.0)),
            ],
        )
        second = _dataset(
            [_frame("table", position=(2000.0, 0.0, 0.0))],
            [_pose("a", "table", (500.0, 0.0, 0.0))],
            revision=2,
        )
        with use_stage(stage):
            imported = await import_dataset(first, cell="cell", stage=stage)
            if older_import:
                _as_an_older_import(stage, imported.container_path)
            diff = diff_import(second, imported.container_path, stage=stage)
            accepted = [d for d in diff.poses if d.kind is not DiffKind.UNCHANGED]
            result = await apply_merge(
                second, imported.container_path, accepted, stage=stage
            )
        return stage, imported.container_path, result

    async def test_the_container_is_named_after_the_merged_version(self):
        stage, old_path, result = await self._merge("TestMergeRenamesTheContainer")

        self.assertEqual("/World/review_dataset_v1", old_path)
        self.assertEqual("/World/review_dataset_v2", result.container_path)
        self.assertFalse(stage.GetPrimAtPath(old_path).IsValid())
        self.assertTrue(stage.GetPrimAtPath(result.container_path).IsValid())

    async def test_the_poses_name_the_renamed_container(self):
        stage, _, result = await self._merge("TestMergeRenamesThePoseStamps")

        (pose,) = _imported_poses(stage).values()
        self.assertEqual(
            result.container_path,
            pose.GetCustomDataByKey(IMPORT_CONTAINER_CUSTOM_DATA),
        )
        self.assertEqual(
            f"{result.container_path}/table", pose.GetCustomDataByKey(FRAME_PRIM_STAMP)
        )

    async def test_a_frame_of_an_older_import_loses_its_prefix(self):
        stage, _, result = await self._merge("TestMergeRenamesOlderFrames", True)

        names = [str(prim.GetName()) for prim in stage.Traverse()]
        self.assertEqual(1, names.count("table"))
        self.assertFalse(any(name.startswith("_frame__") for name in names), names)
        # The removed pose was found under its renamed frame.
        self.assertEqual({"a"}, set(_imported_poses(stage)))
        self.assertAlmostEqual(
            2500.0, _world(stage, f"{result.container_path}/table/a")[0], 3
        )


class TestMergeTakesANewDescription(omni.kit.test.AsyncTestCase):
    """A pose whose description alone changed keeps its prim and its place."""

    async def test_the_pose_stays_and_takes_the_text(self):
        stage = _new_stage("TestMergeTakesANewDescription")
        first = _dataset(
            [_frame("table", position=(1000.0, 0.0, 0.0))],
            [_pose("a", "table", (500.0, 0.0, 0.0))],
        )
        second = _dataset(
            [_frame("table", position=(2000.0, 0.0, 0.0))],
            [{**_pose("a", "table", (-500.0, 0.0, 0.0)), "description": "Weld start"}],
            revision=2,
        )
        with use_stage(stage):
            imported = await import_dataset(first, cell="cell", stage=stage)
            before = _imported_poses(stage)["a"]
            world_before = _world(stage, before.GetPath().pathString)
            diff = diff_import(second, imported.container_path, stage=stage)
            accepted = [d for d in diff.poses if d.kind is not DiffKind.UNCHANGED]
            self.assertTrue(all(d.only_description_changed for d in accepted))
            result = await apply_merge(
                second, imported.container_path, accepted, stage=stage
            )

        pose = _imported_poses(stage)["a"]
        self.assertEqual(1, result.updated)
        self.assertEqual("Weld start", get_pose_description(pose))
        world_after = _world(stage, pose.GetPath().pathString)
        for after, before_value in zip(world_after[:3], world_before[:3]):
            self.assertAlmostEqual(before_value, after, 3)


class TestDatasetPoseOfImportPath(omni.kit.test.AsyncTestCase):
    """Which pose of a dataset an earlier import placed at a prim path."""

    async def test_a_pose_in_the_container_names_its_pose(self):
        self.assertEqual(
            "pre-pick",
            dataset_pose_of_import_path(
                "/World/review_dataset_v1/table/pre_pick", DATASET
            ),
        )

    async def test_a_pose_in_a_group_on_a_scene_prim_names_its_pose(self):
        self.assertEqual(
            "pick",
            dataset_pose_of_import_path(
                "/World/Table/_import__review_dataset_v3_dc3e5262/pick", DATASET
            ),
        )

    async def test_a_pose_of_another_dataset_is_not_one(self):
        self.assertIsNone(
            dataset_pose_of_import_path("/World/other_dataset_v1/pick", DATASET)
        )

    async def test_a_taught_pose_is_not_one(self):
        self.assertIsNone(dataset_pose_of_import_path("/World/poses/pick", DATASET))


def _routine(pose_ids, mounting=None) -> dict:
    setup: dict = {"motion_group_model": MODEL, "cycle_time": 12}
    if mounting is not None:
        setup["mounting"] = mounting
    return {
        "command_routine": "up1",
        "dataset": DATASET,
        "name": "up1",
        "motion_group": {"type": "id", "id": MOTION_GROUP},
        "motion_group_setup": setup,
        "commands": [
            {
                "type": "motion_command",
                "target": {"type": "local_pose", "dataset_pose": pose_id},
                "path_type": {"path_definition_name": "PathLine"},
            }
            for pose_id in pose_ids
        ],
    }


def _mounting(position=ZERO, orientation=ZERO) -> dict:
    return {"position": list(position), "orientation": list(orientation)}


class _RecordingKinematics:
    api_client = None
    cell = "cell"

    def __init__(self):
        self.requests: list[dict] = []

    async def joints_for_poses(
        self, model, configured_poses, *, tcp_offset=None, mounting=None
    ):
        self.requests.append(
            {
                "positions": [list(p.pose.position) for p in configured_poses],
                "tcp_offset": tcp_offset,
                "mounting": mounting,
            }
        )
        return [[0.1] * 6 for _ in configured_poses]


class TestMountedRobotWithAnOffsetLink(omni.kit.test.AsyncTestCase):
    """The robot's ``link_0`` is not at the prim the frame is built under."""

    def _dataset(self, poses):
        return _dataset(
            [_frame("base-0", prim_path=ROBOT_PATH)],
            poses,
            [_routine(["p0"], _mounting(position=(200.0, 0.0, 0.0)))],
        )

    async def test_a_plain_pose_lands_in_the_resolved_frame(self):
        stage = _robot_stage("TestMountedRobotWithAnOffsetLink")
        dataset = self._dataset([_pose("p0", "base-0", (500.0, 0.0, 0.0))])
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            result = await import_dataset(dataset, cell="cell", stage=stage)

        self.assertAlmostEqual(1000.0, frames["base-0"].world_pose.pose[0], places=3)
        (pose,) = _imported_poses(stage).values()
        self.assertAlmostEqual(1500.0, _world(stage, pose.GetPath().pathString)[0], 3)
        self.assertEqual(1, result.created_count)

    async def test_an_unmounted_robot_is_placed_by_its_link_too(self):
        stage = _robot_stage("TestUnmountedRobotWithAnOffsetLink")
        dataset = _dataset(
            [_frame("base-0", prim_path=ROBOT_PATH)],
            [_pose("p0", "base-0", (500.0, 0.0, 0.0))],
        )
        with use_stage(stage):
            await import_dataset(dataset, cell="cell", stage=stage)

        (pose,) = _imported_poses(stage).values()
        # The robot is 1000 mm out and its link_0 200 mm further: the pose is in link_0.
        self.assertAlmostEqual(1700.0, _world(stage, pose.GetPath().pathString)[0], 3)


class TestLastPoseOfARobotIsRemoved(omni.kit.test.AsyncTestCase):
    async def test_a_dataset_without_poses_in_the_robot_frame_removes_them(self):
        stage = _robot_stage("TestLastPoseOfARobotIsRemoved")
        frames = [_frame("base-0", prim_path=ROBOT_PATH)]
        first = _dataset(frames, [_pose("p0", "base-0"), _pose("p1", None)])
        second = _dataset(frames, [_pose("p1", None)], revision=2)
        with use_stage(stage):
            result = await import_dataset(first, cell="cell", stage=stage)
            diff = diff_import(second, result.container_path, stage=stage)

        kinds = {entry.name: entry.kind for entry in diff.poses}
        self.assertEqual(DiffKind.REMOVED, kinds["p0"])
        self.assertEqual(DiffKind.UNCHANGED, kinds["p1"])


class TestNativeFramesKeepTheirLinkConvention(omni.kit.test.AsyncTestCase):
    """A dataset exported from a stage stores poses relative to ``link_0`` even when
    its routines carry the mounting of a robot that hangs from the ceiling."""

    def _stage(self) -> Usd.Stage:
        stage = _new_stage("TestNativeFramesKeepTheirLinkConvention")
        robot = _place(stage, ROBOT_PATH, (0.0, 0.0, 2.5))
        UsdGeom.Xformable(robot).AddRotateXOp().Set(180.0)
        wb_schema.MotionGroupAPI.Apply(robot).CreateMotionGroupAttr().Set(MOTION_GROUP)
        return stage

    def _dataset(self):
        return _dataset(
            [],
            [_pose("p0", ROBOT_FRAME, (0.0, 0.0, 700.0))],
            [_routine(["p0"], _mounting(orientation=(math.pi, 0.0, 0.0)))],
        )

    async def test_a_pose_keeps_its_place_in_the_world(self):
        stage = self._stage()
        with use_stage(stage):
            await import_dataset(self._dataset(), cell="cell", stage=stage)

        (pose,) = _imported_poses(stage).values()
        # link_0 hangs at 2500 mm and +700 in its frame points down.
        self.assertAlmostEqual(1800.0, _world(stage, pose.GetPath().pathString)[2], 3)

    async def test_inverse_kinematics_gets_the_target_in_the_mounting_frame(self):
        stage = self._stage()
        dataset = self._dataset()
        kinematics = _RecordingKinematics()
        postured = dataset.poses[0].model_copy(
            update={"kinematic_configuration": anchored_configuration(_configuration())}
        )
        dataset.poses = [postured]
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            await joints_for_dataset_poses(stage, dataset, frames, kinematics, [])

        # The same point, seen from the mounting frame that points the other way.
        self.assertAlmostEqual(-700.0, kinematics.requests[0]["positions"][0][2], 3)
        self.assertAlmostEqual(
            math.pi, kinematics.requests[0]["mounting"].orientation[0], 6
        )


def _configuration():
    from wandelbots_api_client.v2.models import KinematicConfiguration

    return KinematicConfiguration.from_dict(CONFIGURATION)


class TestFramesNobodyUses(omni.kit.test.AsyncTestCase):
    """A frame that no pose is in is still built, so it is anchored like the others."""

    def _dataset(self):
        return _dataset(
            [
                _frame("used", prim_path=FIXTURE_PATH),
                _frame("unused", prim_path=OTHER_PATH),
            ],
            [_pose("p0", "used")],
        )

    async def test_an_unused_frame_is_resolved_like_a_used_one(self):
        stage = _fixture_stage("TestFramesNobodyUses")
        dataset = self._dataset()
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])

        self.assertEqual(OTHER_PATH, frames["unused"].prim_path)

    async def test_the_plan_and_the_import_agree_on_an_unused_frame(self):
        stage = _fixture_stage("TestFramesNobodyUsesImport")
        dataset = self._dataset()
        with use_stage(stage):
            planned = planned_frame_paths(
                stage,
                dataset,
                {"unused": OTHER_PATH, "used": "/World/cell/fixture"},
                "/World",
            )
            await import_dataset(
                dataset,
                cell="cell",
                stage=stage,
                anchors={"unused": OTHER_PATH, "used": "/World/cell/fixture"},
            )

        self.assertEqual(OTHER_PATH, planned["unused"])
        self.assertTrue(stage.GetPrimAtPath(planned["unused"]).IsValid())
        self.assertAlmostEqual(5000.0, _world(stage, planned["unused"])[1], 3)

    async def test_frames_rebuilt_from_the_dataset_raise_no_warning(self):
        stage = _new_stage("TestFramesNobodyUsesQuiet")
        dataset = _dataset([_frame("used"), _frame("unused")], [_pose("p0", "used")])
        warnings: list[str] = []
        with use_stage(stage):
            frames_for_dataset(stage, dataset, warnings)

        self.assertEqual([], warnings)


class TestImportsOfAnEarlierBuild(omni.kit.test.AsyncTestCase):
    """The poses of a saved import are recognised by what they were stamped with."""

    async def _import(self, name: str):
        stage = _new_stage(name)
        taught = _pose("foreign-id", None, (100.0, 0.0, 0.0))
        taught["name"] = "Home"
        dataset = _dataset([], [taught])
        with use_stage(stage):
            result = await import_dataset(dataset, cell="cell", stage=stage)
        (pose,) = _imported_poses(stage).values()
        return stage, dataset, result.container_path, pose

    def _replace(self, stage, pose: Usd.Prim, name: str, stamps: dict) -> None:
        """Rename the pose prim and stamp it as an earlier build would have."""
        parent = pose.GetParent().GetPath().pathString
        world = _world(stage, pose.GetPath().pathString)
        stage.RemovePrim(pose.GetPath())
        legacy = UsdGeom.Xform.Define(stage, f"{parent}/{name}").GetPrim()
        legacy.SetCustomDataByKey("wandelbots", {"type": "POSE"})
        for key, value in stamps.items():
            legacy.SetCustomDataByKey(key, value)
        PrimUtils.set_prim_pose(legacy.GetPath().pathString, WSPose(pose=world), stage)

    async def test_a_stamped_identifier_beats_the_prim_name(self):
        stage, dataset, container, pose = await self._import("TestLegacyStamp")
        self._replace(stage, pose, "Legacy_pose", {POSE_ID_STAMP: "foreign-id"})
        with use_stage(stage):
            diff = diff_import(dataset, container, stage=stage)

        self.assertEqual(
            [("foreign-id", DiffKind.UNCHANGED)],
            [(entry.incoming.dataset_pose, entry.kind) for entry in diff.poses],
        )

    async def test_an_import_without_stamps_is_matched_on_frame_and_name(self):
        stage, dataset, container, pose = await self._import("TestUnstampedImport")
        self._replace(stage, pose, "Home", {})
        with use_stage(stage):
            diff = diff_import(dataset, container, stage=stage)

        self.assertEqual([DiffKind.UNCHANGED], [entry.kind for entry in diff.poses])

    async def test_a_pose_without_a_name_is_still_a_current_import(self):
        stage = _new_stage("TestNamelessPose")
        nameless = _pose("p0", None, (100.0, 0.0, 0.0))
        nameless["name"] = ""
        dataset = _dataset([], [nameless])
        with use_stage(stage):
            result = await import_dataset(dataset, cell="cell", stage=stage)
            diff = diff_import(dataset, result.container_path, stage=stage)

        self.assertEqual([DiffKind.UNCHANGED], [entry.kind for entry in diff.poses])


class TestReimportHonorsTheChosenTargets(omni.kit.test.AsyncTestCase):
    """A merge places the frames on the anchors it is given and records them."""

    def _revisions(self):
        frames = [_frame("table")]
        first = _dataset(frames, [_pose("p0", "table")])
        second = _dataset(
            frames, [_pose("p0", "table"), _pose("p1", "table")], revision=2
        )
        return first, second

    async def _first_import(self, name: str):
        stage = _fixture_stage(name)
        first, second = self._revisions()
        with use_stage(stage):
            result = await import_dataset(
                first, cell="cell", stage=stage, anchors={"table": FIXTURE_PATH}
            )
        return stage, second, result.container_path

    async def test_the_saved_targets_are_used_without_a_choice(self):
        stage, second, container = await self._first_import("TestReimportSaved")
        with use_stage(stage):
            diff = diff_import(second, container, stage=stage)
            await apply_merge(
                second,
                container,
                diff.of_kind(DiffKind.ADDED),
                stage=stage,
            )

        poses = _imported_poses(stage)
        self.assertAlmostEqual(
            3000.0, _world(stage, poses["p1"].GetPath().pathString)[1]
        )

    async def test_a_chosen_target_places_the_added_pose(self):
        stage, second, container = await self._first_import("TestReimportChosen")
        anchors = {"table": OTHER_PATH}
        with use_stage(stage):
            diff = diff_import(second, container, stage=stage, anchors=anchors)
            await apply_merge(
                second, container, diff.poses, stage=stage, anchors=anchors
            )

        poses = _imported_poses(stage)
        self.assertAlmostEqual(
            5000.0, _world(stage, poses["p1"].GetPath().pathString)[1]
        )

    async def test_a_chosen_target_moves_the_poses_that_were_imported_before(self):
        stage, second, container = await self._first_import("TestReimportMoves")
        anchors = {"table": OTHER_PATH}
        with use_stage(stage):
            diff = diff_import(second, container, stage=stage, anchors=anchors)

        kinds = {entry.name: entry.kind for entry in diff.poses}
        self.assertEqual(DiffKind.CHANGED, kinds["p0"])
        self.assertEqual(DiffKind.ADDED, kinds["p1"])

    async def test_the_choice_is_what_the_next_merge_starts_from(self):
        stage, second, container = await self._first_import("TestReimportRemembers")
        anchors = {"table": OTHER_PATH}
        with use_stage(stage):
            merged = await apply_merge(
                second, container, [], stage=stage, anchors=anchors
            )

            self.assertEqual(anchors, frame_anchors_of(merged.container_path, stage))


class TestMergeMovesFrames(omni.kit.test.AsyncTestCase):
    """A frame that moved between revisions takes its poses with it, unless the user
    left a pose out of the merge."""

    async def _merge(self, name: str, accept):
        stage = _new_stage(name)
        poses = [
            _pose("a", "table", (500.0, 0.0, 0.0)),
            _pose("b", "table", (600.0, 0.0, 0.0)),
        ]
        first = _dataset([_frame("table", position=(1000.0, 0.0, 0.0))], poses)
        second = _dataset(
            [_frame("table", position=(2000.0, 0.0, 0.0))], poses, revision=2
        )
        with use_stage(stage):
            result = await import_dataset(first, cell="cell", stage=stage)
            diff = diff_import(second, result.container_path, stage=stage)
            accepted = [entry for entry in diff.poses if entry.name in accept]
            await apply_merge(second, result.container_path, accepted, stage=stage)
        return stage, {
            name: _world(stage, prim.GetPath().pathString)[0]
            for name, prim in _imported_poses(stage).items()
        }

    async def test_an_accepted_pose_follows_its_moved_frame(self):
        _, worlds = await self._merge("TestMergeMovesFramesAll", {"a", "b"})

        self.assertAlmostEqual(2500.0, worlds["a"], places=3)
        self.assertAlmostEqual(2600.0, worlds["b"], places=3)

    async def test_a_pose_left_out_of_the_merge_stays_where_it_was(self):
        _, worlds = await self._merge("TestMergeMovesFramesSome", {"a"})

        self.assertAlmostEqual(2500.0, worlds["a"], places=3)
        self.assertAlmostEqual(1600.0, worlds["b"], places=3)

    async def test_the_frame_itself_is_where_the_dataset_puts_it(self):
        stage, _ = await self._merge("TestMergeMovesFramesPrim", {"a", "b"})

        (frame,) = [prim for prim in stage.Traverse() if prim.GetName() == "table"]
        self.assertAlmostEqual(2000.0, _world(stage, frame.GetPath().pathString)[0], 3)


class TestExistingImportBelongsToItsOrigin(omni.kit.test.AsyncTestCase):
    """A dataset slug is only unique within one cell of one instance."""

    async def _two_imports(self, name: str):
        stage = _new_stage(name)
        dataset = _dataset([], [_pose("p0", None)])
        with use_stage(stage):
            first = await import_dataset(
                dataset, cell="cell-a", host="http://a", stage=stage
            )
            second = await import_dataset(
                dataset, cell="cell-b", host="http://b", stage=stage
            )
        return stage, first.container_path, second.container_path

    async def test_the_import_of_the_same_origin_is_found(self):
        stage, first, second = await self._two_imports("TestOriginFound")
        with use_stage(stage):
            self.assertEqual(
                first,
                find_existing_import(DATASET, stage, host="http://a", cell="cell-a"),
            )
            self.assertEqual(
                second,
                find_existing_import(DATASET, stage, host="http://b", cell="cell-b"),
            )

    async def test_another_cell_of_the_same_slug_is_not_an_earlier_import(self):
        stage, _, _ = await self._two_imports("TestOriginOtherCell")
        with use_stage(stage):
            self.assertIsNone(
                find_existing_import(DATASET, stage, host="http://a", cell="cell-c")
            )
            self.assertIsNone(
                find_existing_import(DATASET, stage, host="http://c", cell="cell-a")
            )

    async def test_without_an_origin_the_slug_alone_decides(self):
        stage, first, _ = await self._two_imports("TestOriginSlugOnly")
        with use_stage(stage):
            self.assertEqual(first, find_existing_import(DATASET, stage))


class TestImportToReplace(omni.kit.test.AsyncTestCase):
    """An import goes into the earlier container of its dataset, so same-named poses
    and frames are overwritten rather than added again."""

    async def _import(self, stage, revision: int, host: str = "http://a") -> str:
        dataset = _dataset([], [_pose("p0", None)], revision=revision)
        with use_stage(stage):
            result = await import_dataset(
                dataset, cell="cell-a", host=host, stage=stage
            )
        return result.container_path

    async def test_an_import_from_another_instance_is_replaced(self):
        stage = _new_stage("TestReplaceOtherInstance")
        container = await self._import(stage, 1)

        found = find_import_to_replace(
            DATASET, stage, host="http://c", cell="cell-c", parent_path="/World"
        )

        self.assertEqual(container, found)

    async def test_the_highest_version_of_an_unstamped_container_is_replaced(self):
        stage = _new_stage("TestReplaceUnstamped")
        older = await self._import(stage, 1)
        newer = await self._import(stage, 3)
        for path in (older, newer):
            stage.GetPrimAtPath(path).ClearCustomDataByKey(DATASET_CUSTOM_DATA)

        found = find_import_to_replace(
            DATASET, stage, host="http://a", cell="cell-a", parent_path="/World"
        )

        self.assertTrue(newer.endswith("_v3"))
        self.assertEqual(newer, found)

    async def test_a_folder_that_only_has_the_name_of_an_import_is_left_alone(self):
        stage = _new_stage("TestReplaceUserFolder")
        folder = f"/World/{DATASET.replace('-', '_')}_v9"
        UsdGeom.Xform.Define(stage, folder)
        UsdGeom.Xform.Define(stage, f"{folder}/my_own_prim")

        found = find_import_to_replace(
            DATASET, stage, host="http://a", cell="cell-a", parent_path="/World"
        )

        self.assertIsNone(found)

    async def test_an_import_container_tells_the_version_it_holds(self):
        stage = _new_stage("TestImportedRevision")
        container = await self._import(stage, 3)
        self.assertEqual(3, imported_revision(container, stage))

        # Without the record of its import, the name still tells.
        stage.GetPrimAtPath(container).ClearCustomDataByKey(DATASET_CUSTOM_DATA)
        self.assertEqual(3, imported_revision(container, stage))
        self.assertIsNone(imported_revision("/World/nothing_here", stage))

    async def test_a_container_of_another_dataset_is_not_replaced(self):
        stage = _new_stage("TestReplaceOtherDataset")
        container = await self._import(stage, 1)
        stage.GetPrimAtPath(container).ClearCustomDataByKey(DATASET_CUSTOM_DATA)

        found = find_import_to_replace(
            "painting-cell", stage, host="http://a", cell="cell-a", parent_path="/World"
        )

        self.assertIsNone(found)


ROUTINE_TCP = {"position": [0.0, 0.0, 150.0], "orientation": ZERO}


def _postured(pose: dict) -> dict:
    return {**pose, "kinematic_configuration": specified(CONFIGURATION)}


class TestTheTcpAPoseNames(omni.kit.test.AsyncTestCase):
    """A pose is solved for the TCP it names. The offset of a routine that moves to it
    stands in only for a TCP the robot does not have."""

    async def _solve(self, dataset):
        stage = _robot_stage("TestTheTcpAPoseNames")
        kinematics = _RecordingKinematics()
        warnings: list[str] = []
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            joints = await joints_for_dataset_poses(
                stage, dataset, frames, kinematics, warnings
            )
        return kinematics.requests, joints, warnings

    def _dataset(self, tcp: str, routines=()):
        pose = _postured(_pose("p0", ROBOT_FRAME, (100.0, 0.0, 0.0), tcp=tcp))
        # A routine for another pose still names the robot model.
        return _dataset([], [pose], list(routines) or [_routine(["elsewhere"])])

    async def test_a_pose_on_the_flange_is_solved_for_the_flange(self):
        requests, joints, _ = await self._solve(self._dataset("Flange"))

        self.assertEqual([0.0, 0.0, 0.0], list(requests[0]["tcp_offset"].position))
        self.assertIn("p0", joints)

    async def test_an_offset_in_the_routine_stands_in_for_a_tcp_the_robot_lacks(self):
        routine = _routine(["p0"])
        routine["motion_group_setup"]["tcp_offset"] = ROUTINE_TCP

        requests, joints, _ = await self._solve(self._dataset("grip", [routine]))

        self.assertEqual([0.0, 0.0, 150.0], list(requests[0]["tcp_offset"].position))
        self.assertIn("p0", joints)

    async def test_the_flange_wins_over_an_offset_in_the_routine(self):
        routine = _routine(["p0"])
        routine["motion_group_setup"]["tcp_offset"] = ROUTINE_TCP

        requests, _, _ = await self._solve(self._dataset("Flange", [routine]))

        self.assertEqual([0.0, 0.0, 0.0], list(requests[0]["tcp_offset"].position))

    def _unknown_tcp_dataset(self, routines=()):
        pose = _postured(_pose("p0", ROBOT_FRAME, (100.0, 0.0, 0.0)))
        pose["metadata"] = {UNKNOWN_TCP_KEY: "true"}
        return _dataset([], [pose], list(routines) or [_routine(["elsewhere"])])

    async def test_a_routine_offset_wins_for_a_tcp_the_dataset_does_not_state(self):
        routine = _routine(["p0"])
        routine["motion_group_setup"]["tcp_offset"] = ROUTINE_TCP

        requests, _, _ = await self._solve(self._unknown_tcp_dataset([routine]))

        self.assertEqual([0.0, 0.0, 150.0], list(requests[0]["tcp_offset"].position))

    async def test_a_tcp_the_dataset_does_not_state_is_the_flange_without_a_routine(
        self,
    ):
        requests, joints, _ = await self._solve(self._unknown_tcp_dataset())

        self.assertEqual([0.0, 0.0, 0.0], list(requests[0]["tcp_offset"].position))
        self.assertIn("p0", joints)

    async def test_a_tcp_the_robot_does_not_have_gets_no_joints(self):
        requests, joints, warnings = await self._solve(self._dataset("grip"))

        self.assertEqual([], requests)
        self.assertNotIn("p0", joints)
        self.assertTrue(any("'grip'" in warning for warning in warnings), warnings)


class TestChoosingTheTcpOfAGhost(omni.kit.test.AsyncTestCase):
    def _sources(self):
        # A TCP source holds the flange seen from the TCP, as the stage reader gives it.
        return [
            TCPSource(
                name="tcp_grip",
                prim_path="/tool/tcp_grip",
                value=WSPose(pose=[0.0, 0.0, -95.0, 0.0, 0.0, 0.0]),
            ),
            TCPSource(
                name="tcp_long",
                prim_path="/tool/tcp_long",
                value=WSPose(pose=[0.0, 0.0, -150.0, 0.0, 0.0, 0.0]),
            ),
        ]

    async def test_the_tcp_with_the_solved_offset_is_chosen(self):
        offset = WSPose(pose=[0.0, 0.0, 150.0, 0.0, 0.0, 0.0]).to_nova_pose()

        chosen = matching_tcp(self._sources(), offset)

        self.assertEqual("/tool/tcp_long", chosen.prim_path)

    async def test_no_tcp_is_chosen_when_none_has_the_offset(self):
        offset = WSPose(pose=[0.0, 0.0, 151.0, 0.0, 0.0, 0.0]).to_nova_pose()

        self.assertIsNone(matching_tcp(self._sources(), offset))

    async def test_a_tilted_tcp_is_not_a_straight_one(self):
        offset = WSPose(pose=[0.0, 0.0, 95.0, 0.0, 0.1, 0.0]).to_nova_pose()

        self.assertIsNone(matching_tcp(self._sources(), offset))


class TestBuiltFramesAreStamped(omni.kit.test.AsyncTestCase):
    """A publish reads the frames an import built from the stage, and only those."""

    async def test_a_built_frame_carries_its_identifier_and_an_anchor_does_not(self):
        stage = _fixture_stage("TestBuiltFramesAreStamped")
        frames = [
            _frame("fixture", prim_path=FIXTURE_PATH),
            _frame("table", reference="fixture", position=(500.0, 0.0, 0.0)),
        ]
        dataset = _dataset(frames, [_pose("p0", "table")])
        with use_stage(stage):
            await import_dataset(dataset, cell="cell", stage=stage)

        (table,) = [prim for prim in stage.Traverse() if prim.GetName() == "table"]
        self.assertEqual("table", table.GetCustomDataByKey(FRAME_BUILT_STAMP))
        fixture = stage.GetPrimAtPath(FIXTURE_PATH)
        self.assertIsNone(fixture.GetCustomDataByKey(FRAME_BUILT_STAMP))


class TestMergeComparesThePosture(omni.kit.test.AsyncTestCase):
    """The posture is read back from the imported prim, so only a real change in it
    counts as a change."""

    async def _diff(self, name: str, second_configuration: dict):
        stage = _new_stage(name)
        frames = [_frame("table", position=(1000.0, 0.0, 0.0))]
        pose = _postured(_pose("p0", "table", (500.0, 0.0, 0.0)))
        first = _dataset(frames, [pose])
        changed = {**pose, "kinematic_configuration": specified(second_configuration)}
        second = _dataset(frames, [changed], revision=2)
        with use_stage(stage):
            result = await import_dataset(first, cell="cell", stage=stage)
            diff = diff_import(second, result.container_path, stage=stage)
        return {entry.name: entry.kind for entry in diff.poses}

    async def test_the_same_posture_is_unchanged(self):
        kinds = await self._diff("TestMergeComparesThePostureSame", CONFIGURATION)

        self.assertEqual(DiffKind.UNCHANGED, kinds["p0"])

    async def test_another_posture_is_a_change(self):
        other = {
            **CONFIGURATION,
            "kinematic_branch": {
                **CONFIGURATION["kinematic_branch"],
                "elbow_branch": "UP",
            },
        }
        kinds = await self._diff("TestMergeComparesThePostureOther", other)

        self.assertEqual(DiffKind.CHANGED, kinds["p0"])


async def _robot_with_tool() -> Usd.Stage:
    """The robot of :func:`_robot_stage` with a flange that is turned and a gripper
    whose TCPs sit 95 mm (``tcp_grip``) and 150 mm (``tcp_long``) out along the
    flange's z axis, on the stage of the USD context.

    The TCPs of a tool are read from the context stage, so the robot is built there. The
    tool hangs from the robot by a physics joint, as a real one does, and the flange is
    turned, so a TCP read the wrong way round shows up in sign and direction.
    """
    await omni.usd.get_context().new_stage_async()
    stage = _add_robot(_prepare(omni.usd.get_context().get_stage()))
    link_6 = _place(stage, f"{ROBOT_PATH}/link_6", (0.5, 0.0, 0.8))
    UsdPhysics.RigidBodyAPI.Apply(link_6)
    flange = UsdGeom.Xformable(
        UsdGeom.Xform.Define(stage, f"{link_6.GetPath()}/tcp_flange")
    )
    flange.AddRotateYOp().Set(90.0)
    tool = UsdGeom.Xform.Define(stage, "/World/gripper").GetPrim()
    body = UsdGeom.Xformable(UsdGeom.Xform.Define(stage, "/World/gripper/body"))
    # The gripper body sits where the flange is: 1.5 m, 0, 0.8 m, turned 90 deg about y.
    body.AddTranslateOp().Set(Gf.Vec3d(1.5, 0.0, 0.8))
    body.AddRotateYOp().Set(90.0)
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    _place(stage, "/World/gripper/body/tcp_grip", (0.0, 0.0, 0.095))
    _place(stage, "/World/gripper/body/tcp_long", (0.0, 0.0, 0.150))
    joint = UsdPhysics.FixedJoint.Define(stage, "/World/gripper/mount")
    joint.CreateBody0Rel().SetTargets([link_6.GetPath()])
    joint.CreateBody1Rel().SetTargets([body.GetPath()])
    wb_schema.ToolAPI.Apply(tool).CreateLinkBodyRel().SetTargets([body.GetPath()])
    return stage


class TestTcpOfARealTool(omni.kit.test.AsyncTestCase):
    """The TCP read from a tool on the stage is the offset NOVA expects: the TCP seen
    from the flange, here 95 mm along the flange's z axis."""

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()

    def _dataset(self, tcp: str = "grip", routine: Optional[dict] = None):
        # Without a routine that moves to the pose, one for another pose names the
        # robot model.
        return _dataset(
            [],
            [_postured(_pose("p0", ROBOT_FRAME, (100.0, 0.0, 0.0), tcp=tcp))],
            [routine or _routine(["elsewhere"])],
        )

    async def test_the_tool_of_the_robot_gives_the_offset_from_the_flange(self):
        stage = await _robot_with_tool()
        with use_stage(stage):
            offset = named_tcp_offset(stage, ROBOT_PATH, "grip")

        self._assert_offset(offset, [0.0, 0.0, 95.0])

    async def test_inverse_kinematics_gets_that_offset(self):
        stage = await _robot_with_tool()
        dataset = self._dataset()
        kinematics = _RecordingKinematics()
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            await joints_for_dataset_poses(stage, dataset, frames, kinematics, [])

        self._assert_offset(kinematics.requests[0]["tcp_offset"], [0.0, 0.0, 95.0])

    async def test_a_pose_in_a_folder_beside_the_robot_is_solved_for_the_tool(self):
        """The folder is no robot's own frame; the pose names its robot instead."""
        stage = await _robot_with_tool()
        pose = _postured(_pose("p0", "poses", (100.0, 0.0, 0.0), tcp="grip"))
        pose["metadata"] = {MOTION_GROUP_KEY: MOTION_GROUP}
        dataset = _dataset([_frame("poses")], [pose], [_routine(["elsewhere"])])
        kinematics = _RecordingKinematics()
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            await joints_for_dataset_poses(stage, dataset, frames, kinematics, [])

        self._assert_offset(kinematics.requests[0]["tcp_offset"], [0.0, 0.0, 95.0])

    async def test_a_routine_with_that_offset_finds_the_tcp_of_the_tool(self):
        stage = await _robot_with_tool()
        offset = WSPose(pose=[0.0, 0.0, 95.0, 0.0, 0.0, 0.0]).to_nova_pose()
        with use_stage(stage):
            sources = GhostObjectUtils.get_all_tcp_sources(
                stage.GetPrimAtPath("/World/gripper")
            )
            chosen = matching_tcp(sources, offset)

        self.assertIsNotNone(chosen)
        self.assertEqual("/World/gripper/body/tcp_grip", chosen.prim_path)

    async def test_a_pose_that_names_a_tcp_is_solved_for_that_one(self):
        stage = await _robot_with_tool()
        dataset = self._dataset("long", _routine(["p0"]))
        kinematics = _RecordingKinematics()
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            await joints_for_dataset_poses(stage, dataset, frames, kinematics, [])

        self._assert_offset(kinematics.requests[0]["tcp_offset"], [0.0, 0.0, 150.0])

    async def _solve_for_named_tcp(self, tcp_name: str):
        stage = await _robot_with_tool()
        dataset = self._dataset(tcp_name, _routine(["p0"]))
        kinematics = _RecordingKinematics()
        warnings: list[str] = []
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            joints = await joints_for_dataset_poses(
                stage, dataset, frames, kinematics, warnings
            )
        return kinematics.requests, joints, warnings

    async def test_a_pose_taught_on_the_flange_is_solved_for_the_flange(self):
        for tcp_name in ("Flange", "flange", "tcp_flange"):
            with self.subTest(tcp_name=tcp_name):
                requests, _, _ = await self._solve_for_named_tcp(tcp_name)

                self._assert_offset(requests[0]["tcp_offset"], [0.0, 0.0, 0.0])

    async def test_a_tcp_the_robot_does_not_have_is_not_replaced_by_another(self):
        requests, joints, warnings = await self._solve_for_named_tcp("welder")

        self.assertEqual([], requests)
        self.assertNotIn("p0", joints)
        self.assertTrue(any("'welder'" in warning for warning in warnings), warnings)

    async def test_a_pose_taught_on_the_flange_is_not_solved_for_the_tool(self):
        """NOVA 26.9 names the TCP on the pose; the tool on the stage does not count."""
        stage = await _robot_with_tool()
        pose = _postured(_pose("p0", ROBOT_FRAME, (100.0, 0.0, 0.0), tcp="Flange"))
        dataset = _dataset([], [pose], [_routine(["elsewhere"])])
        kinematics = _RecordingKinematics()
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            await joints_for_dataset_poses(stage, dataset, frames, kinematics, [])

        self._assert_offset(kinematics.requests[0]["tcp_offset"], [0.0, 0.0, 0.0])

    async def test_the_tcp_of_the_pose_wins_over_the_offset_of_its_routine(self):
        stage = await _robot_with_tool()
        routine = _routine(["p0"])
        routine["motion_group_setup"]["tcp_offset"] = {
            "position": [0.0, 0.0, 95.0],
            "orientation": ZERO,
        }
        pose = _postured(_pose("p0", ROBOT_FRAME, (100.0, 0.0, 0.0), tcp="long"))
        dataset = _dataset([], [pose], [routine])
        kinematics = _RecordingKinematics()
        with use_stage(stage):
            frames = frames_for_dataset(stage, dataset, [])
            await joints_for_dataset_poses(stage, dataset, frames, kinematics, [])

        self._assert_offset(kinematics.requests[0]["tcp_offset"], [0.0, 0.0, 150.0])

    def _assert_offset(self, offset, position):
        self.assertIsNotNone(offset)
        for actual, expected in zip(offset.position, position):
            self.assertAlmostEqual(expected, actual, places=3)
        for value in offset.orientation:
            self.assertAlmostEqual(0.0, value, places=4)


class TestImportsMakePlainPoses(omni.kit.test.AsyncTestCase):
    """An import never builds a ghost; a pose it solved keeps its joint values."""

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()

    async def test_a_solved_pose_is_a_plain_pose_with_its_joint_values(self):
        stage = await _robot_with_tool()
        pose = _postured(_pose("p0", "poses", (100.0, 0.0, 0.0), tcp="grip"))
        pose["metadata"] = {MOTION_GROUP_KEY: MOTION_GROUP}
        dataset = _dataset([_frame("poses")], [pose], [_routine(["elsewhere"])])
        with use_stage(stage):
            await import_dataset(
                dataset, cell="cell", stage=stage, kinematics=_RecordingKinematics()
            )

        prim = _imported_poses(stage)["p0"]
        self.assertFalse(GhostObjectUtils.is_ghost_object(prim))
        joints = GhostObjectUtils.read_preferred_configuration(prim).joint_values
        self.assertEqual(6, len(joints))
        for value in joints:
            self.assertAlmostEqual(0.1, value, places=6)


class TestMergeKeepsResetStackPosesInPlace(omni.kit.test.AsyncTestCase):
    """A pose that ignores its parent's transform (resetXformStack) is not moved by a
    merge that leaves it out, whether or not its frame moves."""

    async def _merge(self, name: str, second_frame_x: float):
        stage = _new_stage(name)
        poses = [_pose("a", "table", (500.0, 0.0, 0.0))]
        first = _dataset([_frame("table", position=(1000.0, 0.0, 0.0))], poses)
        second = _dataset(
            [_frame("table", position=(second_frame_x, 0.0, 0.0))], poses, revision=2
        )
        with use_stage(stage):
            result = await import_dataset(first, cell="cell", stage=stage)
            (pose,) = _imported_poses(stage).values()
            path = pose.GetPath().pathString
            UsdGeom.Xformable(pose).SetResetXformStack(True)
            PrimUtils.set_prim_pose(
                path, WSPose(pose=[1500.0, 0.0, 0.0, 0.0, 0.0, 0.0]), stage
            )
            before = _world(stage, path)[0]
            merged = await apply_merge(second, result.container_path, [], stage=stage)
            # The merge renames the container to revision 2.
            path = path.replace(result.container_path, merged.container_path, 1)
            return before, _world(stage, path)[0]

    async def test_a_merge_that_changes_nothing_moves_nothing(self):
        before, after = await self._merge("TestResetStackNoOp", 1000.0)

        self.assertAlmostEqual(1500.0, before, places=3)
        self.assertAlmostEqual(1500.0, after, places=3)

    async def test_a_pose_left_out_stays_when_its_frame_moves(self):
        _, after = await self._merge("TestResetStackFrameMoved", 2000.0)

        self.assertAlmostEqual(1500.0, after, places=3)


class TestImportsSharingAnAnchor(omni.kit.test.AsyncTestCase):
    """Two datasets whose frames sit on the same prim keep their poses apart, even when
    the poses have the same identifier."""

    def _dataset_named(self, slug: str, x: float, frame: str = "fixture"):
        dataset = _dataset(
            [
                _frame("fixture", prim_path=FIXTURE_PATH),
                _frame("base-1", reference="fixture", position=(0.0, 0.0, 100.0)),
            ],
            [_pose("p0", frame, (x, 0.0, 0.0))],
        )
        return dataset.model_copy(
            update={
                "dataset": slug,
                "poses": [
                    p.model_copy(update={"dataset": slug}) for p in dataset.poses
                ],
            }
        )

    async def _import_both(self, name: str, frame: str = "fixture"):
        stage = _fixture_stage(name)
        first = self._dataset_named("first-dataset", 100.0, frame)
        second = self._dataset_named("second-dataset", 200.0, frame)
        with use_stage(stage):
            a = await import_dataset(first, cell="cell", stage=stage)
            b = await import_dataset(second, cell="cell", stage=stage)
        return stage, first, a.container_path, b.container_path

    def _owned_by(self, stage: Usd.Stage, container: str) -> list[Usd.Prim]:
        return [
            prim
            for prim in stage.Traverse()
            if prim.GetCustomDataByKey(IMPORT_CONTAINER_CUSTOM_DATA) == container
        ]

    async def test_each_import_keeps_its_own_pose(self):
        stage, _, first, second = await self._import_both("TestSharedAnchorBoth")

        (pose_a,) = self._owned_by(stage, first)
        (pose_b,) = self._owned_by(stage, second)
        self.assertNotEqual(pose_a.GetPath(), pose_b.GetPath())
        self.assertAlmostEqual(100.0, _world(stage, pose_a.GetPath().pathString)[0], 3)
        self.assertAlmostEqual(200.0, _world(stage, pose_b.GetPath().pathString)[0], 3)

    async def test_the_first_import_still_finds_its_pose_unchanged(self):
        stage, dataset, first, _ = await self._import_both("TestSharedAnchorDiff")
        with use_stage(stage):
            diff = diff_import(dataset, first, stage=stage)

        self.assertEqual(
            [("p0", DiffKind.UNCHANGED)],
            [(entry.name, entry.kind) for entry in diff.poses],
        )

    async def test_poses_in_a_frame_built_on_the_shared_prim_stay_apart_too(self):
        stage, dataset, first, second = await self._import_both(
            "TestSharedAnchorBuilt", "base-1"
        )
        with use_stage(stage):
            diff = diff_import(dataset, first, stage=stage)

        (pose_a,) = self._owned_by(stage, first)
        (pose_b,) = self._owned_by(stage, second)
        self.assertNotEqual(pose_a.GetParent().GetPath(), pose_b.GetParent().GetPath())
        # Each import built its own frame, 100 mm above the fixture.
        self.assertAlmostEqual(100.0, _world(stage, pose_a.GetPath().pathString)[2], 3)
        self.assertEqual(
            "base-1", pose_a.GetParent().GetCustomDataByKey(FRAME_BUILT_STAMP)
        )
        self.assertEqual(
            [("p0", DiffKind.UNCHANGED)],
            [(entry.name, entry.kind) for entry in diff.poses],
        )

    async def _import_into_two_parents(self, name: str, frame: str = "fixture"):
        """The same dataset imported under two parents, so both containers have the
        same name."""
        stage = _fixture_stage(name)
        containers = []
        with use_stage(stage):
            for parent, x in (("/World/A", 100.0), ("/World/B", 200.0)):
                UsdGeom.Xform.Define(stage, parent)
                dataset = self._dataset_named("review-dataset", x, frame)
                result = await import_dataset(
                    dataset, cell="cell", stage=stage, root_path=parent
                )
                containers.append(result.container_path)
        return stage, containers

    async def test_imports_of_the_same_name_in_two_parents_keep_their_own_pose(self):
        stage, (first, second) = await self._import_into_two_parents(
            "TestSharedAnchorSameName"
        )

        self.assertEqual(first.rsplit("/", 1)[-1], second.rsplit("/", 1)[-1])
        (pose_a,) = self._owned_by(stage, first)
        (pose_b,) = self._owned_by(stage, second)
        self.assertAlmostEqual(100.0, _world(stage, pose_a.GetPath().pathString)[0], 3)
        self.assertAlmostEqual(200.0, _world(stage, pose_b.GetPath().pathString)[0], 3)

    async def test_frames_built_by_imports_of_the_same_name_stay_apart(self):
        stage, (first, second) = await self._import_into_two_parents(
            "TestSharedAnchorSameNameBuilt", "base-1"
        )

        (pose_a,) = self._owned_by(stage, first)
        (pose_b,) = self._owned_by(stage, second)
        self.assertNotEqual(pose_a.GetParent().GetPath(), pose_b.GetParent().GetPath())

    async def test_a_pose_still_moves_with_the_prim_it_sits_on(self):
        stage, _, first, _ = await self._import_both("TestSharedAnchorMoves")
        (pose_a,) = self._owned_by(stage, first)
        fixture = UsdGeom.Xformable(stage.GetPrimAtPath(FIXTURE_PATH))
        fixture.GetOrderedXformOps()[0].Set(Gf.Vec3d(1.0, 3.0, 0.0))

        self.assertAlmostEqual(1100.0, _world(stage, pose_a.GetPath().pathString)[0], 3)


class TestBuiltFramesNameTheFrameTheyHangFrom(omni.kit.test.AsyncTestCase):
    """A publish of an import names the frame each built frame hangs from, through the
    group of the import and through the offset of an anchored frame."""

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()

    async def _published_frames(self, built, dataset):
        # The publish reads world poses from the open stage, so the scene is moved there.
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        stage.GetRootLayer().TransferContent(built.GetRootLayer())
        await import_dataset(dataset, cell="cell", stage=stage)
        (source,) = collect_pose_sources(stage).sources
        return source.dataset_frame_poses

    async def test_a_frame_built_on_a_fixture_hangs_from_the_fixture_frame(self):
        stage = _fixture_stage("TestBuiltOnFixture")
        frames = [
            _frame("fixture", prim_path=FIXTURE_PATH),
            _frame("table", reference="fixture", position=(500.0, 0.0, 0.0)),
        ]
        dataset = _dataset(frames, [_pose("p0", "table")])

        published = await self._published_frames(stage, dataset)

        self.assertEqual("fixture", published["table"].stage_reference)
        self.assertNotIn("fixture", published)

    async def test_a_frame_below_an_offset_robot_frame_hangs_from_the_robot_frame(self):
        stage = _robot_stage("TestBuiltBelowOffsetRobot")
        frames = [
            _frame("base-0", prim_path=ROBOT_PATH),
            _frame("kbase", reference="base-0", position=(300.0, 0.0, 0.0)),
        ]
        dataset = _dataset(frames, [_pose("p0", "kbase")])

        published = await self._published_frames(stage, dataset)

        self.assertEqual("base-0", published["kbase"].stage_reference)
        # The offset of the anchored robot frame is no definition of its own.
        self.assertNotIn("base-0", published)


class TestNothingIsImportedIntoARobot(omni.kit.test.AsyncTestCase):
    """Frames and poses anchored on a robot, or on a part of it, are built beside the
    robot. The motion group prim keeps only what it had."""

    async def tearDown(self):
        # The import leaves its in-memory stage on the usd context. It has no render
        # products, so the next test that renders a frame logs hydra errors on Kit 107.
        await omni.usd.get_context().new_stage_async()

    def _robot_descendants(self, stage: Usd.Stage) -> set[str]:
        robot = stage.GetPrimAtPath(ROBOT_PATH)
        return {
            prim.GetPath().pathString
            for prim in Usd.PrimRange(robot)
            if prim.GetPath() != robot.GetPath()
        }

    async def _import(self, stage: Usd.Stage, anchor: str):
        frames = [
            _frame("base-0", prim_path=anchor),
            _frame("kbase", reference="base-0", position=(300.0, 0.0, 0.0)),
        ]
        dataset = _dataset(
            frames,
            [_pose("p0", "base-0", (500.0, 0.0, 0.0)), _pose("p1", "kbase")],
        )
        with use_stage(stage):
            await import_dataset(dataset, cell="cell", stage=stage)
        return _imported_poses(stage)

    async def test_the_poses_in_the_robot_frame_sit_beside_the_robot(self):
        stage = _robot_stage("TestPosesBesideTheRobot")
        before = self._robot_descendants(stage)

        poses = await self._import(stage, ROBOT_PATH)

        self.assertEqual(before, self._robot_descendants(stage))
        for pose in poses.values():
            group = pose.GetPath().GetPrefixes()[2]
            self.assertTrue(group.name.startswith("_import__"), pose.GetPath())
        # The robot is 1000 mm out and its link_0 200 mm further.
        self.assertAlmostEqual(
            1700.0, _world(stage, poses["p0"].GetPath().pathString)[0], 3
        )
        self.assertAlmostEqual(
            1500.0, _world(stage, poses["p1"].GetPath().pathString)[0], 3
        )

    async def test_a_scaled_parent_does_not_scale_the_poses_beside_the_robot(self):
        stage = _robot_stage("TestPosesBesideAScaledRobot", link_0_offset=ZERO)
        UsdGeom.Xformable(stage.GetPrimAtPath("/World/cell")).AddScaleOp().Set(
            Gf.Vec3d(2.0, 2.0, 2.0)
        )

        poses = await self._import(stage, ROBOT_PATH)

        # The robot is 1 m out in a cell scaled by 2, so its base is 2000 mm out.
        self.assertAlmostEqual(
            2500.0, _world(stage, poses["p0"].GetPath().pathString)[0], 3
        )
        self.assertAlmostEqual(
            2300.0, _world(stage, poses["p1"].GetPath().pathString)[0], 3
        )

    async def test_a_sheared_parent_does_not_distort_the_poses_beside_the_robot(self):
        stage = _new_stage("TestPosesBesideAShearedRobot")
        cell = UsdGeom.Xformable(stage.GetPrimAtPath("/World/cell"))
        # Turned, then stretched along x: no scale and rotation alone undo that.
        cell.AddScaleOp().Set(Gf.Vec3d(2.0, 1.0, 1.0))
        cell.AddRotateZOp().Set(45.0)
        _add_robot(stage, link_0_offset=ZERO)

        poses = await self._import(stage, ROBOT_PATH)

        # link_0 sits on the robot prim, whose pose is read without physics.
        base = _world(stage, ROBOT_PATH)
        expected = compose_pose(base, [500.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        placed = _world(stage, poses["p0"].GetPath().pathString)
        for axis in range(3):
            self.assertAlmostEqual(expected[axis], placed[axis], 3)

    async def test_a_mirrored_parent_does_not_mirror_the_poses_beside_the_robot(self):
        stage = _new_stage("TestPosesBesideAMirroredRobot")
        UsdGeom.Xformable(stage.GetPrimAtPath("/World/cell")).AddScaleOp().Set(
            Gf.Vec3d(-1.0, 1.0, 1.0)
        )
        _add_robot(stage, link_0_offset=ZERO)
        dataset = _dataset(
            [_frame("base-0", prim_path=ROBOT_PATH)],
            [_pose("p0", "base-0", (500.0, 100.0, 0.0))],
        )

        with use_stage(stage):
            await import_dataset(dataset, cell="cell", stage=stage)

        # The pose sits where the robot's pose, as the import reads it, puts it.
        expected = compose_pose(
            _world(stage, ROBOT_PATH), [500.0, 100.0, 0.0, 0.0, 0.0, 0.0]
        )
        placed = _world(stage, _imported_poses(stage)["p0"].GetPath().pathString)
        for axis in range(3):
            self.assertAlmostEqual(expected[axis], placed[axis], 3)

    async def test_poses_inside_a_robot_are_reported_when_published(self):
        stage = _robot_stage("TestPosesInsideTheRobotReported")
        _place(stage, f"{ROBOT_PATH}/poses_inside", ZERO)
        for name in ("pick", "place"):
            pose = _place(stage, f"{ROBOT_PATH}/poses_inside/{name}", ZERO)
            pose.SetCustomDataByKey("wandelbots", {"type": "POSE"})

        warnings = collect_pose_sources(stage).warnings

        self.assertTrue(
            any(f"2 poses sit inside the robot {ROBOT_PATH}" in w for w in warnings),
            warnings,
        )

    async def test_a_pose_beside_the_robot_is_published_in_the_robot_frame(self):
        built = _robot_stage("TestPublishedBesideTheRobot")
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        stage.GetRootLayer().TransferContent(built.GetRootLayer())
        await import_dataset(
            _dataset(
                [_frame("base-0", prim_path=ROBOT_PATH)],
                [_pose("p0", "base-0", (500.0, 0.0, 0.0))],
            ),
            cell="cell",
            stage=stage,
        )

        (source,) = collect_pose_sources(stage).sources

        self.assertEqual("base-0", source.dataset_frame)
        self.assertAlmostEqual(1200.0, source.dataset_frame_world_pose.pose[0], 3)


class TestTheTcpTravelsWithThePose(omni.kit.test.AsyncTestCase):
    """The TCP a pose names is kept on its prim by the import and published again."""

    async def tearDown(self):
        await omni.usd.get_context().new_stage_async()

    def _dataset(self):
        return _dataset(
            [_frame("table", position=(1000.0, 0.0, 0.0))],
            [_pose("p0", "table", (500.0, 0.0, 0.0), tcp="torch")],
        )

    async def test_the_import_keeps_the_tcp_of_the_pose(self):
        stage = _new_stage("TestImportKeepsTheTcp")
        with use_stage(stage):
            await import_dataset(self._dataset(), cell="cell", stage=stage)

        (prim,) = _imported_poses(stage).values()
        self.assertEqual("torch", get_pose_tcp_name(prim))

    async def test_a_republish_names_the_tcp_the_pose_was_imported_with(self):
        # The publish reads poses from the open stage.
        await omni.usd.get_context().new_stage_async()
        stage = _prepare(omni.usd.get_context().get_stage())
        await import_dataset(self._dataset(), cell="cell", stage=stage)

        (source,) = collect_pose_sources(stage).sources

        self.assertEqual("torch", source.tcp)

    async def test_a_ghost_names_the_tcp_it_was_cloned_on(self):
        stage = await _robot_with_tool()
        ghost = UsdGeom.Xform.Define(stage, "/World/cell/poses/ghost").GetPrim()
        GhostObjectUtils.register_ghost_object(
            ghost, stage.GetPrimAtPath("/World/gripper/body/tcp_grip")
        )

        (source,) = collect_pose_sources(stage).sources

        self.assertEqual("grip", source.tcp)

    async def test_a_pose_the_stage_names_no_tcp_for_has_none(self):
        await omni.usd.get_context().new_stage_async()
        stage = _prepare(omni.usd.get_context().get_stage())
        prim = UsdGeom.Xform.Define(stage, "/World/cell/marker").GetPrim()
        prim.SetCustomDataByKey("wandelbots", {"type": "POSE"})

        (source,) = collect_pose_sources(stage).sources

        self.assertIsNone(source.tcp)
