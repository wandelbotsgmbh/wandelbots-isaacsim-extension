"""A routine exported with its poses still works after the dataset is imported again.

The poses come back as new prims, so the routine has to be bound to them: what counts is
that every pose of the routine exists after the import and stands where it stood.
"""

from __future__ import annotations

import copy
import dataclasses
from collections.abc import Callable
from typing import Optional
from unittest.mock import patch

import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models
from pxr import Gf, Usd, UsdGeom

from wandelbots.omni.core.teaching_datasets import routine_builder as builder
from wandelbots.omni.core.teaching_datasets.datasets import parse_dataset
from wandelbots.omni.core.teaching_datasets.frames import PRIM_PATH_KEY, FrameBuilder
from wandelbots.omni.core.teaching_datasets.pose_export import build_create_request
from wandelbots.omni.core.teaching_datasets.routine_import import (
    RESOLVED_FROM_KEY,
    ROUTINE_TARGET_KEY,
)
from wandelbots.omni.core.teaching_datasets.routine_models import (
    CommandRoutine,
    unwrap,
)
from wandelbots.omni.core.teaching_datasets.slugs import SlugAllocator
from wandelbots.omni.tests.stage_utils import use_stage
from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    DEFAULT_JOINTS,
    MOTION_GROUP,
    MOTION_GROUP_MODEL,
)
from wandelbots.omni.ui.tool.dataset_manager.export_service import (
    collect_pose_sources,
    imported_pose_prims,
)
from wandelbots.omni.ui.tool.dataset_manager.import_service import import_dataset
from wandelbots.omni.ui.tool.command_routine_planner.routine_exchange import (
    COMMANDS_FINGERPRINT_KEY,
    commands_fingerprint,
    command_routines_for,
    imported_routine_configs,
    novaflow_routines_replaced,
    resolved_routines_for,
    routine_pose_paths,
)
from wandelbots.omni.ui.tool.dataset_manager.routine_targets import (
    with_routine_targets_as_poses,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    MarkerCommandConfig,
    PoseConfig,
    CommandRoutinePlannerConfig,
)
from wandelbots.omni.utils.pose_prim import mark_as_pose_marker
from wandelbots.omni.utils.prims import PrimUtils

DATASET = "round-trip"
_SETUP = wb_v2_models.MotionGroupSetup(
    motion_group_model=MOTION_GROUP_MODEL, cycle_time=4
)
_CONFIGURATION = wb_v2_models.KinematicConfiguration.from_dict(
    {
        "kinematic_branch": {
            "shoulder_branch": "FRONT",
            "elbow_branch": "DOWN",
            "wrist_branch": "FLIP",
        },
        "axis_ranges": [],
    }
)
#: Poses beside each other and one nested two prims deep, as on a real cell.
_POSES = {
    "/World/poses/home": (0.5, 0.0, 1.0),
    "/World/poses/approach": (0.5, 0.4, 1.0),
    "/World/robot/poses/grip": (0.1, 0.2, 0.3),
}


def _prepare(stage: Usd.Stage) -> Usd.Stage:
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.Xform.Define(stage, "/World")
    return stage


def _place(stage: Usd.Stage, path: str, position) -> Usd.Prim:
    xform = UsdGeom.Xformable(UsdGeom.Xform.Define(stage, path))
    xform.AddTranslateOp().Set(Gf.Vec3d(*position))
    return xform.GetPrim()


def _taught_stage() -> Usd.Stage:
    stage = _prepare(Usd.Stage.CreateInMemory("TestRoutineDatasetRoundTrip"))
    _place(stage, "/World/poses", (0.0, 0.0, 0.0))
    _place(stage, "/World/robot", (1.0, 2.0, 0.0))
    _place(stage, "/World/robot/poses", (0.0, 0.0, 0.5))
    for path, position in _POSES.items():
        mark_as_pose_marker(_place(stage, path, position))
    return stage


def _routine() -> CommandRoutinePlannerConfig:
    poses = [
        PoseConfig(prim_path=path, selected_joint_config=list(DEFAULT_JOINTS))
        for path in _POSES
    ]
    return CommandRoutinePlannerConfig(
        name="Grip",
        tcp_name="tcp_gripper",
        commands=[poses[0], poses[1], MarkerCommandConfig(name="arrived"), poses[2]],
    )


def _world_position(stage: Usd.Stage, path: str) -> list[float]:
    pose = PrimUtils.get_prim_pose(
        prim_path=path, coordinate_system="world", stage=stage
    )
    return list(pose.pose[:3])


async def _exported(
    stage: Usd.Stage,
    config: CommandRoutinePlannerConfig,
    edit: Optional[Callable[[dict], None]] = None,
):
    """The dataset the Dataset Exchange publishes for *config* and its poses, read
    back after *edit* changed it as another tool would."""
    with use_stage(stage):
        collected = collect_pose_sources(stage)
    # A configuration the export would otherwise ask NOVA for.
    sources = [
        dataclasses.replace(source, kinematic_configuration=_CONFIGURATION)
        for source in collected.sources
    ]
    warnings: list[str] = []

    async def _setups(_config, _stage, tcp_names):
        return {tcp: _SETUP for tcp in tcp_names}

    async def _routines(bindings, slugs):
        return await command_routines_for([config], stage, bindings, slugs, warnings)

    with (
        use_stage(stage),
        patch.object(builder, "fetch_motion_group_setups", _setups),
        patch.object(builder, "motion_group_id", lambda _c, _s: MOTION_GROUP),
    ):
        plan = await build_create_request(
            sources,
            dataset=DATASET,
            host="host",
            cell="cell",
            frame_builder=FrameBuilder(DATASET),
            routine_factory=_routines,
        )
    # Without a routine there is nothing for the import to restore.
    assert plan.request.command_routines, warnings + plan.warnings
    stored = plan.request.to_dict()
    if edit is not None:
        edit(stored)
    return parse_dataset(
        {
            **stored,
            "revision": 1,
            "created_at": "2026-11-09T10:00:00Z",
            "updated_at": "2026-11-09T10:00:00Z",
        },
        action="Reading the exported dataset",
    )


class TestRoutineDatasetRoundTrip(omni.kit.test.AsyncTestCase):
    async def _reimported(self, source_stage: Usd.Stage, target_stage: Usd.Stage):
        dataset = await _exported(source_stage, _routine())
        with use_stage(target_stage):
            result = await import_dataset(
                dataset, cell="cell", host="host", stage=target_stage
            )
        warnings: list[str] = []
        (config,) = imported_routine_configs(
            dataset,
            imported_pose_prims(target_stage, result.container_path),
            [],
            warnings,
        )
        return config, warnings

    def _assert_poses_stand_where_they_stood(self, config, target_stage, source_stage):
        self.assertEqual(len(config.poses), len(_POSES))
        for pose, original in zip(config.poses, _POSES):
            prim = target_stage.GetPrimAtPath(pose.prim_path)
            self.assertTrue(prim and prim.IsValid(), pose.prim_path)
            for got, expected in zip(
                _world_position(target_stage, pose.prim_path),
                _world_position(source_stage, original),
            ):
                self.assertAlmostEqual(got, expected, places=3)

    async def test_the_routine_works_on_a_new_stage(self):
        source = _taught_stage()
        target = _prepare(Usd.Stage.CreateInMemory("TestRoutineRoundTripTarget"))
        config, warnings = await self._reimported(source, target)

        self._assert_poses_stand_where_they_stood(config, target, source)
        self.assertEqual(
            [command.type for command in config.commands],
            ["motion_command", "motion_command", "marker", "motion_command"],
        )
        self.assertFalse(any("not imported" in w for w in warnings), warnings)

    async def test_the_routine_works_when_imported_into_its_own_stage(self):
        stage = _taught_stage()
        config, warnings = await self._reimported(stage, stage)

        self._assert_poses_stand_where_they_stood(config, stage, stage)
        self.assertFalse(any("not imported" in w for w in warnings), warnings)

    async def test_the_dataset_keeps_the_stage_nesting(self):
        dataset = await _exported(_taught_stage(), _routine())

        by_prim = {frame.metadata[PRIM_PATH_KEY]: frame for frame in dataset.frames}
        self.assertEqual(
            set(by_prim), {"/World/poses", "/World/robot", "/World/robot/poses"}
        )
        self.assertEqual(
            by_prim["/World/robot/poses"].reference_frame,
            by_prim["/World/robot"].frame,
        )
        self.assertIsNone(by_prim["/World/robot"].reference_frame)

    async def test_an_import_rebuilds_the_nesting(self):
        source = _taught_stage()
        target = _prepare(Usd.Stage.CreateInMemory("TestRoutineNestingTarget"))
        config, _ = await self._reimported(source, target)

        grip = target.GetPrimAtPath(config.poses[2].prim_path)
        ancestors = []
        current = grip.GetParent()
        while current and not current.IsPseudoRoot():
            ancestors.append(str(current.GetName()))
            current = current.GetParent()
        self.assertTrue(any("robot" in name for name in ancestors), ancestors)


class TestResolvedRoutine(omni.kit.test.AsyncTestCase):
    """What Plan sends: the routine with every pose as an inline world pose."""

    async def test_every_pose_is_targeted_where_it_stands(self):
        stage = _taught_stage()
        warnings: list[str] = []

        async def _setups(_config, _stage, tcp_names):
            return {tcp: _SETUP for tcp in tcp_names}

        with (
            use_stage(stage),
            patch.object(builder, "fetch_motion_group_setups", _setups),
            patch.object(builder, "motion_group_id", lambda _c, _s: MOTION_GROUP),
        ):
            (routine,) = await resolved_routines_for(_routine(), stage, warnings)

        targets = [
            unwrap(unwrap(command).target)
            for command in routine.commands
            if getattr(unwrap(command), "type", "") == "motion_command"
        ]
        self.assertEqual(len(targets), len(_POSES) - 1)
        for target, path in zip(targets, list(_POSES)[1:]):
            self.assertEqual(target.type, "inline_pose")
            self.assertEqual(unwrap(target.frame).type, "world")
            self.assertEqual(target.tcp, "tcp_gripper")
            expected = _world_position(stage, path)
            for got, want in zip(target.pose.position, expected):
                self.assertAlmostEqual(got, want, places=3)


#: A target NovaFlow resolved to the world, with a value standing in for a reference.
_INLINE_TARGET = {
    "type": "inline_pose",
    "pose": {"position": [1500.0, 250.0, 700.0], "orientation": [0.0, 0.0, 0.0]},
    "frame": {"type": "world"},
    "tcp": "tcp_gripper",
    "kinematic_configuration": {"type": "unspecified"},
    "metadata": {"novaflow.note": "stand-in"},
}


def _motions(routine: dict) -> list[dict]:
    return [
        command
        for command in routine["commands"]
        if command["type"] == "motion_command"
    ]


def _published_motions(routine: CommandRoutine) -> list:
    return [
        unwrap(command)
        for command in routine.commands
        if getattr(unwrap(command), "type", "") == "motion_command"
    ]


async def _no_dataset(_cell: str, _dataset: str):
    return None


async def _imported(dataset, stage: Usd.Stage, fetch_dataset=_no_dataset):
    """The routines of *dataset* as an import into *stage* writes them."""
    prepared, warnings = await with_routine_targets_as_poses(
        dataset, cell="cell", fetch_dataset=fetch_dataset
    )
    with use_stage(stage):
        result = await import_dataset(prepared, cell="cell", host="host", stage=stage)
    configs = imported_routine_configs(
        prepared, imported_pose_prims(stage, result.container_path), [], warnings
    )
    return configs, warnings


def _new_stage(name: str) -> Usd.Stage:
    return _prepare(Usd.Stage.CreateInMemory(name))


def _with_novaflow_keys(stored: dict) -> None:
    (routine,) = stored["command_routines"]
    routine["metadata"].update({"novaflow.flow": "f1", "novaflow.node": "n1"})
    for index, command in enumerate(routine["commands"]):
        command["metadata"] = {"novaflow.id": f"c{index}"}


class TestNovaFlowMetadata(omni.kit.test.AsyncTestCase):
    def _assert_keys(self, config: CommandRoutinePlannerConfig) -> None:
        self.assertEqual(
            config.routine_metadata, {"novaflow.flow": "f1", "novaflow.node": "n1"}
        )
        # The start pose is no command and has none.
        self.assertEqual(
            [command.metadata.get("novaflow.id") for command in config.commands],
            [None, "c0", "c1", "c2"],
        )

    async def _assert_published_again(self, stage, config) -> None:
        (routine,) = (await _exported(stage, config)).command_routines
        self.assertEqual(routine.metadata["novaflow.flow"], "f1")
        self.assertEqual(
            [unwrap(command).metadata["novaflow.id"] for command in routine.commands],
            ["c0", "c1", "c2"],
        )

    async def test_the_keys_of_our_routine_come_back_and_are_published_again(self):
        dataset = await _exported(_taught_stage(), _routine(), _with_novaflow_keys)
        stage = _new_stage("TestNovaFlowKeysOwn")
        (config,), warnings = await _imported(dataset, stage)

        self.assertFalse(any("changed outside" in w for w in warnings), warnings)
        self._assert_keys(config)
        await self._assert_published_again(stage, config)

    async def test_the_keys_of_a_routine_authored_in_novaflow_are_kept(self):
        def authored_elsewhere(stored: dict) -> None:
            _with_novaflow_keys(stored)
            (routine,) = stored["command_routines"]
            routine["metadata"] = {"novaflow.flow": "f1", "novaflow.node": "n1"}

        dataset = await _exported(_taught_stage(), _routine(), authored_elsewhere)
        stage = _new_stage("TestNovaFlowKeysForeign")
        (config,), _warnings = await _imported(dataset, stage)

        self._assert_keys(config)
        await self._assert_published_again(stage, config)

    async def test_a_stage_routine_replacing_a_flow_routine_is_named(self):
        dataset = await _exported(_taught_stage(), _routine(), _with_novaflow_keys)
        newcomer = CommandRoutinePlannerConfig(name="Grip")
        imported = CommandRoutinePlannerConfig(
            name="Grip",
            routine_metadata={"novaflow.flow": "f1", "novaflow.node": "n1"},
        )

        self.assertEqual(
            novaflow_routines_replaced(dataset.command_routines, [newcomer]), ["Grip"]
        )
        self.assertEqual(
            novaflow_routines_replaced(dataset.command_routines, [imported]), []
        )


class TestChangedOutsideIsaacSim(omni.kit.test.AsyncTestCase):
    def _colored_routine(self) -> CommandRoutinePlannerConfig:
        config = _routine()
        config.trajectory_color = [0.1, 0.2, 0.3]
        return config

    async def test_the_published_fingerprint_matches_the_routine_read_back(self):
        dataset = await _exported(_taught_stage(), _routine())
        (routine,) = dataset.command_routines

        self.assertEqual(
            routine.metadata[COMMANDS_FINGERPRINT_KEY],
            commands_fingerprint(routine),
        )

    async def test_an_unchanged_routine_keeps_its_planner_settings(self):
        dataset = await _exported(_taught_stage(), self._colored_routine())
        (config,), warnings = await _imported(dataset, _new_stage("TestUnchanged"))

        self.assertFalse(any("changed outside" in w for w in warnings), warnings)
        self.assertEqual(config.trajectory_color, [0.1, 0.2, 0.3])

    async def test_a_routine_edited_elsewhere_is_rebuilt_from_its_commands(self):
        def drop_the_marker(stored: dict) -> None:
            (routine,) = stored["command_routines"]
            routine["commands"] = _motions(routine)

        dataset = await _exported(
            _taught_stage(), self._colored_routine(), drop_the_marker
        )
        (config,), warnings = await _imported(dataset, _new_stage("TestEdited"))

        self.assertTrue(any("changed outside" in w for w in warnings), warnings)
        self.assertEqual(
            [command.type for command in config.commands], ["motion_command"] * 3
        )
        self.assertNotEqual(config.trajectory_color, [0.1, 0.2, 0.3])


class TestRoutineTargets(omni.kit.test.AsyncTestCase):
    async def test_an_inline_target_is_placed_and_published_inline_again(self):
        def inline_last_move(stored: dict) -> None:
            (routine,) = stored["command_routines"]
            _motions(routine)[-1]["target"] = copy.deepcopy(_INLINE_TARGET)

        dataset = await _exported(_taught_stage(), _routine(), inline_last_move)
        stage = _new_stage("TestInlineTarget")
        (config,), _warnings = await _imported(dataset, stage)

        target = config.poses[-1]
        self.assertEqual(target.routine_target["type"], "inline_pose")
        # Both in millimetres: the stage pose is read as NOVA reads it.
        for got, want in zip(
            _world_position(stage, target.prim_path), [1500.0, 250.0, 700.0]
        ):
            self.assertAlmostEqual(got, want, places=2)
        with use_stage(stage):
            sources = collect_pose_sources(stage).sources
        published = {source.prim_path for source in sources}
        self.assertNotIn(target.prim_path, published)
        self.assertNotIn(target.prim_path, routine_pose_paths(config))

        again = await _exported(stage, config)
        (routine,) = again.command_routines
        inline = unwrap(_published_motions(routine)[-1].target)
        self.assertEqual(inline.type, "inline_pose")
        self.assertEqual(inline.metadata, {"novaflow.note": "stand-in"})
        for got, want in zip(inline.pose.position, [1500.0, 250.0, 700.0]):
            self.assertAlmostEqual(got, want, places=2)
        self.assertFalse(
            any(ROUTINE_TARGET_KEY in (pose.metadata or {}) for pose in again.poses)
        )

    async def test_a_pose_of_another_dataset_is_placed_and_stays_a_reference(self):
        source = _taught_stage()
        other = await _exported(source, _routine())
        grip_id = next(
            pose.dataset_pose
            for pose in other.poses
            if pose.metadata[PRIM_PATH_KEY] == "/World/robot/poses/grip"
        )
        reference = {
            "type": "dataset_pose",
            "cell": "other-cell",
            "dataset": DATASET,
            "dataset_pose": grip_id,
        }

        def refer_last_move(stored: dict) -> None:
            (routine,) = stored["command_routines"]
            _motions(routine)[-1]["target"] = dict(reference)

        async def fetch(cell: str, dataset: str):
            return other if (cell, dataset) == ("other-cell", DATASET) else None

        dataset = await _exported(_taught_stage(), _routine(), refer_last_move)
        stage = _new_stage("TestDatasetPoseTarget")
        (config,), _warnings = await _imported(dataset, stage, fetch)

        target = config.poses[-1]
        for got, want in zip(
            _world_position(stage, target.prim_path),
            _world_position(source, "/World/robot/poses/grip"),
        ):
            self.assertAlmostEqual(got, want, places=4)
        (routine,) = (await _exported(stage, config)).command_routines
        published = unwrap(_published_motions(routine)[-1].target)
        self.assertEqual(published.type, "dataset_pose")
        self.assertEqual(
            (published.cell, published.dataset, published.dataset_pose),
            ("other-cell", DATASET, grip_id),
        )

    async def test_a_target_in_a_dataset_that_cannot_be_read_is_named(self):
        def refer_last_move(stored: dict) -> None:
            (routine,) = stored["command_routines"]
            _motions(routine)[-1]["target"] = {
                "type": "dataset_pose",
                "cell": "other-cell",
                "dataset": "gone",
                "dataset_pose": "grip",
            }

        dataset = await _exported(_taught_stage(), _routine(), refer_last_move)
        configs, warnings = await _imported(dataset, _new_stage("TestUnreadable"))

        self.assertTrue(
            any(
                "could not be read" in warning and "'gone'" in warning
                for warning in warnings
            ),
            warnings,
        )
        self.assertEqual(1, len(configs))


class TestNovaFlowResolvedRoutine(omni.kit.test.AsyncTestCase):
    async def test_a_resolved_routine_is_shown_but_never_published(self):
        def add_resolved_copy(stored: dict) -> None:
            (routine,) = stored["command_routines"]
            resolved = copy.deepcopy(routine)
            resolved["command_routine"] = f"{routine['command_routine']}-resolved"
            resolved["name"] = "Grip resolved"
            resolved["metadata"][RESOLVED_FROM_KEY] = routine["command_routine"]
            resolved["metadata"]["novaflow.resolved_from.revision"] = "1"
            _motions(resolved)[-1]["target"] = copy.deepcopy(_INLINE_TARGET)
            stored["command_routines"].append(resolved)

        dataset = await _exported(_taught_stage(), _routine(), add_resolved_copy)
        stage = _new_stage("TestResolvedCopy")
        configs, _warnings = await _imported(dataset, stage)

        source_id = dataset.command_routines[0].command_routine
        self.assertEqual(
            sorted(str(config.resolved_from) for config in configs),
            sorted(["None", source_id]),
        )
        resolved = next(config for config in configs if config.resolved_from)
        warnings: list[str] = []
        routines = await command_routines_for(
            [resolved], stage, {}, SlugAllocator(), warnings
        )
        self.assertEqual(routines, [])
        self.assertTrue(any("resolved copy" in w for w in warnings), warnings)
