"""Routines between the planner and a dataset: export and import."""

from __future__ import annotations

from unittest.mock import patch

import omni.kit.test
import omni.kit.undo
import omni.usd
import wandelbots_api_client.v2.models as wb_v2_models
from pxr import Usd, UsdGeom
from wandelbots_api_client.v2.models import (
    CommandRoutine,
    DatasetPose,
    GetDatasetResponse,
    Pose,
)

import wandelbots.usd as wb_schema
from wandelbots.omni.core.teaching_datasets import routine_builder as builder
from wandelbots.omni.core.teaching_datasets.anchoring import (
    FLANGE_TCP,
    anchored_configuration,
    frame_reference,
)
from wandelbots.omni.core.teaching_datasets.frames import PRIM_PATH_KEY
from wandelbots.omni.core.teaching_datasets.pose_export import (
    PoseBinding,
    PoseSource,
)
from wandelbots.omni.core.teaching_datasets.routine_models import (
    MotionSettings,
    retag_routine,
)
from wandelbots.omni.datatypes import WSPose
from wandelbots.omni.core.teaching_datasets.datasets import parse_dataset
from wandelbots.omni.core.teaching_datasets.slugs import SlugAllocator
from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    DATASET,
    DEFAULT_JOINTS,
    MOTION_GROUP,
    MOTION_GROUP_MODEL,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_exchange import (
    COMMANDS_FINGERPRINT_KEY,
    command_routines_for,
    commands_fingerprint,
    config_from_routine_metadata,
    current_routines,
    edited_since_published,
    imported_routine_configs,
    read_stage_routines,
    routine_pose_paths,
    save_imported_routines,
    source_routine_name,
    with_routine_choices,
)
from wandelbots.omni.usd.command_routine_properties import (
    PUBLISHED_DATASET_ATTRIBUTE,
    PUBLISHED_REVISION_ATTRIBUTE,
    ROUTINES_ROOT_PATH,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_prims import (
    read_routine,
    record_dataset,
    record_description,
    write_routine,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    MarkerCommandConfig,
    PoseConfig,
    CommandRoutinePlannerConfig,
    routine_entry_label,
)

_ROBOT = "/World/ur10e"
_SETUP = wb_v2_models.MotionGroupSetup(
    motion_group_model=MOTION_GROUP_MODEL, cycle_time=4
)
_POSES = ("/World/poses/home", "/World/poses/approach", "/World/poses/weld")


def _routine() -> CommandRoutinePlannerConfig:
    return CommandRoutinePlannerConfig(
        name="Weld seam",
        robot_prim_path=_ROBOT,
        tcp_name="tcp_torch",
        commands=[
            PoseConfig(prim_path=_POSES[0], selected_joint_config=list(DEFAULT_JOINTS)),
            PoseConfig(prim_path=_POSES[1], selected_joint_config=list(DEFAULT_JOINTS)),
            MarkerCommandConfig(name="arrived"),
            PoseConfig(
                prim_path=_POSES[2],
                motion_type="PathLine",
                selected_joint_config=list(DEFAULT_JOINTS),
            ),
        ],
    )


async def _published(config: CommandRoutinePlannerConfig) -> GetDatasetResponse:
    """*config* exported into a dataset, as the Dataset Exchange publishes it."""
    bindings = {
        path: PoseBinding(pose_id=f"p-{index}") for index, path in enumerate(_POSES)
    }

    async def _setups(_config, _stage, tcp_names):
        return {tcp: _SETUP for tcp in tcp_names}

    warnings: list[str] = []
    with (
        patch.object(builder, "fetch_motion_group_setups", _setups),
        patch.object(builder, "motion_group_id", lambda _c, _s: MOTION_GROUP),
    ):
        routines = await command_routines_for(
            [config], object(), bindings, SlugAllocator(), warnings
        )
    poses = [
        DatasetPose(
            dataset_pose=binding.pose_id,
            dataset=DATASET,
            name=path.rsplit("/", 1)[-1],
            pose=Pose(position=[500.0, 200.0, 300.0], orientation=[0.0, 1.57, 0.0]),
            frame=frame_reference(None),
            tcp=FLANGE_TCP,
            kinematic_configuration=anchored_configuration(None),
            metadata={PRIM_PATH_KEY: path},
        )
        for path, binding in bindings.items()
    ]
    return GetDatasetResponse(
        dataset=DATASET,
        name="Welding cell",
        revision=1,
        created_at="2026-11-09T10:00:00Z",
        updated_at="2026-11-09T10:00:00Z",
        poses=poses,
        frames=[],
        command_routines=routines,
    )


def _setup_with_scenes(*names: str) -> wb_v2_models.MotionGroupSetup:
    scene = {"colliders": {"box": {"shape": {"shape_type": "sphere", "radius": 10.0}}}}
    return wb_v2_models.MotionGroupSetup(
        motion_group_model=MOTION_GROUP_MODEL,
        cycle_time=4,
        collision_setups={
            name: wb_v2_models.CollisionSetup.from_dict(scene) for name in names
        },
    )


def _empty_routine(name: str) -> CommandRoutinePlannerConfig:
    return CommandRoutinePlannerConfig(name=name, robot_prim_path=_ROBOT)


def _routine_path(prim_name: str) -> str:
    return ROUTINES_ROOT_PATH.AppendChild(prim_name).pathString


def _robot_and_poses(stage: Usd.Stage) -> None:
    """The motion group, TCP and poses the routine of _routine() names."""
    UsdGeom.Xform.Define(stage, _ROBOT).GetPrim().ApplyAPI(wb_schema.MotionGroupAPI)
    wb_schema.ToolCenterPoint.Define(stage, f"{_ROBOT}/flange/tcp_torch")
    for path in _POSES:
        UsdGeom.Xform.Define(stage, path)


_IMPORTED = {
    "p-0": "/World/import/home",
    "p-1": "/World/import/approach",
    "p-2": "/World/import/weld",
}


class TestStageRoutinesInTheExchange(omni.kit.test.AsyncTestCase):
    """The export offers the routines stored in the stage, and an import stores its
    routines there."""

    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self._stage = omni.usd.get_context().get_stage()
        self._stage.SetDefaultPrim(self._stage.DefinePrim("/World", "Xform"))
        _robot_and_poses(self._stage)
        omni.kit.undo.clear_stack()

    def _offered(self) -> list[str]:
        routines, warnings = read_stage_routines(self._stage)
        self.assertEqual([], warnings)
        return [routine.config.name for routine in routines]

    async def test_the_export_offers_the_routines_of_the_stage(self):
        write_routine(None, _routine_path("Weld"), _routine())
        write_routine(None, _routine_path("p2p"), _empty_routine("p2p"))

        self.assertEqual(["Weld seam", "p2p"], self._offered())

    async def test_the_export_skips_a_routine_with_errors(self):
        write_routine(None, _routine_path("Weld"), _routine())
        self._stage.RemovePrim(_POSES[2])

        routines, warnings = read_stage_routines(self._stage)

        self.assertEqual([], routines)
        self.assertIn(_POSES[2], warnings[0])

    async def test_the_upload_takes_the_routine_as_it_is_now(self):
        path = _routine_path("Weld")
        write_routine(None, path, _empty_routine("A"))
        offered, _ = read_stage_routines(self._stage)
        write_routine(path, path, _empty_routine("B"))

        (routine,) = current_routines(self._stage, offered)

        self.assertEqual("B", routine.config.name)

    async def test_a_routine_deleted_since_the_preview_is_not_uploaded(self):
        path = _routine_path("Weld")
        write_routine(None, path, _empty_routine("A"))
        offered, _ = read_stage_routines(self._stage)
        self._stage.RemovePrim(path)

        self.assertEqual([], current_routines(self._stage, offered))

    def _import(self, dataset: str) -> list[str]:
        """Import as the Dataset Exchange does: from revision 2 of *dataset*."""
        return save_imported_routines([_routine()], self._stage, dataset, [], 2)

    async def test_importing_a_dataset_again_replaces_its_routines(self):
        first = self._import("welding-cell")

        second = self._import("welding-cell")

        self.assertEqual(first, second)
        self.assertEqual(["Weld seam"], self._offered())

    async def test_a_routine_only_exported_to_the_dataset_is_overwritten(self):
        path = _routine_path("Weld_seam")
        write_routine(None, path, _routine())
        # What an export to the dataset notes on the routine.
        record_dataset(self._stage, path, "welding-cell", 2)
        warnings: list[str] = []

        written = save_imported_routines(
            [_routine()], self._stage, "welding-cell", warnings
        )

        self.assertEqual([path], written)
        self.assertEqual(["Weld seam"], self._offered())
        # Unchanged since the export: the dataset holds the same routine.
        self.assertEqual([], warnings)

    async def test_a_routine_the_stage_cannot_store_is_reported(self):
        elsewhere = _routine().model_copy(update={"robot_prim_path": "/World/none"})
        warnings: list[str] = []

        written = save_imported_routines([elsewhere], self._stage, None, warnings)

        self.assertEqual([], written)
        self.assertIn("was not stored", warnings[0])

    async def test_a_routine_edited_after_its_import_is_overwritten(self):
        (path,) = self._import("welding-cell")
        edited = read_routine(self._stage.GetPrimAtPath(path)).model_copy(
            update={"cycle_time": 12}
        )
        write_routine(path, path, edited)
        warnings: list[str] = []

        second = save_imported_routines(
            [_routine()], self._stage, "welding-cell", warnings, 2
        )

        self.assertEqual([path], second)
        self.assertIsNone(read_routine(self._stage.GetPrimAtPath(path)).cycle_time)
        self.assertIn("Ctrl+Z", warnings[0])

    async def test_an_overwritten_routine_comes_back_with_undo(self):
        path = _routine_path("Weld_seam")
        write_routine(None, path, _routine().model_copy(update={"cycle_time": 12}))

        self._import("welding-cell")
        omni.kit.undo.undo()

        self.assertEqual(12, read_routine(self._stage.GetPrimAtPath(path)).cycle_time)

    async def test_importing_again_after_an_undone_import_replaces_it(self):
        first = self._import("welding-cell")
        self._import("welding-cell")
        omni.kit.undo.undo()

        again = self._import("welding-cell")

        self.assertEqual(first, again)
        self.assertEqual(["Weld seam"], self._offered())

    async def test_a_description_written_here_is_overwritten_too(self):
        (path,) = self._import("welding-cell")
        record_description(self._stage, path, "Written in the Property window")

        second = self._import("welding-cell")

        self.assertEqual([path], second)
        self.assertEqual(["Weld seam"], self._offered())

    async def test_importing_again_brings_the_dataset_s_description(self):
        (path,) = self._import("welding-cell")
        imported = _routine().model_copy(update={"description": "From NOVA"})

        save_imported_routines([imported], self._stage, "welding-cell")

        prim = self._stage.GetPrimAtPath(path)
        self.assertEqual("From NOVA", read_routine(prim).description)

    async def test_an_import_is_one_undo_step_and_redo_keeps_its_dataset(self):
        second = _routine().model_copy(update={"name": "Second seam"})

        written = save_imported_routines(
            [_routine(), second], self._stage, "welding-cell", [], 2
        )
        omni.kit.undo.undo()
        self.assertEqual([], self._offered())
        omni.kit.undo.redo()

        for path in written:
            prim = self._stage.GetPrimAtPath(path)
            self.assertEqual(
                "welding-cell", prim.GetAttribute(PUBLISHED_DATASET_ATTRIBUTE).Get()
            )
            self.assertEqual(2, prim.GetAttribute(PUBLISHED_REVISION_ATTRIBUTE).Get())

    async def test_a_routine_of_another_dataset_with_the_name_is_overwritten(self):
        first = self._import("welding-cell")

        second = self._import("painting-cell")

        self.assertEqual(first, second)
        self.assertEqual(["Weld seam"], self._offered())

    async def test_imported_routines_are_offered_for_the_next_export(self):
        written = save_imported_routines([_routine(), _routine()], self._stage)

        self.assertEqual(
            [_routine_path("Weld_seam"), _routine_path("Weld_seam_2")],
            written,
        )
        self.assertEqual(["Weld seam", "Weld seam"], self._offered())


class TestRoutineExport(omni.kit.test.AsyncTestCase):
    async def test_a_published_routine_carries_its_routine(self):
        dataset = await _published(_routine())
        (routine,) = dataset.command_routines
        self.assertEqual(config_from_routine_metadata(routine), _routine())
        self.assertEqual(source_routine_name(routine), "Weld seam")

    async def test_a_routine_needs_the_poses_it_moves_to(self):
        self.assertEqual(routine_pose_paths(_routine()), set(_POSES))


def _source(path: str, **fields) -> PoseSource:
    return PoseSource(
        prim_path=path,
        name=path.rsplit("/", 1)[-1],
        world_pose=WSPose(pose=[0.0] * 6),
        **fields,
    )


class TestRoutineChoicesOnExport(omni.kit.test.AsyncTestCase):
    """A pose a routine moves to is published the way the routine moves to it."""

    async def test_a_pose_without_a_tcp_or_joints_takes_the_routine_s(self):
        (home, *_) = with_routine_choices([_source(_POSES[0])], [_routine()])

        self.assertEqual("tcp_torch", home.tcp)
        self.assertEqual(list(DEFAULT_JOINTS), home.joint_values)

    async def test_what_the_prim_says_is_kept(self):
        own = _source(_POSES[0], tcp="tcp_gripper", joint_values=[1.0] * 6)

        (home,) = with_routine_choices([own], [_routine()])

        self.assertEqual("tcp_gripper", home.tcp)
        self.assertEqual([1.0] * 6, home.joint_values)

    async def test_a_pose_no_routine_moves_to_is_left_alone(self):
        other = _source("/World/poses/elsewhere")

        self.assertEqual([other], with_routine_choices([other], [_routine()]))


class TestRoutineImport(omni.kit.test.AsyncTestCase):
    async def test_our_routine_comes_back_on_the_imported_prims(self):
        dataset = await _published(_routine())
        warnings: list[str] = []
        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], warnings)
        self.assertEqual(
            [pose.prim_path for pose in config.poses], list(_IMPORTED.values())
        )
        # Everything else is the routine as it was taught.
        self.assertEqual(config.poses[2].motion_type, "PathLine")
        self.assertEqual(config.commands[2].type, "marker")
        self.assertEqual(config.robot_prim_path, _ROBOT)
        self.assertEqual(warnings, [])

    async def test_two_routines_sharing_a_name_both_come_back(self):
        # Names are free: two cards may be called "Weld seam" with other motions.
        other = _routine()
        other.commands[3] = other.commands[3].model_copy(
            update={"motion_type": "PathCartesianPTP"}
        )
        dataset = await _published(_routine())
        dataset.command_routines += (await _published(other)).command_routines

        configs = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], [])

        self.assertEqual(
            ["PathLine", "PathCartesianPTP"],
            [config.poses[2].motion_type for config in configs],
        )

    async def test_our_routine_read_back_from_nova_counts_as_unedited(self):
        dataset = await _published(_routine())

        read = parse_dataset(dataset.to_dict(), action="Reading the dataset")

        self.assertFalse(edited_since_published(read.command_routines[0]))

    async def test_a_routine_edited_on_nova_comes_back_from_its_commands(self):
        dataset = await _published(_routine())
        (routine,) = dataset.command_routines
        routine.commands = [
            command
            for command in routine.commands
            if command.to_dict().get("type") != "marker"
        ]

        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], [])

        self.assertFalse(any(command.type == "marker" for command in config.commands))

    async def test_one_command_routine_listed_twice_comes_back_once(self):
        dataset = await _published(_routine())
        # A routine with several TCPs is published as several command routines,
        # each carrying the whole routine.
        dataset.command_routines += list(dataset.command_routines)

        configs = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], [])

        self.assertEqual(1, len(configs))

    async def test_the_description_is_published_and_comes_back(self):
        routine = _routine().model_copy(update={"description": "Weld the seam"})
        dataset = await _published(routine)
        self.assertEqual(
            ["Weld the seam"],
            [published.description for published in dataset.command_routines],
        )
        dataset.command_routines[0].description = "Edited in NOVA"

        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], [])

        self.assertEqual("Edited in NOVA", config.description)

    async def test_the_export_says_when_a_routine_is_stored_in_parts(self):
        routine = _routine()
        routine.poses[2].tcp_name = "tcp_gripper"
        bindings = {
            path: PoseBinding(pose_id=f"p-{index}") for index, path in enumerate(_POSES)
        }

        async def setups(_config, _stage, keys):
            return {key: _SETUP for key in keys}

        warnings: list[str] = []
        with (
            patch.object(builder, "fetch_motion_group_setups", setups),
            patch.object(builder, "motion_group_id", lambda _c, _s: MOTION_GROUP),
        ):
            await command_routines_for(
                [routine], object(), bindings, SlugAllocator(), warnings
            )

        self.assertEqual(
            [
                "Routine 'Weld seam' changes its TCP, collision setup or payload, so "
                "it is stored as 2 command routines that run one after another."
            ],
            warnings,
        )

    async def test_a_routine_with_two_tcps_comes_back_whole(self):
        routine = _routine()
        routine.poses[2].tcp_name = "tcp_gripper"
        dataset = await _published(routine)
        self.assertEqual(2, len(dataset.command_routines))
        warnings: list[str] = []

        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], warnings)

        self.assertEqual(
            list(_IMPORTED.values()), [pose.prim_path for pose in config.poses]
        )
        self.assertEqual("tcp_gripper", config.poses[2].tcp_name)
        self.assertEqual("PathLine", config.poses[2].motion_type)
        self.assertEqual([], warnings)

    async def test_a_pose_no_routine_uses_is_not_taken_for_the_start(self):
        # A loop back home: the start pose is also a target, so the one pose no
        # command names is a spare, not the start.
        loop = _routine()
        loop.commands.append(
            PoseConfig(prim_path=_POSES[0], selected_joint_config=list(DEFAULT_JOINTS))
        )
        dataset = await _published(loop)
        for pose, path in zip(dataset.poses, _POSES):
            pose.metadata = {PRIM_PATH_KEY: path}
        spare = dataset.poses[0].model_copy(
            update={
                "dataset_pose": "p-5",
                "name": "spare",
                "metadata": {PRIM_PATH_KEY: "/World/poses/spare"},
            }
        )
        dataset.poses.append(spare)
        imported = {**_IMPORTED, "p-5": "/World/import/spare"}

        (config,) = imported_routine_configs(dataset, imported, [_ROBOT], [])

        self.assertEqual(_IMPORTED["p-0"], config.poses[0].prim_path)

    async def test_a_transfer_scene_comes_along_as_the_routine_s_own(self):
        routine = _routine()
        routine.commands[3] = routine.commands[3].model_copy(
            update={"collision_setup": "with part"}
        )
        dataset = await _published(routine)
        transfer = dataset.command_routines[1]
        # Its own setup: the parts share one in the published fixture.
        transfer.motion_group_setup = _setup_with_scenes("with part")

        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], [])

        self.assertEqual(
            ["with part"], [copy.name for copy in config.segment_collision_setups]
        )
        self.assertEqual(
            routine_entry_label("with part"), config.poses[2].collision_setup
        )
        self.assertIsNotNone(
            config.collision_setup_copy(routine_entry_label("with part"))
        )

    async def test_a_second_routine_starts_where_its_config_starts(self):
        # The second routine starts at a pose the first one moves to, so "the pose
        # nothing names" would hand it the first routine's start.
        second = CommandRoutinePlannerConfig(
            name="Weld only",
            robot_prim_path=_ROBOT,
            tcp_name="tcp_torch",
            commands=[
                PoseConfig(
                    prim_path=_POSES[1], selected_joint_config=list(DEFAULT_JOINTS)
                ),
                PoseConfig(
                    prim_path=_POSES[2],
                    motion_type="PathLine",
                    selected_joint_config=list(DEFAULT_JOINTS),
                ),
            ],
        )
        dataset = await _published(_routine())
        dataset.command_routines += (await _published(second)).command_routines
        for pose, path in zip(dataset.poses, _POSES):
            pose.metadata = {PRIM_PATH_KEY: path}

        configs = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], [])

        self.assertEqual(
            [_IMPORTED["p-0"], _IMPORTED["p-1"]],
            [config.poses[0].prim_path for config in configs],
        )

    async def test_a_move_stored_as_joint_values_finds_its_pose_by_prim(self):
        # Back home at the end, as a routine usually is: home is then targeted only
        # by the joint values, and stays the one pose nothing names, the start.
        back_home = _routine()
        back_home.commands.append(
            PoseConfig(prim_path=_POSES[0], selected_joint_config=list(DEFAULT_JOINTS))
        )
        dataset = await _published(back_home)
        for pose, path in zip(dataset.poses, _POSES):
            pose.metadata = {PRIM_PATH_KEY: path}
        (routine,) = dataset.command_routines
        payload = routine.to_dict()
        last_move = [
            command
            for command in payload["commands"]
            if command.get("type") == "motion_command"
        ][-1]
        last_move["target"] = {"type": "joint_position", "joints": [0.0] * 6}
        stored = retag_routine(CommandRoutine.from_dict(payload))
        # Stored this way by the export itself, not edited on NOVA afterwards.
        stored.metadata = {
            **(stored.metadata or {}),
            COMMANDS_FINGERPRINT_KEY: commands_fingerprint(stored),
        }
        dataset.command_routines = [stored]
        warnings: list[str] = []

        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], warnings)

        self.assertEqual(
            [pose.prim_path for pose in config.poses],
            [*_IMPORTED.values(), _IMPORTED["p-0"]],
        )
        self.assertEqual(warnings, [])

    async def test_via_and_control_poses_point_at_the_imported_prims(self):
        routine = _routine()
        options = routine.poses[2].path_options
        options.via_pose_prim_path = _POSES[1]
        options.control_pose_prim_paths = [_POSES[0], _POSES[1]]
        dataset = await _published(routine)
        for pose, path in zip(dataset.poses, _POSES):
            pose.metadata = {PRIM_PATH_KEY: path}

        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], [])

        options = config.poses[2].path_options
        self.assertEqual(_IMPORTED["p-1"], options.via_pose_prim_path)
        self.assertEqual(
            [_IMPORTED["p-0"], _IMPORTED["p-1"]], options.control_pose_prim_paths
        )

    async def test_the_routine_s_scene_and_payload_become_its_own(self):
        dataset = await _published(_routine())
        (routine,) = dataset.command_routines
        routine.motion_group_setup = wb_v2_models.MotionGroupSetup(
            motion_group_model=MOTION_GROUP_MODEL,
            cycle_time=4,
            collision_setups={
                "safety": wb_v2_models.CollisionSetup.from_dict(
                    {
                        "colliders": {
                            "box": {"shape": {"shape_type": "sphere", "radius": 10.0}}
                        },
                        "link_chain": [{}],
                    }
                )
            },
            payload=wb_v2_models.Payload(name="gripper", payload=2.5),
        )

        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], [])

        self.assertEqual(config.collision_setup, "safety (dataset import)")
        self.assertEqual(config.routine_collision_setup.name, "safety")
        self.assertIn("box", config.routine_collision_setup.setup["colliders"])
        # The robot's own geometry is added again before every plan.
        self.assertNotIn("link_chain", config.routine_collision_setup.setup)
        self.assertEqual(config.payload_name, "gripper (dataset import)")
        self.assertEqual(config.selected_payload_copy()["payload"], 2.5)

    async def test_a_segment_s_own_scene_is_not_taken_for_the_routine_s(self):
        routine = _routine()
        routine.poses[1].collision_setup = "fixture"
        dataset = await _published(routine)
        fixture_part, default_part = dataset.command_routines
        fixture_part.motion_group_setup = _setup_with_scenes("fixture")
        default_part.motion_group_setup = _setup_with_scenes("cell")

        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], [])

        self.assertEqual("cell", config.routine_collision_setup.name)
        self.assertEqual("cell (dataset import)", config.collision_setup)

    async def test_a_routine_of_only_overridden_segments_keeps_its_own_scene(self):
        routine = _routine()
        for pose in routine.poses[1:]:
            pose.collision_setup = "fixture"
        dataset = await _published(routine)
        (part,) = dataset.command_routines
        part.motion_group_setup = _setup_with_scenes("fixture")

        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], [])

        self.assertIsNone(config.routine_collision_setup)
        self.assertIsNone(config.collision_setup)

    async def test_more_than_one_collision_setup_is_reported(self):
        dataset = await _published(_routine())
        (routine,) = dataset.command_routines
        routine.motion_group_setup = _setup_with_scenes("cell", "fence")
        warnings: list[str] = []

        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], warnings)

        self.assertEqual("cell", config.routine_collision_setup.name)
        self.assertTrue(any("2 collision setups" in w for w in warnings))

    async def test_routine_wide_limits_the_planner_cannot_keep_are_reported(self):
        dataset = await _published(_routine())
        (routine,) = dataset.command_routines
        routine.metadata = {}
        routine.default_motion_settings = MotionSettings(
            limits_override=wb_v2_models.LimitsOverride(
                tcp_velocity_limit=250.0, joint_velocity_limits=[1.0] * 6
            )
        )
        warnings: list[str] = []

        (config,) = imported_routine_configs(dataset, _IMPORTED, [_ROBOT], warnings)

        self.assertEqual({"velocity": 250.0}, config.global_limits)
        (warning,) = [w for w in warnings if "routine-wide limits" in w]
        self.assertIn("joint_velocity_limits", warning)
        self.assertNotIn("tcp_velocity_limit", warning)

    async def test_a_routine_from_elsewhere_is_rebuilt_from_its_commands(self):
        dataset = await _published(_routine())
        for routine in dataset.command_routines:
            routine.metadata = {}
        warnings: list[str] = []
        (config,) = imported_routine_configs(
            dataset, _IMPORTED, ["/World/robot"], warnings
        )
        self.assertEqual(
            [pose.prim_path for pose in config.poses], list(_IMPORTED.values())
        )
        self.assertEqual(
            [command.type for command in config.commands],
            ["motion_command", "motion_command", "marker", "motion_command"],
        )
        # The only robot on the stage runs it.
        self.assertEqual(config.robot_prim_path, "/World/robot")

    async def test_a_collision_free_routine_from_elsewhere_says_what_it_loses(self):
        dataset = await _published(
            _routine().model_copy(update={"collision_setup": "safety"})
        )
        for routine in dataset.command_routines:
            routine.metadata = {}
        warnings: list[str] = []

        imported_routine_configs(dataset, _IMPORTED, ["/World/robot"], warnings)

        # The published setup holds no collision setup, so nothing can be searched.
        self.assertTrue(any("brings no collision setup" in w for w in warnings))

    async def test_a_collision_free_routine_with_its_scene_stays_collision_free(self):
        dataset = await _published(
            _routine().model_copy(update={"collision_setup": "safety"})
        )
        for routine in dataset.command_routines:
            routine.metadata = {}
            routine.motion_group_setup = _setup_with_scenes("safety")
        warnings: list[str] = []

        (config,) = imported_routine_configs(
            dataset, _IMPORTED, ["/World/robot"], warnings
        )

        self.assertEqual("safety (dataset import)", config.collision_setup)
        self.assertTrue(any("come back as collision-free moves" in w for w in warnings))
        self.assertTrue(all(pose.collision_check for pose in config.poses[1:]))

    async def test_explicit_moves_stay_explicit_beside_a_collision_setup(self):
        dataset = await _published(_routine())
        for routine in dataset.command_routines:
            routine.metadata = {}
            routine.motion_group_setup = _setup_with_scenes("safety")
        warnings: list[str] = []

        (config,) = imported_routine_configs(
            dataset, _IMPORTED, ["/World/robot"], warnings
        )

        # The scene comes along, but a line stays a line instead of being searched.
        self.assertEqual("safety (dataset import)", config.collision_setup)
        self.assertEqual("PathLine", config.poses[2].motion_type)
        self.assertFalse(any(pose.collision_check for pose in config.poses[1:]))

    async def test_a_pose_that_was_not_imported_is_reported(self):
        dataset = await _published(_routine())
        for routine in dataset.command_routines:
            routine.metadata = {}
        partial = dict(_IMPORTED)
        del partial["p-1"]
        warnings: list[str] = []
        (config,) = imported_routine_configs(dataset, partial, [], warnings)
        self.assertEqual(len(config.poses), 2)
        self.assertTrue(any("not imported" in w for w in warnings))
        self.assertTrue(any("motion group" in w for w in warnings))
        self.assertIsNone(config.robot_prim_path)
