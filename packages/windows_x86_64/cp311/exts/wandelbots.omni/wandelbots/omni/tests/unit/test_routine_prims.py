"""Command routines stored in the stage as plain typed properties."""

from __future__ import annotations

from unittest.mock import patch

import omni.kit.test
import omni.kit.undo
import omni.usd
from pxr import Sdf, Usd, UsdGeom, UsdPhysics

import wandelbots.usd as wb_schema
from wandelbots.omni.tests.unit.test_fixtures import count_undo_steps
from wandelbots.omni.usd import SchemaUtils
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
    DirectionConstraintConfig,
    IOTriggerConfig,
    MarkerCommandConfig,
    PathOptions,
    PauseOnIOCommandConfig,
    PoseConfig,
    RoutineCollisionSetup,
    SetIOCommandConfig,
    WaitForIOCommandConfig,
    WaitForTimeCommandConfig,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_prims import (
    RoutineReadOnlyError,
    delete_routine,
    move_routines_into_nova_scope,
    new_routine_path,
    read_routine,
    record_dataset,
    record_description,
    renamed_routine_path,
    routine_prims,
    routines_by_motion_group,
    unchanged_since_published,
    write_routine,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_reading import (
    custom_data_value,
    read_routine_reading,
)
from wandelbots.omni.ui.tool.command_routine_planner.routine_values import (
    RoutineWriteError,
)
from wandelbots.omni.usd.custom_data_values import to_custom_data
from wandelbots.omni.usd.command_routine_properties import (
    COMMAND_TYPE_ATTRIBUTE,
    COMMANDS_RELATIONSHIP,
    IO_AT_DISTANCE_ATTRIBUTE,
    IO_AT_KIND_ATTRIBUTE,
    IO_AT_PATH_FRACTION_ATTRIBUTE,
    IO_AT_REFERENCE_ATTRIBUTE,
    IO_CONDITION_KEY,
    MOTION_GROUP_RELATIONSHIP,
    NAMESPACE,
    PUBLISHED_DATASET_ATTRIBUTE,
    READ_ONLY_KEY,
    SCHEMA_VERSION_ATTRIBUTE,
    TCP_RELATIONSHIP,
)

ROBOT = "/World/robot"
ROUTINE = "/WandelbotsNOVA/CommandRoutines/Weld"


def _poses(stage: Usd.Stage) -> None:
    UsdGeom.Xform.Define(stage, ROBOT).GetPrim().ApplyAPI(wb_schema.MotionGroupAPI)
    wb_schema.ToolCenterPoint.Define(stage, ROBOT + "/flange/tcp_torch")
    for name in ("Home", "Pick", "Above", "Control1", "Control2", "Frame"):
        UsdGeom.Xform.Define(stage, f"/World/poses/{name}")


def _short_routine(name: str = "Weld") -> CommandRoutinePlannerConfig:
    return CommandRoutinePlannerConfig(
        name=name,
        robot_prim_path=ROBOT,
        commands=[
            PoseConfig(prim_path="/World/poses/Home", selected_joint_config=[0.0] * 6),
            PoseConfig(prim_path="/World/poses/Pick", motion_type="PathLine"),
            WaitForTimeCommandConfig(duration_ms=500),
        ],
    )


def _full_routine() -> CommandRoutinePlannerConfig:
    return CommandRoutinePlannerConfig(
        name="Weld",
        description="Seam along the fixture",
        robot_prim_path=ROBOT,
        tcp_name="tcp_torch",
        reference_frame_path="/World/poses/Frame",
        collision_setup="safety",
        payload_name="gripper",
        global_limits={
            "velocity": 250.0,
            "acceleration": 1000.0,
            "orientation_velocity": 1.5,
        },
        global_blending={
            "blending_name": "BlendingAuto",
            "min_velocity_in_percent": 30,
        },
        torque_limits=[None, 50.0, None, 20.0, None, None],
        singularity_handling="SINGULARITY_HANDLING_AVOID",
        cycle_time=8,
        cf_max_iterations=5000,
        cf_step_size=0.2,
        mounting_offset=[0.0, 10.0, 20.0],
        mounting_rotation=[0.0, 0.0, 90.0],
        former_names=["Old weld"],
        routine_collision_setup=RoutineCollisionSetup(
            name="safety",
            setup={"colliders": {"box": {"position": [0, 1.5, 2.0]}}, "tags": []},
        ),
        segment_collision_setups=[
            RoutineCollisionSetup(name="tight", setup={"colliders": {}})
        ],
        routine_payload={"name": "gripper", "payload": 2.5, "note": None},
        commands=[
            PoseConfig(prim_path="/World/poses/Home", selected_joint_config=[0.1] * 6),
            PoseConfig(
                prim_path="/World/poses/Pick",
                motion_type="PathLine",
                blending={"blending_name": "BlendingAuto"},
                limits_override={"tcp_velocity_limit": 100.0},
            ),
            PoseConfig(
                prim_path="/World/poses/Pick",
                motion_type="PathCircle",
                path_options=PathOptions(via_pose_prim_path="/World/poses/Above"),
            ),
            PoseConfig(
                prim_path="/World/poses/Home",
                motion_type="PathCubicSpline",
                path_options=PathOptions(
                    control_pose_prim_paths=[
                        "/World/poses/Control1",
                        "/World/poses/Control2",
                    ],
                    control_path_parameters=[0.3, 0.7],
                ),
            ),
            PoseConfig(
                prim_path="/World/poses/Home",
                motion_type="PathJointPTP",
                collision_check=False,
            ),
            PoseConfig(
                prim_path="/World/poses/Pick",
                motion_type="PathDirectionConstrainedCartesianPTP",
                tcp_name="tcp_torch",
                collision_setup="tight",
                payload_name="gripper",
                blending={
                    "blending_name": "BlendingPosition",
                    "position_zone_percentage": 40.0,
                },
                limits_override={
                    "tcp_jerk_limit": 9000.0,
                    "joint_velocity_limits": [1.0, 1.0, 2.0, 2.0, 3.0, 3.0],
                },
                path_options=PathOptions(
                    direction_constraint=DirectionConstraintConfig(
                        world=[0.0, 0.0, 1.0], tcp=[0.0, 0.0, -1.0], tolerance_deg=3.0
                    ),
                    constrained_orientation_deg=45.0,
                    pin_kinematic_branch=True,
                ),
            ),
            SetIOCommandConfig(
                io="digital_out[0]", value=True, intent="open the clamp"
            ),
            WaitForIOCommandConfig(io="analog_in[1]", value=2.5, timeout_ms=3000),
            PauseOnIOCommandConfig(
                io="int_in[2]", value=7, comparator="COMPARATOR_GREATER"
            ),
            WaitForTimeCommandConfig(duration_ms=1500),
            MarkerCommandConfig(name="seam start"),
        ],
    )


class _RoutineStageTest(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        await omni.usd.get_context().new_stage_async()
        self._stage = omni.usd.get_context().get_stage()
        _poses(self._stage)
        omni.kit.undo.clear_stack()

    def _reading(self, path: str = ROUTINE):
        return read_routine_reading(self._stage.GetPrimAtPath(path))

    def _command_targets(self, path: str = ROUTINE) -> list[str]:
        relationship = self._stage.GetPrimAtPath(path).GetRelationship(
            COMMANDS_RELATIONSHIP
        )
        return [target.pathString for target in relationship.GetTargets()]


class TestRoutinePrims(_RoutineStageTest):
    async def test_a_full_config_comes_back_as_it_was_stored(self):
        write_routine(None, ROUTINE, _full_routine())

        reading = self._reading()

        self.assertEqual(_full_routine(), reading.config)
        self.assertEqual([], reading.errors)
        self.assertEqual([], reading.warnings)

    async def test_every_value_is_a_property_in_the_nova_namespace(self):
        write_routine(None, ROUTINE, _full_routine())

        routine = self._stage.GetPrimAtPath(ROUTINE)
        for prim in [routine, *routine.GetChildren()]:
            names = prim.GetAuthoredPropertyNames()
            self.assertTrue(names)
            self.assertTrue(all(name.startswith(NAMESPACE) for name in names), names)

    async def test_the_run_order_is_the_order_of_the_commands_relationship(self):
        write_routine(None, ROUTINE, _short_routine())
        relationship = self._stage.GetPrimAtPath(ROUTINE).GetRelationship(
            COMMANDS_RELATIONSHIP
        )
        relationship.SetTargets(list(reversed(relationship.GetTargets())))

        commands = read_routine(self._stage.GetPrimAtPath(ROUTINE)).commands

        self.assertEqual(
            ["wait_for_time", "motion_command", "motion_command"],
            [c.type for c in commands],
        )
        self.assertEqual("/World/poses/Pick", commands[1].prim_path)

    async def test_new_routines_go_under_the_nova_scope_of_the_stage_root(self):
        self.assertEqual(
            "/WandelbotsNOVA/CommandRoutines/Pick_and_place",
            new_routine_path(self._stage, "Pick and place"),
        )

    async def test_routines_are_grouped_by_their_motion_group(self):
        write_routine(None, ROUTINE, _short_routine())
        write_routine(None, "/World/Elsewhere/Seam", _short_routine("Seam"))

        grouped = routines_by_motion_group(self._stage)

        self.assertEqual(
            sorted([ROUTINE, "/World/Elsewhere/Seam"]),
            sorted(prim.GetPath().pathString for prim in grouped[ROBOT]),
        )

    async def test_a_bad_command_type_shows_the_routine_with_an_error(self):
        write_routine(None, ROUTINE, _short_routine())
        command = self._command_targets()[0]
        self._stage.GetPrimAtPath(command).GetAttribute(COMMAND_TYPE_ATTRIBUTE).Set(
            "teleport"
        )

        reading = self._reading()

        self.assertEqual(2, len(reading.config.commands))
        self.assertEqual(1, len(reading.errors))
        self.assertIn("teleport", reading.errors[0])

    async def test_a_missing_motion_group_is_an_error(self):
        write_routine(None, ROUTINE, _short_routine())
        self._stage.RemovePrim(ROBOT)

        reading = self._reading()

        self.assertIsNone(reading.config.robot_prim_path)
        self.assertTrue(any("motionGroup" in error for error in reading.errors))

    async def test_a_missing_pose_is_an_error_and_its_command_is_kept(self):
        write_routine(None, ROUTINE, _short_routine())
        self._stage.RemovePrim("/World/poses/Pick")

        reading = self._reading()

        self.assertEqual(3, len(reading.config.commands))
        self.assertTrue(any("/World/poses/Pick" in error for error in reading.errors))

    async def test_a_command_not_in_the_list_is_reported(self):
        write_routine(None, ROUTINE, _short_routine())
        relationship = self._stage.GetPrimAtPath(ROUTINE).GetRelationship(
            COMMANDS_RELATIONSHIP
        )
        relationship.SetTargets(relationship.GetTargets()[:2])

        reading = self._reading()

        self.assertEqual(2, len(reading.config.commands))
        self.assertTrue(
            any("not in the routine" in warning for warning in reading.warnings)
        )

    async def test_a_command_deleted_in_a_sublayer_is_skipped_with_a_warning(self):
        sublayer = Sdf.Layer.CreateAnonymous()
        self._stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        with Usd.EditContext(self._stage, sublayer):
            write_routine(None, ROUTINE, _short_routine())
        deleted = Sdf.Path(self._command_targets()[1])
        del sublayer.GetPrimAtPath(ROUTINE).nameChildren[deleted.name]

        reading = self._reading()

        self.assertEqual(
            ["/World/poses/Home"], [c.prim_path for c in reading.config.poses]
        )
        self.assertEqual(deleted.pathString, self._command_targets()[1])
        self.assertTrue(
            any(deleted.pathString in warning for warning in reading.warnings)
        )

    async def test_a_routine_in_a_referenced_cell_is_found(self):
        # Kit commands only run on a stage that belongs to a context.
        cell_context = omni.usd.create_context("routine_prims_test_cell")
        self.addCleanup(omni.usd.destroy_context, "routine_prims_test_cell")
        await cell_context.new_stage_async()
        cell_stage = cell_context.get_stage()
        cell_stage.DefinePrim("/Cell", "Xform")
        # The poses sit inside the cell, so the reference maps them into the scene.
        for name in ("Home", "Pick"):
            UsdGeom.Xform.Define(cell_stage, f"/Cell/poses/{name}")
        cell_routine = CommandRoutinePlannerConfig(
            name="Weld",
            commands=[
                PoseConfig(
                    prim_path="/Cell/poses/Home", selected_joint_config=[0.0] * 6
                ),
                PoseConfig(prim_path="/Cell/poses/Pick", motion_type="PathLine"),
                WaitForTimeCommandConfig(duration_ms=500),
            ],
        )
        write_routine(None, "/Cell/Routines/Weld", cell_routine, stage=cell_stage)
        cell = self._stage.DefinePrim("/World/CellA")
        cell.GetReferences().AddReference(cell_stage.GetRootLayer().identifier, "/Cell")

        paths = [prim.GetPath().pathString for prim in routine_prims(self._stage)]

        self.assertIn("/World/CellA/Routines/Weld", paths)
        reading = self._reading("/World/CellA/Routines/Weld")
        self.assertEqual(3, len(reading.config.commands))
        self.assertTrue(
            all(
                target.startswith("/World/CellA/Routines/Weld/")
                for target in self._command_targets("/World/CellA/Routines/Weld")
            )
        )

    async def test_a_copy_points_at_its_own_commands_and_claims_no_published_routine(
        self,
    ):
        write_routine(None, ROUTINE, _short_routine())
        record_dataset(self._stage, ROUTINE, "welding-cell", 3)
        copy = "/WandelbotsNOVA/CommandRoutines/WeldCopy"
        layer = self._stage.GetRootLayer()

        Sdf.CopySpec(layer, ROUTINE, layer, copy)

        self.assertTrue(
            all(target.startswith(copy + "/") for target in self._command_targets(copy))
        )
        self.assertIsNotNone(self._reading().published)
        self.assertIsNone(self._reading(copy).published)
        self.assertTrue(self._reading(copy).published_from_copy)

    async def test_a_newer_schema_version_is_read_only_and_not_rewritten(self):
        write_routine(None, ROUTINE, _short_routine())
        self._stage.GetPrimAtPath(ROUTINE).GetAttribute(SCHEMA_VERSION_ATTRIBUTE).Set(
            99
        )
        before = self._stage.GetRootLayer().ExportToString()

        self.assertTrue(self._reading().read_only)
        with self.assertRaises(RoutineReadOnlyError):
            write_routine(ROUTINE, ROUTINE, _short_routine("Changed"))
        with self.assertRaises(RoutineReadOnlyError):
            delete_routine(ROUTINE, stage=self._stage)
        record_description(self._stage, ROUTINE, "Changed")
        self.assertEqual(before, self._stage.GetRootLayer().ExportToString())

    async def test_a_rename_with_a_bad_target_changes_nothing(self):
        write_routine(None, ROUTINE, _short_routine())
        before = self._stage.GetRootLayer().ExportToString()
        config = _short_routine("Seam")
        config.commands[1].motion_type = "PathCircle"
        config.commands[1].path_options = PathOptions(via_pose_prim_path="no path")

        with self.assertRaises(RoutineWriteError):
            write_routine(ROUTINE, "/WandelbotsNOVA/CommandRoutines/Seam", config)
        self.assertEqual(before, self._stage.GetRootLayer().ExportToString())

    async def test_a_motion_type_with_no_stored_form_changes_nothing(self):
        config = _short_routine()
        config.commands[0].motion_type = "PathTeleport"

        with self.assertRaises(RoutineWriteError):
            write_routine(None, ROUTINE, config)
        self.assertFalse(self._stage.GetPrimAtPath(ROUTINE))


OLD_ROUTINE = "/WandelbotsNova/CommandRoutines/Weld"


class TestRoutinesOfVersion290(_RoutineStageTest):
    """Version 2.90 put routines under /WandelbotsNova; they move to the NOVA scope."""

    async def test_a_routine_moves_with_its_commands(self):
        write_routine(None, OLD_ROUTINE, _short_routine())

        moved = move_routines_into_nova_scope(self._stage)

        self.assertEqual([ROUTINE], moved)
        self.assertEqual(
            _short_routine(), read_routine(self._stage.GetPrimAtPath(ROUTINE))
        )
        self.assertTrue(
            all(t.startswith(ROUTINE + "/") for t in self._command_targets())
        )
        self.assertFalse(self._stage.GetPrimAtPath("/WandelbotsNova"))

    async def test_the_move_is_one_undo_step(self):
        write_routine(None, OLD_ROUTINE, _short_routine())
        steps = count_undo_steps()

        move_routines_into_nova_scope(self._stage)
        self.assertEqual(steps + 1, count_undo_steps())
        omni.kit.undo.undo()

        self.assertTrue(self._stage.GetPrimAtPath(OLD_ROUTINE))
        self.assertFalse(self._stage.GetPrimAtPath(ROUTINE))

    async def test_a_name_the_nova_scope_has_already_gets_a_number(self):
        write_routine(None, ROUTINE, _short_routine())
        write_routine(None, OLD_ROUTINE, _short_routine())

        moved = move_routines_into_nova_scope(self._stage)

        self.assertEqual([ROUTINE + "_2"], moved)

    async def test_a_routine_another_layer_defines_stays_where_it_is(self):
        sublayer = Sdf.Layer.CreateAnonymous()
        self._stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        self._stage.SetEditTarget(Usd.EditTarget(sublayer))
        write_routine(None, OLD_ROUTINE, _short_routine())
        self._stage.SetEditTarget(Usd.EditTarget(self._stage.GetRootLayer()))
        steps = count_undo_steps()

        self.assertEqual([], move_routines_into_nova_scope(self._stage))

        self.assertEqual(steps, count_undo_steps())
        self.assertIsNotNone(sublayer.GetPrimAtPath(OLD_ROUTINE))
        self.assertTrue(self._stage.GetPrimAtPath(OLD_ROUTINE))
        self.assertFalse(self._stage.GetPrimAtPath(ROUTINE))

    async def test_an_empty_old_scope_of_a_read_only_layer_is_left_alone(self):
        sublayer = Sdf.Layer.CreateAnonymous()
        self._stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        for path in ("/WandelbotsNova", "/WandelbotsNova/CommandRoutines"):
            spec = Sdf.CreatePrimInLayer(sublayer, path)
            spec.specifier = Sdf.SpecifierDef
            spec.typeName = "Scope"
        sublayer.SetPermissionToEdit(False)

        steps = count_undo_steps()

        self.assertEqual([], move_routines_into_nova_scope(self._stage))

        self.assertEqual(steps, count_undo_steps())
        self.assertTrue(self._stage.GetPrimAtPath("/WandelbotsNova/CommandRoutines"))

    async def test_nothing_to_move_adds_no_undo_step(self):
        steps = count_undo_steps()

        self.assertEqual([], move_routines_into_nova_scope(self._stage))
        self.assertEqual(steps, count_undo_steps())


GRIPPER_TCP = "/World/gripper/body/tcp_grip"


def _gripper(stage: Usd.Stage, *, attached: bool = True) -> None:
    """A gripper beside the robot with a TCP of its own, fixed to the robot's last
    link by a joint when *attached*."""
    link_6 = UsdGeom.Xform.Define(stage, ROBOT + "/link_6")
    body = UsdGeom.Xform.Define(stage, "/World/gripper/body")
    wb_schema.ToolCenterPoint.Define(stage, GRIPPER_TCP)
    if not attached:
        return
    joint = UsdPhysics.FixedJoint.Define(stage, "/World/gripper/mount")
    joint.CreateBody0Rel().SetTargets([link_6.GetPath()])
    joint.CreateBody1Rel().SetTargets([body.GetPath()])
    tool = wb_schema.ToolAPI.Apply(stage.GetPrimAtPath("/World/gripper"))
    tool.CreateLinkBodyRel().SetTargets([body.GetPath()])


class TestTcpOnAnAttachedTool(_RoutineStageTest):
    """A gripper fixed to the robot by a joint is a prim of its own, and so is
    its TCP."""

    def _tcp_targets(self, path: str) -> list[str]:
        relationship = self._stage.GetPrimAtPath(path).GetRelationship(TCP_RELATIONSHIP)
        return [target.pathString for target in relationship.GetTargets()]

    async def test_the_routine_tcp_on_an_attached_gripper_is_stored(self):
        _gripper(self._stage)
        routine = _short_routine().model_copy(update={"tcp_name": "tcp_grip"})

        write_routine(None, ROUTINE, routine)

        self.assertEqual([GRIPPER_TCP], self._tcp_targets(ROUTINE))
        self.assertEqual(
            "tcp_grip", read_routine(self._stage.GetPrimAtPath(ROUTINE)).tcp_name
        )

    async def test_a_move_with_the_tcp_of_an_attached_gripper_is_stored(self):
        _gripper(self._stage)
        routine = _short_routine()
        routine.commands[1] = routine.commands[1].model_copy(
            update={"tcp_name": "tcp_grip"}
        )

        write_routine(None, ROUTINE, routine)

        stored = read_routine(self._stage.GetPrimAtPath(ROUTINE))
        self.assertEqual("tcp_grip", stored.commands[1].tcp_name)

    async def test_the_attached_tools_are_looked_for_once_per_write(self):
        _gripper(self._stage)
        routine = _short_routine()
        for index in (0, 1):
            routine.commands[index] = routine.commands[index].model_copy(
                update={"tcp_name": "tcp_grip"}
            )

        with patch.object(
            SchemaUtils,
            "list_motion_group_tools",
            wraps=SchemaUtils.list_motion_group_tools,
        ) as tools_listed:
            write_routine(None, ROUTINE, routine)

        self.assertEqual(1, tools_listed.call_count)

    async def test_the_tcp_of_a_tool_that_is_not_attached_is_refused(self):
        _gripper(self._stage, attached=False)
        routine = _short_routine().model_copy(update={"tcp_name": "tcp_grip"})

        with self.assertRaises(RoutineWriteError) as raised:
            write_routine(None, ROUTINE, routine)

        self.assertIn("tool attached to it", str(raised.exception))
        self.assertFalse(self._stage.GetPrimAtPath(ROUTINE))


class TestRoutineNamesAndRobots(_RoutineStageTest):
    async def test_the_name_is_the_prim_display_name(self):
        write_routine(None, ROUTINE, _short_routine("Weld seam, left!"))

        prim = self._stage.GetPrimAtPath(ROUTINE)
        self.assertEqual("Weld seam, left!", prim.GetDisplayName())
        self.assertEqual("Weld seam, left!", read_routine(prim).name)

    async def test_a_new_prim_name_starts_with_a_letter(self):
        path = new_routine_path(self._stage, "1st weld")

        self.assertEqual("r_1st_weld", Sdf.Path(path).name)

    async def test_a_prim_name_with_a_leading_underscore_is_rejected(self):
        path = "/WandelbotsNOVA/CommandRoutines/_hidden"

        with self.assertRaises(RoutineWriteError):
            write_routine(None, path, _short_routine())
        self.assertFalse(self._stage.GetPrimAtPath(path))

    async def test_a_taken_name_gets_the_next_free_number(self):
        write_routine(None, new_routine_path(self._stage, "Weld"), _short_routine())

        second = new_routine_path(self._stage, "Weld")
        third = new_routine_path(self._stage, "Weld", taken={second})

        self.assertEqual("Weld_2", Sdf.Path(second).name)
        self.assertEqual("Weld_3", Sdf.Path(third).name)

    async def test_a_rename_keeps_the_path_or_takes_a_free_sibling(self):
        write_routine(None, ROUTINE, _short_routine())
        write_routine(None, "/WandelbotsNOVA/CommandRoutines/Seam", _short_routine())

        self.assertEqual(ROUTINE, renamed_routine_path(self._stage, ROUTINE, "Weld"))
        self.assertEqual(
            "/WandelbotsNOVA/CommandRoutines/Seam_2",
            renamed_routine_path(self._stage, ROUTINE, "Seam"),
        )

    async def test_a_blank_name_gives_routine(self):
        self.assertEqual("Routine", Sdf.Path(new_routine_path(self._stage, "  ")).name)

    async def test_a_non_ascii_name_gives_a_valid_prim_name(self):
        path = new_routine_path(self._stage, "\u00dcber")

        write_routine(None, path, _short_routine("\u00dcber"))

        self.assertEqual("r___ber", Sdf.Path(path).name)
        self.assertEqual(
            "\u00dcber", read_routine(self._stage.GetPrimAtPath(path)).name
        )

    def _second_robot(self) -> None:
        robot = UsdGeom.Xform.Define(self._stage, "/World/robot2").GetPrim()
        robot.ApplyAPI(wb_schema.MotionGroupAPI)
        relationship = self._stage.GetPrimAtPath(ROUTINE).GetRelationship(
            MOTION_GROUP_RELATIONSHIP
        )
        relationship.SetTargets([ROBOT, "/World/robot2"])

    async def test_several_motion_groups_are_read_with_a_warning(self):
        write_routine(None, ROUTINE, _short_routine())
        self._second_robot()

        reading = self._reading()

        self.assertEqual(ROBOT, reading.config.robot_prim_path)
        self.assertTrue(reading.read_only)
        self.assertTrue(
            any("2 motion groups" in warning for warning in reading.warnings)
        )

    async def test_a_write_does_not_drop_a_second_motion_group(self):
        write_routine(None, ROUTINE, _short_routine())
        self._second_robot()

        with self.assertRaises(RoutineWriteError):
            write_routine(ROUTINE, ROUTINE, _short_routine())
        relationship = self._stage.GetPrimAtPath(ROUTINE).GetRelationship(
            MOTION_GROUP_RELATIONSHIP
        )
        self.assertEqual(2, len(relationship.GetTargets()))


class TestIoConditionTree(_RoutineStageTest):
    TREE = {
        "all_of": [
            {
                "condition": {
                    "io": "in_1",
                    "value": True,
                    "comparator": "COMPARATOR_EQUALS",
                    "negate": False,
                    "origin": "CONTROLLER",
                }
            },
            {
                "not": {
                    "condition": {
                        "io": "in_2",
                        "value": 0.5,
                        "comparator": "COMPARATOR_LESS",
                        "negate": True,
                        "origin": "BUS_IO",
                    }
                }
            },
        ]
    }

    def _wait_prim(self) -> Usd.Prim:
        routine = _short_routine()
        routine.commands.append(WaitForIOCommandConfig(io="in_1", value=True))
        write_routine(None, ROUTINE, routine)
        return self._stage.GetPrimAtPath(self._command_targets()[3])

    async def test_a_nested_tree_survives_an_edit_of_the_routine(self):
        prim = self._wait_prim()
        prim.SetCustomDataByKey(IO_CONDITION_KEY, to_custom_data(self.TREE))
        config = self._reading().config
        config.commands[0].selected_joint_config = [0.5] * 6
        config.global_limits = {"velocity": 100.0}

        write_routine(ROUTINE, ROUTINE, config)

        self.assertEqual(self.TREE, custom_data_value(prim, IO_CONDITION_KEY))
        self.assertEqual({"velocity": 100.0}, self._reading().config.global_limits)

    async def test_a_tree_the_planner_cannot_read_is_an_error_and_kept(self):
        prim = self._wait_prim()
        prim.SetCustomDataByKey(IO_CONDITION_KEY, to_custom_data(self.TREE))

        reading = self._reading()
        write_routine(ROUTINE, ROUTINE, reading.config)

        self.assertEqual(3, len(reading.config.commands))
        self.assertTrue(reading.errors)
        self.assertEqual(self.TREE, custom_data_value(prim, IO_CONDITION_KEY))
        self.assertIn(prim.GetPath().pathString, self._command_targets())


class TestIoTrigger(_RoutineStageTest):
    def _triggered_routine(self) -> CommandRoutinePlannerConfig:
        routine = _short_routine()
        routine.commands += [
            SetIOCommandConfig(
                io="out_1",
                value=True,
                trigger=IOTriggerConfig(
                    kind="distance", value=25.0, reference="previous"
                ),
            ),
            WaitForIOCommandConfig(
                io="in_1",
                value=True,
                timeout_ms=100,
                trigger=IOTriggerConfig(kind="time", value=0.5, reference="next"),
            ),
            PauseOnIOCommandConfig(
                io="in_2",
                value=3,
                trigger=IOTriggerConfig(kind="path_fraction", value=0.25),
            ),
        ]
        return routine

    async def test_every_trigger_kind_comes_back_as_it_was_stored(self):
        write_routine(None, ROUTINE, self._triggered_routine())

        reading = self._reading()

        self.assertEqual(self._triggered_routine(), reading.config)
        self.assertEqual([], reading.errors)
        set_io = self._stage.GetPrimAtPath(self._command_targets()[3])
        self.assertEqual("distance", set_io.GetAttribute(IO_AT_KIND_ATTRIBUTE).Get())
        self.assertAlmostEqual(
            25.0, set_io.GetAttribute(IO_AT_DISTANCE_ATTRIBUTE).Get()
        )

    async def test_removing_a_trigger_clears_its_attributes(self):
        write_routine(None, ROUTINE, self._triggered_routine())
        config = self._triggered_routine()
        config.commands[3].trigger = None

        write_routine(ROUTINE, ROUTINE, config)

        set_io = self._stage.GetPrimAtPath(self._command_targets()[3])
        for name in (
            IO_AT_KIND_ATTRIBUTE,
            IO_AT_DISTANCE_ATTRIBUTE,
            IO_AT_REFERENCE_ATTRIBUTE,
        ):
            self.assertFalse(set_io.GetAttribute(name), name)
        self.assertEqual(config, self._reading().config)

    async def test_an_unreadable_trigger_is_an_error_and_the_command_is_kept(self):
        write_routine(None, ROUTINE, self._triggered_routine())
        pause = self._stage.GetPrimAtPath(self._command_targets()[5])
        pause.GetAttribute(IO_AT_PATH_FRACTION_ATTRIBUTE).Set(1.5)

        reading = self._reading()
        write_routine(ROUTINE, ROUTINE, reading.config)

        self.assertEqual(5, len(reading.config.commands))
        self.assertTrue(any("IO trigger" in error for error in reading.errors))
        self.assertIn(pause.GetPath().pathString, self._command_targets())
        self.assertAlmostEqual(
            1.5, pause.GetAttribute(IO_AT_PATH_FRACTION_ATTRIBUTE).Get()
        )

    async def test_a_time_trigger_needs_a_reference(self):
        with self.assertRaises(ValueError):
            IOTriggerConfig(kind="time", value=0.5)


class TestWriteCommandRoutine(_RoutineStageTest):
    """Every write is one undo step and edits the prims in place."""

    async def test_undo_takes_a_new_routine_away_again(self):
        write_routine(None, ROUTINE, _short_routine())

        omni.kit.undo.undo()

        self.assertEqual([], routine_prims(self._stage))

    async def test_undo_brings_a_deleted_routine_back(self):
        write_routine(None, ROUTINE, _short_routine())
        write_routine(ROUTINE, None, None)
        self.assertEqual([], routine_prims(self._stage))

        omni.kit.undo.undo()

        self.assertEqual(
            _short_routine(), read_routine(self._stage.GetPrimAtPath(ROUTINE))
        )

    async def test_a_rename_moves_the_prim_and_keeps_the_targets(self):
        write_routine(None, ROUTINE, _short_routine())
        renamed = "/WandelbotsNOVA/CommandRoutines/Seam"

        write_routine(ROUTINE, renamed, _short_routine("Seam"))

        self.assertFalse(self._stage.GetPrimAtPath(ROUTINE))
        self.assertTrue(
            all(
                target.startswith(renamed + "/")
                for target in self._command_targets(renamed)
            )
        )
        self.assertEqual(
            _short_routine("Seam"), read_routine(self._stage.GetPrimAtPath(renamed))
        )
        omni.kit.undo.undo()
        self.assertFalse(self._stage.GetPrimAtPath(renamed))
        self.assertEqual("Weld", read_routine(self._stage.GetPrimAtPath(ROUTINE)).name)

    async def test_an_edit_is_one_undo_step(self):
        write_routine(None, ROUTINE, _short_routine())
        steps = count_undo_steps()
        edited = _short_routine()
        edited.commands[1].motion_type = "PathCartesianPTP"
        edited.commands.append(MarkerCommandConfig(name="done"))

        write_routine(ROUTINE, ROUTINE, edited)

        self.assertEqual(steps + 1, count_undo_steps())
        omni.kit.undo.undo()
        self.assertEqual(
            _short_routine(), read_routine(self._stage.GetPrimAtPath(ROUTINE))
        )

    async def test_deleting_a_command_removes_its_prim_and_its_target_together(self):
        write_routine(None, ROUTINE, _short_routine())
        targets = self._command_targets()
        shorter = _short_routine()
        del shorter.commands[1]

        write_routine(ROUTINE, ROUTINE, shorter)

        self.assertEqual([targets[0], targets[2]], self._command_targets())
        self.assertFalse(self._stage.GetPrimAtPath(targets[1]))
        omni.kit.undo.undo()
        self.assertEqual(targets, self._command_targets())
        self.assertTrue(self._stage.GetPrimAtPath(targets[1]))

    async def test_a_property_a_newer_build_added_survives_an_edit(self):
        write_routine(None, ROUTINE, _short_routine())
        command = self._stage.GetPrimAtPath(self._command_targets()[1])
        command.CreateAttribute(
            NAMESPACE + "future:weave", Sdf.ValueTypeNames.Double
        ).Set(2.0)
        edited = _short_routine()
        edited.commands[1].limits_override = {"tcp_velocity_limit": 50.0}

        write_routine(ROUTINE, ROUTINE, edited)

        self.assertEqual(2.0, command.GetAttribute(NAMESPACE + "future:weave").Get())

    async def test_a_routine_another_layer_defines_is_deleted(self):
        sublayer = Sdf.Layer.CreateAnonymous()
        self._stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        with Usd.EditContext(self._stage, sublayer):
            write_routine(None, ROUTINE, _short_routine())

        write_routine(ROUTINE, None, None)

        self.assertEqual([], routine_prims(self._stage))


class TestPublishedRoutine(_RoutineStageTest):
    async def test_the_published_values_are_read_only(self):
        write_routine(None, ROUTINE, _short_routine())

        record_dataset(self._stage, ROUTINE, "welding-cell", 3)

        published = self._reading().published
        self.assertEqual(("welding-cell", 3), (published.dataset, published.revision))
        attribute = self._stage.GetPrimAtPath(ROUTINE).GetAttribute(
            PUBLISHED_DATASET_ATTRIBUTE
        )
        self.assertTrue(attribute.GetCustomDataByKey(READ_ONLY_KEY))

    async def test_an_edit_after_publishing_is_seen(self):
        write_routine(None, ROUTINE, _short_routine())
        record_dataset(self._stage, ROUTINE, "welding-cell", 3)
        prim = self._stage.GetPrimAtPath(ROUTINE)
        self.assertTrue(unchanged_since_published(prim))

        write_routine(
            ROUTINE,
            ROUTINE,
            _short_routine().model_copy(update={"payload_name": "gripper"}),
        )

        self.assertFalse(unchanged_since_published(prim))

    async def test_a_rename_stays_published(self):
        write_routine(None, ROUTINE, _short_routine())
        record_dataset(self._stage, ROUTINE, "welding-cell", 3)
        renamed = "/WandelbotsNOVA/CommandRoutines/Seam"

        write_routine(ROUTINE, renamed, _short_routine("Seam"))

        self.assertEqual("welding-cell", self._reading(renamed).published.dataset)

    async def test_writing_a_copy_drops_the_published_values(self):
        write_routine(None, ROUTINE, _short_routine())
        record_dataset(self._stage, ROUTINE, "welding-cell", 3)
        copy = "/WandelbotsNOVA/CommandRoutines/WeldCopy"
        layer = self._stage.GetRootLayer()
        Sdf.CopySpec(layer, ROUTINE, layer, copy)

        write_routine(copy, copy, _short_routine("Weld copy"))

        self.assertFalse(
            self._stage.GetPrimAtPath(copy).GetAttribute(PUBLISHED_DATASET_ATTRIBUTE)
        )
        self.assertNotEqual(self._reading().routine_id, self._reading(copy).routine_id)
        self.assertIsNotNone(self._reading().published)
