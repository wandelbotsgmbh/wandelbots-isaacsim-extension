"""Unit tests for turning a planner configuration into NOVA command routines.

No stage and no network: the motion group setup fetch and the motion group lookup are the
only parts that need either, and both are patched out.
"""

from __future__ import annotations

from unittest.mock import patch

import omni.kit.test
from pxr import Gf, Usd, UsdGeom
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.core.teaching_datasets import routine_builder as builder
from wandelbots.omni.utils.scene import SceneUtils
from wandelbots.omni.core.teaching_datasets.routine_models import CommandRoutine, unwrap
from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    DEFAULT_JOINTS,
    MOTION_GROUP,
    MOTION_GROUP_MODEL,
    FakePlannerConfig,
    FakePoseConfig,
    taught_poses,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    DirectionConstraintConfig,
    PathOptions,
)
import json
from contextlib import asynccontextmanager
from types import SimpleNamespace
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    CommandRoutinePlannerConfig,
    RoutineCollisionSetup,
    WaitForTimeCommandConfig,
    routine_entry_label,
)

_SETUP = wb_v2_models.MotionGroupSetup(
    motion_group_model=MOTION_GROUP_MODEL, cycle_time=4
)


async def _build(config, *, bindings=None, motion_group: str | None = MOTION_GROUP):
    """Build routines for *config*, defaulting every pose to a published binding."""
    if bindings is None:
        bindings = {
            pose.prim_path: builder.PoseBinding(pose_id=f"id-{pose.prim_path[-2:]}")
            for pose in config.poses
        }

    async def _setups(_config, _stage, tcp_names):
        return {tcp: _SETUP for tcp in tcp_names}

    with (
        patch.object(builder, "fetch_motion_group_setups", _setups),
        patch.object(builder, "motion_group_id", lambda _c, _s: motion_group),
    ):
        return await builder.build_command_routines(
            config, stage=object(), bindings=bindings
        )


class TestSingleTcpSkill(omni.kit.test.AsyncTestCase):
    async def test_one_routine_with_a_command_per_target_pose(self):
        config = FakePlannerConfig(poses=taught_poses("p0", "p1", "p2"))
        result = await _build(config)

        self.assertEqual(len(result.routines), 1)
        # The first pose is the start, not a target.
        self.assertEqual(len(result.routines[0].commands), 2)
        self.assertEqual(result.warnings, [])

    async def test_routine_carries_the_skill_name_and_context(self):
        config = FakePlannerConfig(poses=taught_poses("p0", "p1"))
        routine = (await _build(config)).routines[0]

        self.assertEqual(routine.name, "Weld seam")
        self.assertEqual(routine.tcp, "tcp_torch")
        self.assertEqual(routine.motion_group.id, MOTION_GROUP)
        self.assertEqual(routine.start_joint_position, DEFAULT_JOINTS)
        self.assertEqual(
            routine.motion_group_setup.motion_group_model, MOTION_GROUP_MODEL
        )

    async def test_motion_types_map_straight_onto_path_definitions(self):
        config = FakePlannerConfig(
            poses=taught_poses(
                "p0",
                ("p1", {"motion_type": "PathCartesianPTP"}),
                ("p2", {"motion_type": "PathLine"}),
            )
        )
        routine = (await _build(config)).routines[0]
        self.assertEqual(
            [
                unwrap(unwrap(c).path_type).path_definition_name
                for c in routine.commands
            ],
            ["PathCartesianPTP", "PathLine"],
        )

    async def test_targets_reference_the_published_poses(self):
        """Commands point at dataset poses, so editing a pose changes the motion."""
        config = FakePlannerConfig(poses=taught_poses("p0", "p1", "p2"))
        routine = (await _build(config)).routines[0]
        self.assertEqual(
            [unwrap(unwrap(c).target).dataset_pose for c in routine.commands],
            ["id-p1", "id-p2"],
        )
        self.assertEqual(
            [unwrap(unwrap(c).target).type for c in routine.commands],
            ["local_pose"] * 2,
        )

    async def test_serialized_routine_carries_every_discriminator(self):
        """The union tags are the only thing telling the server which variant it got."""
        config = FakePlannerConfig(poses=taught_poses("p0", "p1"))
        payload = (await _build(config)).routines[0].to_dict()
        command = payload["commands"][0]

        self.assertEqual(command["type"], "motion_command")
        self.assertEqual(command["target"]["type"], "local_pose")
        self.assertEqual(
            command["path_type"]["path_definition_name"], "PathCartesianPTP"
        )

    async def test_built_routine_satisfies_the_schema(self):
        config = FakePlannerConfig(poses=taught_poses("p0", "p1"))
        payload = (await _build(config)).routines[0].to_dict()
        self.assertIsNotNone(CommandRoutine.model_validate(payload))

    async def test_identifier_is_deterministic(self):
        config = FakePlannerConfig(poses=taught_poses("p0", "p1"))
        first = (await _build(config)).routines[0].command_routine
        second = (await _build(config)).routines[0].command_routine
        self.assertEqual(first, second)

    async def test_identifier_is_a_readable_slug(self):
        """It shows up in the NOVA UI and in every routine reference, so it is derived
        from the name rather than hashed."""
        self.assertEqual(builder.routine_id_for("Weld seam", 0, 1), "weld-seam")

    async def test_split_segments_get_distinct_identifiers(self):
        self.assertNotEqual(
            builder.routine_id_for("Weld seam", 0, 2),
            builder.routine_id_for("Weld seam", 1, 2),
        )


class TestMultiTcpSkill(omni.kit.test.AsyncTestCase):
    def _config(self):
        return FakePlannerConfig(
            poses=taught_poses(
                "p0",
                ("p1", {"tcp_name": "a"}),
                ("p2", {"tcp_name": "a"}),
                ("p3", {"tcp_name": "b"}),
                ("p4", {"tcp_name": "b"}),
                ("p5", {"tcp_name": "a"}),
            )
        )

    async def test_one_routine_per_contiguous_tcp_run(self):
        result = await _build(self._config())
        self.assertEqual([r.tcp for r in result.routines], ["a", "b", "a"])
        self.assertEqual([len(r.commands) for r in result.routines], [2, 2, 1])

    async def test_an_overlay_at_the_tcp_change_is_sent_once(self):
        config = self._config()
        motion = SimpleNamespace(type="motion_command")
        # p0 is the start; the wait follows p2, the last pose of the first run.
        config.commands = [
            motion,
            motion,
            motion,
            WaitForTimeCommandConfig(duration_ms=200),
            motion,
            motion,
            motion,
        ]

        result = await _build(config)

        waits = [
            command
            for routine in result.routines
            for command in routine.commands
            if "wait_for_time" in json.dumps(command.to_dict())
        ]
        self.assertEqual(1, len(waits))

    async def test_routines_are_numbered(self):
        result = await _build(self._config())
        self.assertEqual(
            [r.name for r in result.routines],
            ["Weld seam #1", "Weld seam #2", "Weld seam #3"],
        )

    async def test_routines_chain_through_their_start_joints(self):
        """A run starts at the previous run's last pose."""
        config = self._config()
        p2_joints = [0.2] * len(DEFAULT_JOINTS)
        p4_joints = [0.4] * len(DEFAULT_JOINTS)
        config.poses[2].selected_joint_config = p2_joints
        config.poses[4].selected_joint_config = p4_joints

        result = await _build(config)

        starts = [routine.start_joint_position for routine in result.routines]
        self.assertEqual([DEFAULT_JOINTS, p2_joints, p4_joints], starts)

    async def test_identifiers_are_distinct(self):
        result = await _build(self._config())
        self.assertEqual(len({r.command_routine for r in result.routines}), 3)

    async def test_the_split_itself_is_no_warning(self):
        # Planning and running in parts is expected; only the export mentions it.
        result = await _build(self._config())
        self.assertEqual([], result.warnings)

    async def test_every_routine_satisfies_the_schema(self):
        result = await _build(self._config())
        for routine in result.routines:
            self.assertIsNotNone(CommandRoutine.from_dict(routine.to_dict()))


class TestMotionSettings(omni.kit.test.AsyncTestCase):
    async def test_skill_blending_becomes_the_routine_default(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1"),
            global_blending={
                "blending_name": "BlendingAuto",
                "min_velocity_in_percent": 40,
            },
        )
        payload = (await _build(config)).routines[0].to_dict()
        self.assertEqual(
            payload["default_motion_settings"]["blending"],
            {
                "type": "blending_auto",
                "blending_name": "BlendingAuto",
                "min_velocity_in_percent": 40,
            },
        )

    async def test_skill_limits_become_the_routine_default(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1"),
            global_limits_override={"tcp_velocity_limit": 250.0},
        )
        payload = (await _build(config)).routines[0].to_dict()
        self.assertEqual(
            payload["default_motion_settings"]["limits_override"],
            {"tcp_velocity_limit": 250.0},
        )

    async def test_pose_override_becomes_command_settings(self):
        config = FakePlannerConfig(
            poses=taught_poses(
                "p0", ("p1", {"blending": {"position_zone_radius": 5.0}})
            )
        )
        payload = (await _build(config)).routines[0].to_dict()
        blending = payload["commands"][0]["motion_settings"]["blending"]
        # The persisted dict predates the discriminator, which is backfilled on read.
        self.assertEqual(blending["blending_name"], "BlendingPosition")
        self.assertEqual(blending["position_zone_radius"], 5.0)

    async def test_no_override_leaves_motion_settings_absent(self):
        """Absent means "inherit"; sending null would suppress the default instead."""
        config = FakePlannerConfig(poses=taught_poses("p0", "p1"))
        payload = (await _build(config)).routines[0].to_dict()
        self.assertNotIn("motion_settings", payload["commands"][0])

    async def test_no_skill_settings_leaves_the_default_absent(self):
        config = FakePlannerConfig(poses=taught_poses("p0", "p1"))
        payload = (await _build(config)).routines[0].to_dict()
        self.assertNotIn("default_motion_settings", payload)

    async def test_legacy_auto_blending_is_normalized(self):
        """The planner's pre-`global_blending` pair means exactly BlendingAuto."""
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1"),
            auto_blending=True,
            blending_min_velocity_percent=70,
        )
        payload = (await _build(config)).routines[0].to_dict()
        self.assertEqual(
            payload["default_motion_settings"]["blending"],
            {
                "type": "blending_auto",
                "blending_name": "BlendingAuto",
                "min_velocity_in_percent": 70,
            },
        )

    async def test_explicit_blending_wins_over_the_legacy_pair(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1"),
            auto_blending=True,
            blending_min_velocity_percent=70,
            global_blending={"position_zone_radius": 3.0},
        )
        payload = (await _build(config)).routines[0].to_dict()
        self.assertEqual(
            payload["default_motion_settings"]["blending"]["blending_name"],
            "BlendingPosition",
        )


class TestPostureTargets(omni.kit.test.AsyncTestCase):
    async def test_joint_space_move_pins_the_posture(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", ("p1", {"motion_type": "PathJointPTP"}))
        )
        command = unwrap((await _build(config)).routines[0].commands[0])

        self.assertEqual(unwrap(command.target).type, "joint_position")
        self.assertEqual(unwrap(command.target).joints, DEFAULT_JOINTS)
        self.assertEqual(unwrap(command.path_type).path_definition_name, "PathJointPTP")

    async def test_a_resolved_joint_space_move_targets_its_joints(self):
        """NOVA plans a joint PTP only to a joint position, not to an inline pose."""
        config = FakePlannerConfig(
            poses=taught_poses("p0", ("p1", {"motion_type": "PathJointPTP"}))
        )
        bindings = {
            pose.prim_path: builder.PoseBinding(
                pose_id=pose.prim_path, carries_posture=True, target=object()
            )
            for pose in config.poses
        }
        command = unwrap(
            (await _build(config, bindings=bindings)).routines[0].commands[0]
        )

        self.assertEqual(unwrap(command.target).type, "joint_position")
        self.assertEqual(unwrap(command.target).joints, DEFAULT_JOINTS)

    async def test_joint_space_move_without_joints_falls_back(self):
        config = FakePlannerConfig(
            poses=[
                FakePoseConfig("/World/poses/p0", selected_joint_config=DEFAULT_JOINTS),
                FakePoseConfig("/World/poses/p1", motion_type="PathJointPTP"),
            ]
        )
        result = await _build(config)
        command = unwrap(result.routines[0].commands[0])

        self.assertEqual(
            unwrap(command.path_type).path_definition_name, "PathCartesianPTP"
        )
        self.assertTrue(any("joint-space" in w for w in result.warnings))

    async def test_pose_that_cannot_carry_a_posture_pins_it_on_the_target(self):
        """Motion groups outside the branch model have no `kinematic_configuration`."""
        config = FakePlannerConfig(poses=taught_poses("p0", "p1"))
        bindings = {
            pose.prim_path: builder.PoseBinding("id-x", carries_posture=False)
            for pose in config.poses
        }
        command = unwrap(
            (await _build(config, bindings=bindings)).routines[0].commands[0]
        )
        self.assertEqual(unwrap(command.target).type, "joint_position")

    async def test_unsupported_motion_type_falls_back_with_a_warning(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", ("p1", {"motion_type": "PathHelix"}))
        )
        result = await _build(config)
        self.assertEqual(
            unwrap(
                unwrap(result.routines[0].commands[0]).path_type
            ).path_definition_name,
            "PathCartesianPTP",
        )
        self.assertTrue(any("unsupported motion type" in w for w in result.warnings))


class TestCollisionFreeSkill(omni.kit.test.AsyncTestCase):
    async def test_becomes_one_routine_of_generated_paths(self):
        """Not a request per pose pair: chaining is implicit and the setup appears once."""
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1", "p2"), plan_collision_free=True
        )
        result = await _build(config)

        self.assertEqual(len(result.routines), 1)
        self.assertEqual(len(result.routines[0].commands), 2)
        payload = result.routines[0].to_dict()
        for command in payload["commands"]:
            self.assertIn("generator", command)
            self.assertNotIn("path_type", command)

    async def test_algorithm_and_iterations_reach_the_generator(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1"),
            plan_collision_free=True,
            cf_max_iterations=555,
        )
        payload = (await _build(config)).routines[0].to_dict()
        algorithm = payload["commands"][0]["generator"]["algorithm"]
        # Compared field by field rather than whole: the generated model fills in the
        # spec's defaults (step size, smoothing, blending) and pinning those here would
        # make this test fail whenever the server changes one.
        self.assertEqual(algorithm["algorithm_name"], "RRTConnectAlgorithm")
        self.assertEqual(algorithm["max_iterations"], 555)
        # The server discriminates the union on `type`, which the generated model omits.
        self.assertEqual(algorithm["type"], "rrt_connect")

    async def test_the_step_size_travels_with_the_routine(self):
        """A skill replanned from a dataset has to search the way it was taught."""
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1"),
            plan_collision_free=True,
            cf_step_size=0.05,
        )
        payload = (await _build(config)).routines[0].to_dict()
        algorithm = payload["commands"][0]["generator"]["algorithm"]
        self.assertEqual(algorithm["algorithm_name"], "RRTConnectAlgorithm")
        self.assertEqual(algorithm["step_size"], 0.05)
        self.assertIs(algorithm["adaptive_step_size"], False)

    async def test_a_pose_without_joints_no_longer_drops_a_segment(self):
        """The previous pairwise form skipped a pair whose poses lacked joint values."""
        config = FakePlannerConfig(
            poses=[
                FakePoseConfig("/World/poses/p0", selected_joint_config=DEFAULT_JOINTS),
                FakePoseConfig("/World/poses/p1"),
                FakePoseConfig("/World/poses/p2"),
            ],
            plan_collision_free=True,
        )
        result = await _build(config)
        self.assertEqual(len(result.routines[0].commands), 2)

    async def test_routine_satisfies_the_schema(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1"), plan_collision_free=True
        )
        payload = (await _build(config)).routines[0].to_dict()
        self.assertIsNotNone(CommandRoutine.model_validate(payload))


class TestDegenerateSkills(omni.kit.test.AsyncTestCase):
    async def test_no_poses_produces_no_routine(self):
        result = await _build(FakePlannerConfig(poses=[]))
        self.assertEqual(result.routines, [])

    async def test_a_single_pose_has_no_motion(self):
        result = await _build(FakePlannerConfig(poses=taught_poses("p0")))
        self.assertEqual(result.routines, [])
        self.assertTrue(any("fewer than two" in w for w in result.warnings))

    async def test_start_pose_without_joints_is_reported(self):
        config = FakePlannerConfig(
            poses=[
                FakePoseConfig("/World/poses/p0"),
                FakePoseConfig("/World/poses/p1", selected_joint_config=DEFAULT_JOINTS),
            ]
        )
        result = await _build(config)
        self.assertEqual(result.routines, [])
        self.assertTrue(any("start pose" in w for w in result.warnings))

    async def test_target_pose_missing_from_the_dataset_is_reported(self):
        """A command cannot reference a pose the dataset does not contain."""
        config = FakePlannerConfig(poses=taught_poses("p0", "p1"))
        bindings = {config.poses[0].prim_path: builder.PoseBinding("id-p0")}
        result = await _build(config, bindings=bindings)

        self.assertEqual(result.routines, [])
        self.assertTrue(
            any("not part of the published dataset" in w for w in result.warnings)
        )

    async def test_missing_motion_group_leaves_the_reference_out(self):
        config = FakePlannerConfig(poses=taught_poses("p0", "p1"))
        payload = (await _build(config, motion_group=None)).routines[0].to_dict()
        self.assertNotIn("motion_group", payload)


class TestJointConfigSelection(omni.kit.test.AsyncTestCase):
    async def test_explicit_selection_wins(self):
        pose = FakePoseConfig(
            "/p", selected_joint_config=[1.0], joint_configs=[[2.0], [3.0]]
        )
        self.assertEqual(builder.get_joint_config(pose), [1.0])

    async def test_falls_back_to_the_selected_index(self):
        pose = FakePoseConfig("/p", joint_configs=[[2.0], [3.0]], selected_config_idx=1)
        self.assertEqual(builder.get_joint_config(pose), [3.0])

    async def test_no_configuration_available(self):
        self.assertIsNone(builder.get_joint_config(FakePoseConfig("/p")))

    async def test_index_out_of_range(self):
        pose = FakePoseConfig("/p", joint_configs=[[2.0]], selected_config_idx=9)
        self.assertIsNone(builder.get_joint_config(pose))


# -- segment settings ------------------------------------------------------------------

_VIA_POSE = wb_v2_models.Pose(position=[10.0, 20.0, 30.0], orientation=[0.0, 0.0, 0.0])


def _resolve_via(_stage, prim_path):
    """Stand in for the stage: every prim named like a via pose exists, nothing else."""
    return _VIA_POSE if prim_path.endswith("via") else None


class TestSegmentPaths(omni.kit.test.AsyncTestCase):
    """The segment settings a pose carries beyond its motion type."""

    async def _routine(self, config):
        with patch.object(builder, "resolve_pose_for_prim", _resolve_via):
            return await _build(config)

    async def test_circle_carries_its_via_pose_inline_in_the_world(self):
        options = PathOptions(via_pose_prim_path="/World/poses/via")
        config = FakePlannerConfig(
            poses=taught_poses(
                "p0", ("p1", {"motion_type": "PathCircle", "path_options": options})
            )
        )
        result = await self._routine(config)

        path = unwrap(unwrap(result.routines[0].commands[0]).path_type)
        self.assertEqual(path.path_definition_name, "PathCircle")
        via = unwrap(path.via_pose)
        self.assertEqual(via.type, "inline_pose")
        self.assertEqual(via.pose.position, [10.0, 20.0, 30.0])
        self.assertEqual(unwrap(via.frame).type, "world")
        self.assertEqual(via.tcp, "tcp_torch")
        self.assertEqual(result.warnings, [])

    async def test_circle_without_a_via_pose_falls_back_with_a_warning(self):
        options = PathOptions(via_pose_prim_path="/World/poses/gone")
        config = FakePlannerConfig(
            poses=taught_poses(
                "p0", ("p1", {"motion_type": "PathCircle", "path_options": options})
            )
        )
        result = await self._routine(config)

        path = unwrap(unwrap(result.routines[0].commands[0]).path_type)
        self.assertEqual(path.path_definition_name, "PathCartesianPTP")
        self.assertEqual(len(result.warnings), 1)

    async def test_spline_control_poses_become_via_points(self):
        options = PathOptions(
            control_pose_prim_paths=["/World/poses/a-via", "/World/poses/b-via"],
            control_path_parameters=[0.3],
        )
        config = FakePlannerConfig(
            poses=taught_poses(
                "p0",
                ("p1", {"motion_type": "PathCubicSpline", "path_options": options}),
            )
        )
        result = await self._routine(config)

        path = unwrap(unwrap(result.routines[0].commands[0]).path_type)
        self.assertEqual(path.path_definition_name, "PathCubicSpline")
        # The second control pose is spaced evenly because the user set no parameter.
        self.assertEqual(
            [point.path_parameter for point in path.via_points], [0.3, 2 / 3]
        )
        self.assertEqual(result.warnings, [])

    async def test_constrained_paths_carry_the_constraint(self):
        options = PathOptions(
            direction_constraint=DirectionConstraintConfig(
                world=[1.0, 0.0, 0.0], tcp=[0.0, 1.0, 0.0], tolerance_deg=2.5
            ),
            constrained_orientation_deg=15.0,
        )
        config = FakePlannerConfig(
            poses=taught_poses(
                "p0",
                (
                    "p1",
                    {
                        "motion_type": "PathDirectionConstrainedCartesianPTP",
                        "path_options": options,
                    },
                ),
            )
        )
        result = await self._routine(config)

        path = unwrap(unwrap(result.routines[0].commands[0]).path_type)
        self.assertEqual(
            path.path_definition_name, "PathDirectionConstrainedCartesianPTP"
        )
        self.assertEqual(path.constraint.world, [1.0, 0.0, 0.0])
        self.assertEqual(path.constraint.tcp, [0.0, 1.0, 0.0])
        self.assertEqual(path.constraint.tolerance, 2.5)
        # The rotation about the constraint axis has no field in a routine.
        self.assertEqual(len(result.warnings), 1)

    async def test_a_constrained_collision_free_segment_keeps_its_constraint(self):
        options = PathOptions(direction_constraint=DirectionConstraintConfig())
        config = FakePlannerConfig(
            poses=taught_poses(
                "p0",
                (
                    "p1",
                    {
                        "motion_type": "PathDirectionConstrainedCartesianPTP",
                        "path_options": options,
                    },
                ),
            ),
            collision_setup="cell",
        )
        result = await self._routine(config)

        command = unwrap(result.routines[0].commands[0])
        self.assertEqual(command.generator.constraint.world, [0.0, 0.0, 1.0])

    async def test_a_segment_with_its_own_scene_starts_a_searched_part(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1", ("p2", {"collision_setup": "cell"}))
        )
        result = await self._routine(config)

        self.assertEqual(2, len(result.routines))
        self.assertNotIn("generator", result.routines[0].to_dict()["commands"][0])
        self.assertIn("generator", result.routines[1].to_dict()["commands"][0])

    async def test_a_segment_opting_out_of_the_scene_stays_explicit(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1", ("p2", {"collision_check": False})),
            collision_setup="cell",
        )
        result = await self._routine(config)

        payload = result.routines[0].to_dict()
        self.assertIn("generator", payload["commands"][0])
        self.assertNotIn("generator", payload["commands"][1])
        self.assertEqual(result.warnings, [])

    async def test_a_scene_the_instance_lacks_names_the_moves_through_it(self):
        from wandelbots.omni.core.planning_setup import CollisionSetupNotFoundError

        config = FakePlannerConfig(
            poses=taught_poses(
                "home", "pick", ("place", {"collision_setup": "with part"})
            )
        )

        async def missing(_config, _stage, _keys):
            raise CollisionSetupNotFoundError(
                "The collision setup 'with part' is not on this NOVA instance.",
                "with part",
            )

        with (
            patch.object(builder, "fetch_motion_group_setups", missing),
            self.assertRaises(CollisionSetupNotFoundError) as raised,
        ):
            await builder.build_command_routines(
                config,
                stage=object(),
                bindings={
                    p.prim_path: builder.PoseBinding(pose_id=p.prim_path)
                    for p in config.poses
                },
            )

        self.assertIn("place", str(raised.exception))
        self.assertNotIn("pick", str(raised.exception))

    async def test_pick_and_place_splits_into_approach_transfer_and_home(self):
        transfer = {"collision_setup": "with part", "payload_name": "part"}
        config = FakePlannerConfig(
            poses=taught_poses(
                "home",
                "above",
                "pick",
                ("lift", transfer),
                ("place", transfer),
                "back",
            ),
            collision_setup="empty gripper",
        )
        result = await self._routine(config)

        self.assertEqual(
            [2, 2, 1], [len(routine.commands) for routine in result.routines]
        )
        self.assertEqual(
            ["Weld seam #1", "Weld seam #2", "Weld seam #3"],
            [routine.name for routine in result.routines],
        )


_SCENE = '{"colliders": {"box": {"shape": {"shape_type": "sphere", "radius": 10.0}}}}'


class TestRoutineOwnSetupInRequests(omni.kit.test.AsyncTestCase):
    """The routine's own copies replace the store lookups when they are selected."""

    async def _setups(self, config):
        captured: dict = {}

        async def context(_api_client, **kwargs):
            captured.update(kwargs)
            return SimpleNamespace(
                description=SimpleNamespace(),
                mounting=None,
                collision_setups=kwargs.get("collision_setups"),
            )

        setups = await self._setups_for(
            config, {None}, context=context, load_payload=builder.load_payload
        )
        return captured, setups[None]

    async def _setups_for(self, config, keys, *, context, load_payload):
        @asynccontextmanager
        async def client(_config):
            yield object()

        stream = SimpleNamespace(
            cell="cell",
            controller="kuka",
            motion_group="0@kuka",
            get_api_configuration=lambda: object(),
        )
        stage = SimpleNamespace(
            GetPrimAtPath=lambda _path: SimpleNamespace(IsValid=lambda: True)
        )
        with (
            patch.object(
                builder,
                "get_motion_group_configuration_from_prim",
                lambda _prim: SimpleNamespace(motion_stream_configuration=stream),
            ),
            patch.object(builder, "get_api_client_from_config", client),
            patch.object(builder, "fetch_motion_group_context", context),
            patch.object(builder, "load_payload", load_payload),
            patch.object(builder, "find_tcp_offset", lambda _description, _tcp: None),
            patch.object(
                builder, "build_motion_group_setup", lambda *_args, **kwargs: kwargs
            ),
        ):
            return await builder.fetch_motion_group_setups(config, stage, keys)

    async def test_the_selected_scene_copy_is_sent_instead_of_its_name(self):
        config = CommandRoutinePlannerConfig(
            name="Weld seam",
            robot_prim_path="/World/robot",
            collision_setup=routine_entry_label("safety"),
            routine_collision_setup=RoutineCollisionSetup(
                name="safety", setup=json.loads(_SCENE)
            ),
        )

        captured, _setup = await self._setups(config)

        self.assertIsNone(captured["collision_setup_name"])
        self.assertEqual(
            captured["collision_setups"],
            {"safety": wb_v2_models.CollisionSetup.from_json(_SCENE)},
        )

    async def test_each_part_gets_its_own_scene_and_payload(self):
        config = CommandRoutinePlannerConfig(
            name="Pick", robot_prim_path="/World/robot", tcp_name="tcp"
        )
        approach = builder.RunSetup("tcp", "empty gripper", None)
        transfer = builder.RunSetup("tcp", "with part", "part")
        scenes: list = []

        async def context(_api_client, **kwargs):
            scenes.append(kwargs["collision_setup_name"])
            return SimpleNamespace(
                description=SimpleNamespace(),
                mounting=None,
                collision_setups={kwargs["collision_setup_name"]: "scene"},
            )

        async def load(_api_client, _cell, _config, name):
            return f"payload {name}" if name else None

        setups = await self._setups_for(
            config, {approach, transfer}, context=context, load_payload=load
        )

        self.assertEqual({"empty gripper", "with part"}, set(scenes))
        self.assertIsNone(setups[approach]["payload"])
        self.assertEqual("payload part", setups[transfer]["payload"])
        self.assertEqual({"with part": "scene"}, setups[transfer]["collision_setups"])

    async def test_the_selected_payload_copy_is_sent(self):
        config = CommandRoutinePlannerConfig(
            name="Weld seam",
            robot_prim_path="/World/robot",
            payload_name=routine_entry_label("gripper"),
            routine_payload={"name": "gripper", "payload": 2.5},
        )

        _captured, setup = await self._setups(config)

        self.assertEqual(setup["payload"].payload, 2.5)

    async def test_a_stored_scene_is_named(self):
        config = CommandRoutinePlannerConfig(
            name="Weld seam", robot_prim_path="/World/robot", collision_setup="safety"
        )

        captured, _setup = await self._setups(config)

        self.assertEqual(captured["collision_setup_name"], "safety")
        self.assertIsNone(captured["collision_setups"])


class TestTargetsAreWorldPoses(omni.kit.test.AsyncTestCase):
    """Requests carry the robot's stage mounting, so targets stay in the world."""

    async def test_a_pose_under_a_moved_robot_keeps_its_world_position(self):
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        robot = UsdGeom.Xform.Define(stage, "/World/robot")
        robot.AddTranslateOp().Set(Gf.Vec3d(1.0, 0.0, 0.0))
        pose = UsdGeom.Xform.Define(stage, "/World/robot/link_0/pose")
        pose.AddTranslateOp().Set(Gf.Vec3d(1.0, 0.5, 0.0))

        resolved = builder.resolve_pose_for_prim(stage, "/World/robot/link_0/pose")

        expected = [
            SceneUtils.value_to_millimeters(value, stage=stage)
            for value in (2.0, 0.5, 0.0)
        ]
        for actual, wanted in zip(resolved.position, expected):
            self.assertAlmostEqual(actual, wanted, places=3)
