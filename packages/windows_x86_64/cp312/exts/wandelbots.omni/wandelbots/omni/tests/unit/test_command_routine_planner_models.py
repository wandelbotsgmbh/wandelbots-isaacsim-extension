"""Unit tests for command routine planner Pydantic models and store."""

from __future__ import annotations

import math

import omni.kit.test

from wandelbots.omni.utils.kinematics import MIN_STEP_SIZE
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    DirectionConstraintConfig,
    PathOptions,
    PlannedTrajectoryConfig,
    PoseConfig,
    CommandRoutinePlannerConfig,
)


class TestCommandRoutinePlannerModels(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        pass

    async def tearDown(self):
        pass

    # -- PoseConfig ------------------------------------------------------------

    async def test_pose_config_defaults(self):
        config = PoseConfig(prim_path="/World/pose_0")
        self.assertEqual(config.prim_path, "/World/pose_0")
        self.assertEqual(config.motion_type, "PathCartesianPTP")
        self.assertIsNone(config.selected_joint_config)
        self.assertEqual(config.joint_configs, [])
        self.assertEqual(config.selected_config_idx, 0)
        self.assertFalse(config.is_ghost_object)
        self.assertIsNone(config.tcp_name)
        self.assertIsNone(config.blending)
        self.assertIsNone(config.limits_override)
        self.assertIsNone(config.collision_setup)
        self.assertIsNone(config.payload_name)
        self.assertEqual(config.path_options, PathOptions())

    async def test_pose_config_path_options_roundtrip(self):
        config = PoseConfig(
            prim_path="/World/arc",
            motion_type="PathCircle",
            collision_setup="cell_a",
            payload_name="gripper",
            path_options=PathOptions(
                via_pose_prim_path="/World/arc_via",
                control_pose_prim_paths=["/World/c1", "/World/c2"],
                control_path_parameters=[0.3, 0.6],
                direction_constraint=DirectionConstraintConfig(tolerance_deg=2.0),
                constrained_orientation_deg=90.0,
                pin_kinematic_branch=True,
            ),
        )
        restored = PoseConfig(**config.model_dump())
        self.assertEqual(config, restored)
        self.assertEqual(
            restored.path_options.direction_constraint.world, [0.0, 0.0, 1.0]
        )

    async def test_pose_config_with_joint_configs(self):
        joints = [[0.0, -1.57, 1.57, 0.0, 1.57, 0.0]]
        config = PoseConfig(
            prim_path="/World/pose_1",
            joint_configs=joints,
            selected_config_idx=0,
            motion_type="PathLine",
        )
        self.assertEqual(config.joint_configs, joints)
        self.assertEqual(config.motion_type, "PathLine")

    async def test_pose_config_serialization_roundtrip(self):
        config = PoseConfig(
            prim_path="/World/test",
            motion_type="PathJointPTP",
            joint_configs=[[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]],
            selected_config_idx=0,
            is_ghost_object=True,
            tcp_name="gripper_tcp",
            blending={"type": "velocity", "value": 50},
            limits_override={"tcp_velocity": 200.0},
        )
        data = config.model_dump()
        restored = PoseConfig(**data)
        self.assertEqual(config, restored)
        self.assertEqual(restored.tcp_name, "gripper_tcp")

    # -- PlannedTrajectoryConfig -----------------------------------------------

    async def test_planned_trajectory_config_defaults(self):
        config = PlannedTrajectoryConfig()
        self.assertEqual(config.joint_positions, [])
        self.assertEqual(config.locations, [])
        self.assertEqual(config.times, [])
        self.assertFalse(config.collision_free)
        self.assertIsNone(config.via_joint_positions)

    async def test_planned_trajectory_config_with_data(self):
        config = PlannedTrajectoryConfig(
            joint_positions=[[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]],
            locations=[0.0, 1.0],
            times=[0.0, 2.5],
            collision_free=True,
        )
        self.assertEqual(len(config.joint_positions), 1)
        self.assertTrue(config.collision_free)

    # -- CommandRoutinePlannerConfig -----------------------------------------------

    async def test_command_routine_planner_config_defaults(self):
        config = CommandRoutinePlannerConfig(name="test_skill")
        self.assertEqual(config.name, "test_skill")
        self.assertIsNone(config.robot_prim_path)
        self.assertIsNone(config.tcp_name)
        self.assertIsNone(config.collision_setup)
        self.assertEqual(config.poses, [])
        self.assertFalse(config.live_update)
        self.assertEqual(config.overlay_color, [0.4, 1.0, 0.4])
        self.assertEqual(config.trajectory_color, [0.808, 0.0, 0.345])
        self.assertIsNone(config.global_limits)
        self.assertIsNone(config.global_blending)
        self.assertIsNone(config.payload_name)
        self.assertIsNone(config.singularity_handling)
        self.assertIsNone(config.cycle_time)
        self.assertEqual(config.cf_max_iterations, 10000)
        self.assertIsNone(config.cf_step_size)
        self.assertFalse(config.collapsed)
        self.assertFalse(config.poses_collapsed)
        self.assertIsNone(config.planned_trajectory)
        self.assertIsNone(config.reference_frame_path)
        self.assertEqual(config.mounting_offset, [0.0, 0.0, 0.0])
        self.assertEqual(config.mounting_rotation, [0.0, 0.0, 0.0])

    async def test_command_routine_planner_config_with_poses(self):
        poses = [
            PoseConfig(prim_path="/World/p0"),
            PoseConfig(prim_path="/World/p1", motion_type="PathLine"),
        ]
        config = CommandRoutinePlannerConfig(
            name="multi_pose",
            robot_prim_path="/World/robot",
            tcp_name="flange",
            poses=poses,
        )
        self.assertEqual(len(config.poses), 2)
        self.assertEqual(config.poses[1].motion_type, "PathLine")

    async def test_command_routine_planner_config_full_roundtrip(self):
        config = CommandRoutinePlannerConfig(
            name="roundtrip_test",
            robot_prim_path="/World/ur10e",
            tcp_name="tcp_flange",
            collision_setup="my_setup",
            poses=[
                PoseConfig(
                    prim_path="/World/p0",
                    joint_configs=[[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]],
                )
            ],
            global_limits={"velocity": 250.0, "acceleration": 1000.0},
            global_blending={
                "blending_name": "BlendingAuto",
                "min_velocity_in_percent": 40,
            },
            payload_name="gripper",
            singularity_handling="PALLETIZING_WRIST",
            cycle_time=8,
            planned_trajectory=PlannedTrajectoryConfig(
                joint_positions=[[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]],
                locations=[0.0, 1.0],
                times=[0.0, 3.0],
                collision_free=True,
            ),
        )
        data = config.model_dump()
        restored = CommandRoutinePlannerConfig(**data)
        self.assertEqual(config, restored)

    async def test_legacy_plan_collision_free_flag_is_dropped(self):
        # A scene means collision-free now; the old switch has no field left.
        config = CommandRoutinePlannerConfig(
            **{
                "name": "cf_skill",
                "collision_setup": "my_setup",
                "plan_collision_free": False,
            }
        )
        self.assertEqual(config.collision_setup, "my_setup")
        self.assertNotIn("plan_collision_free", config.model_dump())

    async def test_pose_config_collision_check_roundtrip(self):
        pose = PoseConfig(prim_path="/World/p1", collision_check=False)
        self.assertTrue(PoseConfig(prim_path="/World/p0").collision_check)
        self.assertFalse(PoseConfig(**pose.model_dump()).collision_check)

    async def test_cf_step_size_defaults_to_leaving_it_to_the_algorithm(self):
        config = CommandRoutinePlannerConfig(name="cf_skill")

        self.assertIsNone(config.cf_step_size)

    async def test_a_skill_saved_with_a_null_cf_step_size_still_loads(self):
        """load_configs drops a skill whose entry fails to validate."""
        entry = {"name": "cf_skill", "cf_step_size": None}

        config = CommandRoutinePlannerConfig(**entry)

        self.assertIsNone(config.cf_step_size)

    async def test_cf_step_size_keeps_a_value_the_settings_field_allows(self):
        config = CommandRoutinePlannerConfig(name="cf_skill", cf_step_size=0.05)

        self.assertAlmostEqual(0.05, config.cf_step_size)

    async def test_cf_step_size_zero_is_floored_when_a_config_is_loaded(self):
        """A zero step would leave the search extending by nothing."""
        config = CommandRoutinePlannerConfig(name="cf_skill", cf_step_size=0.0)

        self.assertAlmostEqual(MIN_STEP_SIZE, config.cf_step_size)

    async def test_cf_step_size_negative_is_floored_when_a_config_is_loaded(self):
        config = CommandRoutinePlannerConfig(name="cf_skill", cf_step_size=-1.0)

        self.assertAlmostEqual(MIN_STEP_SIZE, config.cf_step_size)

    async def test_cf_step_size_infinity_falls_back_to_adaptive(self):
        """No search can step by infinity, so the planner sizes its own steps."""
        config = CommandRoutinePlannerConfig(name="cf_skill", cf_step_size=math.inf)

        self.assertIsNone(config.cf_step_size)

    async def test_cf_step_size_nan_falls_back_to_adaptive(self):
        config = CommandRoutinePlannerConfig(name="cf_skill", cf_step_size=math.nan)

        self.assertIsNone(config.cf_step_size)

    async def test_legacy_limits_become_global_limits(self):
        legacy = {
            "name": "old",
            "tcp_velocity": 300.0,
            "tcp_acceleration": 1500.0,
            "global_limits_override": {
                "tcp_velocity_limit": 250.0,
                "tcp_orientation_velocity_limit": 1.5,
            },
        }

        config = CommandRoutinePlannerConfig(**legacy)

        # The override on every command wins over the plain velocity setting.
        self.assertEqual(
            config.global_limits,
            {"velocity": 250.0, "acceleration": 1500.0, "orientation_velocity": 1.5},
        )

    async def test_legacy_config_without_limits_keeps_the_robot_limits(self):
        config = CommandRoutinePlannerConfig(**{"name": "old", "tcp_velocity": 0.0})

        self.assertIsNone(config.global_limits)

    async def test_legacy_auto_blending_becomes_global_blending(self):
        legacy = {
            "name": "old",
            "auto_blending": True,
            "blending_min_velocity_percent": 30,
        }

        config = CommandRoutinePlannerConfig(**legacy)

        self.assertEqual(
            config.global_blending,
            {"blending_name": "BlendingAuto", "min_velocity_in_percent": 30},
        )

    async def test_legacy_payload_fields_load(self):
        config = CommandRoutinePlannerConfig(
            **{"name": "old", "payload_name": "", "payload_mass": 2.5}
        )

        self.assertIsNone(config.payload_name)
        self.assertNotIn("payload_mass", config.model_dump())

        named = CommandRoutinePlannerConfig(
            **{"name": "old", "payload_name": "gripper"}
        )
        self.assertEqual(named.payload_name, "gripper")

    async def test_current_config_is_not_migrated_twice(self):
        config = CommandRoutinePlannerConfig(name="new", global_limits=None)

        restored = CommandRoutinePlannerConfig(**config.model_dump())

        self.assertIsNone(restored.global_limits)
        self.assertIsNone(restored.global_blending)

    async def test_command_routine_planner_config_ignores_unknown_fields(self):
        data = {"name": "test", "unknown_field": "should_be_ignored"}

        config = CommandRoutinePlannerConfig(**data)

        self.assertEqual(config.name, "test")
        self.assertNotIn("unknown_field", config.model_dump())

    async def test_saved_poses_load_as_motion_commands(self):
        config = CommandRoutinePlannerConfig(
            **{
                "name": "old",
                "poses": [
                    {"prim_path": "/World/p0"},
                    {"prim_path": "/World/p1", "motion_type": "PathLine"},
                ],
            }
        )

        self.assertEqual(
            [command.type for command in config.commands], ["motion_command"] * 2
        )
        self.assertEqual(
            [pose.prim_path for pose in config.poses], ["/World/p0", "/World/p1"]
        )
        self.assertEqual(config.poses[1].motion_type, "PathLine")

    async def test_saved_commands_win_over_saved_poses(self):
        config = CommandRoutinePlannerConfig(
            **{
                "name": "both",
                "commands": [{"type": "motion_command", "prim_path": "/World/new"}],
                "poses": [{"prim_path": "/World/old"}],
            }
        )

        self.assertEqual([pose.prim_path for pose in config.poses], ["/World/new"])

    async def test_poses_leave_out_commands_that_are_no_motion(self):
        config = CommandRoutinePlannerConfig(
            **{
                "name": "mixed",
                "commands": [
                    {"type": "motion_command", "prim_path": "/World/p0"},
                    {"type": "set_io", "io": "digital_out[0]", "value": True},
                    {"type": "motion_command", "prim_path": "/World/p1"},
                ],
            }
        )

        self.assertEqual(len(config.commands), 3)
        self.assertEqual(
            [pose.prim_path for pose in config.poses], ["/World/p0", "/World/p1"]
        )
