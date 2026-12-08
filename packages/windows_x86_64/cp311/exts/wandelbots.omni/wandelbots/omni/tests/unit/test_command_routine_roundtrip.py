"""Acceptance tests for the skill round trip: planner -> command routine -> planner.

Two things are being proved here, and they are the whole point of the format change:

1. **Every field is accounted for.** Every ``CommandRoutinePlannerConfig`` field is
   either listed as carried in a spec-defined field or as local, and a new field fails
   the partition test until someone decides which it is. The round trips below check
   the motion fields; description, cycle time, limits, payload and collision setups
   are only listed, not sent through a round trip here.
2. **``metadata`` is not load-bearing.** The same round trip is run with every metadata map
   emptied and has to produce the same result, so the extension cannot quietly come to
   depend on annotations of its own instead of the format.
"""

from __future__ import annotations

from unittest.mock import patch

import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.core.teaching_datasets import routine_builder as builder
from wandelbots.omni.core.teaching_datasets import routine_import as importer
from wandelbots.omni.core.teaching_datasets.anchoring import (
    FLANGE_TCP,
    anchored_configuration,
    frame_reference,
)
from wandelbots.omni.core.teaching_datasets.routine_models import (
    RRT_CONNECT_TAG,
    CommandRoutine,
    retag_routine,
    unwrap,
)
from wandelbots_api_client.v2.models import DatasetPose, GetDatasetResponse, Pose

from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    DATASET,
    DEFAULT_JOINTS,
    MOTION_GROUP,
    MOTION_GROUP_MODEL,
    FakePlannerConfig,
    taught_poses,
)
from wandelbots.omni.ui.tool.command_routine_planner.command_routine_planner_store import (
    DirectionConstraintConfig,
    PathOptions,
    PoseConfig,
    CommandRoutinePlannerConfig,
)

_SETUP = wb_v2_models.MotionGroupSetup(
    motion_group_model=MOTION_GROUP_MODEL, cycle_time=4
)


def _foreign_dataset(routine, pose_ids: list[str]) -> GetDatasetResponse:
    """A dataset authored by something other than this extension.

    It carries no planner config in its metadata, so importing it has to go through the
    reconstructing path rather than the lossless one.
    """
    return GetDatasetResponse(
        dataset="foreign",
        name="Foreign",
        revision=1,
        created_at="2026-08-04T10:00:00Z",
        updated_at="2026-08-04T10:00:00Z",
        poses=[
            DatasetPose(
                dataset_pose=pose_id,
                dataset="foreign",
                name=pose_id,
                pose=Pose(position=[0.0, 0.0, 0.0], orientation=[0.0, 0.0, 0.0]),
                frame=frame_reference(None),
                tcp=FLANGE_TCP,
                kinematic_configuration=anchored_configuration(None),
            )
            for pose_id in pose_ids
        ],
        frames=[],
        command_routines=[routine],
    )


# Fields whose value reaches NOVA in a spec-defined field. The comment names which one,
# because that is the claim being made.
TRANSFERRED_SKILL_FIELDS = frozenset(
    {
        "name",  # CommandRoutine.name
        "description",  # CommandRoutine.description
        "tcp_name",  # CommandRoutine.tcp
        "robot_prim_path",  # CommandRoutine.motion_group (as the NOVA identifier)
        "commands",  # CommandRoutine.commands + the dataset's poses
        "global_blending",  # default_motion_settings.blending
        "cf_step_size",  # generator.algorithm.step_size
        "cf_max_iterations",  # generator.algorithm.max_iterations
        # motion_group_setup.collision_setups; a selected scene also turns the
        # commands into generated-path commands
        "collision_setup",
        "global_limits",  # motion_group_setup.global_limits
        "torque_limits",  # motion_group_setup.global_limits.joints[].torque
        "cycle_time",  # motion_group_setup.cycle_time
        "payload_name",  # motion_group_setup.payload, loaded from the store
        # motion_group_setup.collision_setups and .payload when the routine's own copy
        # is selected instead of a stored entry
        "routine_collision_setup",
        "routine_payload",
        # motion_group_setup.collision_setups of each part split off for a segment
        # with its own scene
        "segment_collision_setups",
        "routine_metadata",  # CommandRoutine.metadata of the first part
    }
)

# Fields that describe how a skill is shown or where the planner is in its workflow, not
# how the robot moves. They stay in the local planner store, and that is not a gap.
LOCAL_ONLY_SKILL_FIELDS = frozenset(
    {
        "overlay_color",  # display
        "trajectory_color",  # display
        "velocity_coloring",  # display
        "live_update",  # editor state
        "collapsed",  # editor state
        "poses_collapsed",  # editor state
        "planned_trajectory",  # planning result cache; the import replans anyway
        "reference_frame_path",  # visualisation only, does not affect the motion
        "mounting_offset",  # visualisation only, does not affect the motion
        "mounting_rotation",  # visualisation only, does not affect the motion
        "former_names",  # export bookkeeping: the names it was published under
        "singularity_handling",  # a plan request option; a routine has no field for it
        # NovaFlow writes a resolved routine, so it is never published.
        "resolved_from",
    }
)

TRANSFERRED_POSE_FIELDS = frozenset(
    {
        "type",  # the command variant the API tags
        "motion_type",  # path_type.path_definition_name
        "tcp_name",  # decides the routine a pose belongs to
        "blending",  # command.motion_settings.blending
        "limits_override",  # command.motion_settings.limits_override
        "selected_joint_config",  # joint-position target, or the pose's configuration
        # path_type: a via pose and control poses go in as inline world poses and come
        # back as a warning to pick them again; a direction constraint round-trips.
        "path_options",
        "collision_setup",  # a scene on the segment makes it a generated-path command
        "collision_check",  # opting out keeps the segment an explicit path
        "metadata",  # command.metadata
        "routine_target",  # command.target, instead of a dataset pose
    }
)

LOCAL_ONLY_POSE_FIELDS = frozenset(
    {
        "prim_path",  # scene state; the import binds poses to the stage it opens
        "joint_configs",  # inverse-kinematics solution cache, recomputable
        "selected_config_idx",  # index into that cache
        "kinematic_configurations",  # NOVA branch per cached solution, recomputable
        # Follows from selected_joint_config; the dataset pose carries it itself.
        "selected_kinematic_configuration",
        "is_ghost_object",  # follows from whether the pose carries a posture
        # A routine has one payload; a segment's own one is reported on publish and
        # rides only in the metadata config.
        "payload_name",
    }
)


async def _round_trip(config, *, clear_metadata: bool = False, setup=_SETUP):
    """Build routines for *config*, wrap them in a dataset, and import them back."""
    bindings = {
        pose.prim_path: builder.PoseBinding(pose_id=f"p-{index}")
        for index, pose in enumerate(config.poses)
    }

    async def _setups(_config, _stage, tcp_names):
        return {tcp: setup for tcp in tcp_names}

    with (
        patch.object(builder, "fetch_motion_group_setups", _setups),
        patch.object(builder, "motion_group_id", lambda _c, _s: MOTION_GROUP),
    ):
        built = await builder.build_command_routines(
            config, stage=object(), bindings=bindings
        )

    poses = [
        DatasetPose(
            dataset_pose=bindings[pose.prim_path].pose_id,
            dataset=DATASET,
            name=pose.prim_path.rsplit("/", 1)[-1],
            pose=Pose(position=[500.0, 200.0, 300.0], orientation=[0.0, 1.57, 0.0]),
            frame=frame_reference(None),
            tcp=FLANGE_TCP,
            kinematic_configuration=anchored_configuration(None),
        )
        for pose in config.poses
    ]
    dataset = GetDatasetResponse(
        dataset=DATASET,
        name="Welding cell",
        revision=1,
        created_at="2026-08-04T10:00:00Z",
        updated_at="2026-08-04T10:00:00Z",
        poses=poses,
        frames=[],
        command_routines=built.routines,
    )

    if clear_metadata:
        for routine in dataset.command_routines:
            routine.metadata = {}
        for pose in dataset.poses:
            pose.metadata = {}

    return built, dataset, importer.import_dataset_routines(dataset)


def _comparable(skill: importer.ImportedSkill) -> dict:
    """The parts of an imported skill that a round trip has to preserve."""
    return {
        "name": skill.name,
        "tcp_name": skill.tcp_name,
        "motion_group": skill.motion_group,
        "global_blending": skill.global_blending,
        "global_limits_override": skill.global_limits_override,
        "plan_collision_free": skill.plan_collision_free,
        "cf_step_size": skill.cf_step_size,
        "cf_max_iterations": skill.cf_max_iterations,
        "poses": [
            (p.pose_id, p.motion_type, p.blending, p.limits_override)
            for p in skill.poses
        ],
    }


class TestFieldPartition(omni.kit.test.AsyncTestCase):
    """Every config field is accounted for, so a new one forces a decision."""

    async def test_every_skill_field_is_transferred_or_deliberately_local(self):
        self.assertEqual(
            set(CommandRoutinePlannerConfig.model_fields),
            TRANSFERRED_SKILL_FIELDS | LOCAL_ONLY_SKILL_FIELDS,
        )

    async def test_every_pose_field_is_transferred_or_deliberately_local(self):
        self.assertEqual(
            set(PoseConfig.model_fields),
            TRANSFERRED_POSE_FIELDS | LOCAL_ONLY_POSE_FIELDS,
        )


class TestSkillRoundTrip(omni.kit.test.AsyncTestCase):
    async def test_fully_populated_skill(self):
        config = FakePlannerConfig(
            name="Weld seam",
            tcp_name="tcp_torch",
            poses=taught_poses(
                "p0",
                ("p1", {"motion_type": "PathCartesianPTP"}),
                (
                    "p2",
                    {
                        "motion_type": "PathLine",
                        "blending": {"position_zone_radius": 5.0},
                    },
                ),
                ("p3", {"limits_override": {"tcp_velocity_limit": 100.0}}),
            ),
            global_blending={
                "blending_name": "BlendingAuto",
                "min_velocity_in_percent": 40,
            },
            global_limits_override={"tcp_velocity_limit": 250.0},
        )
        _, _, skills = await _round_trip(config)

        self.assertEqual(len(skills), 1)
        skill = skills[0]
        self.assertEqual(skill.name, "Weld seam")
        self.assertEqual(skill.tcp_name, "tcp_torch")
        self.assertEqual(skill.motion_group, MOTION_GROUP)
        self.assertEqual(
            skill.global_blending,
            {"blending_name": "BlendingAuto", "min_velocity_in_percent": 40},
        )
        self.assertEqual(skill.global_limits_override, {"tcp_velocity_limit": 250.0})
        self.assertEqual(
            [p.motion_type for p in skill.poses[1:]],
            ["PathCartesianPTP", "PathLine", "PathCartesianPTP"],
        )
        self.assertEqual(skill.warnings, [])

    async def test_direction_constraint_round_trips(self):
        options = PathOptions(
            direction_constraint=DirectionConstraintConfig(
                world=[1.0, 0.0, 0.0], tcp=[0.0, 0.0, 1.0], tolerance_deg=2.5
            )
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
        _, _, skills = await _round_trip(config)

        pose = skills[0].poses[1]
        self.assertEqual(pose.motion_type, "PathDirectionConstrainedCartesianPTP")
        self.assertEqual(
            pose.path_options,
            {
                "direction_constraint": {
                    "world": [1.0, 0.0, 0.0],
                    "tcp": [0.0, 0.0, 1.0],
                    "tolerance_deg": 2.5,
                }
            },
        )

    async def test_the_routine_scene_comes_back_as_the_collision_setup(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1"), collision_setup="cell"
        )
        setup = wb_v2_models.MotionGroupSetup(
            motion_group_model=MOTION_GROUP_MODEL,
            cycle_time=4,
            collision_setups={"cell": wb_v2_models.CollisionSetup()},
        )
        _, _, skills = await _round_trip(config, setup=setup)
        self.assertEqual(skills[0].collision_setup, "cell")

    async def test_start_pose_is_identified(self):
        config = FakePlannerConfig(poses=taught_poses("p0", "p1", "p2"))
        _, _, skills = await _round_trip(config)

        self.assertEqual(skills[0].poses[0].pose_id, "p-0")
        self.assertEqual(skills[0].poses[0].selected_joint_config, DEFAULT_JOINTS)

    async def test_pose_overrides_survive(self):
        config = FakePlannerConfig(
            poses=taught_poses(
                "p0",
                (
                    "p1",
                    {
                        "blending": {"position_zone_radius": 5.0},
                        "limits_override": {"tcp_velocity_limit": 100.0},
                    },
                ),
            )
        )
        _, _, skills = await _round_trip(config)
        pose = skills[0].poses[1]

        # The stored dict predates the discriminator, which comes back filled in.
        self.assertEqual(
            pose.blending,
            {"blending_name": "BlendingPosition", "position_zone_radius": 5.0},
        )
        self.assertEqual(pose.limits_override, {"tcp_velocity_limit": 100.0})

    async def test_collision_free_skill(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1", "p2"),
            plan_collision_free=True,
            cf_max_iterations=777,
            cf_step_size=0.05,
        )
        _, _, skills = await _round_trip(config)
        skill = skills[0]

        self.assertTrue(skill.plan_collision_free)
        self.assertEqual(skill.cf_max_iterations, 777)
        self.assertEqual(skill.cf_step_size, 0.05)

    async def test_fixed_step_size_survives_a_republish(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1"),
            plan_collision_free=True,
            cf_step_size=0.05,
        )
        built, _, _ = await _round_trip(config)
        # Parsed from its JSON the way a dataset read hands it back, which drops the
        # tags and flattens the oneOf step size.
        read_back = CommandRoutine.from_json(built.routines[0].to_json())

        retag_routine(read_back)

        algorithm = unwrap(unwrap(read_back.commands[0]).generator.algorithm)
        self.assertEqual(algorithm.to_dict()["type"], RRT_CONNECT_TAG)
        self.assertAlmostEqual(algorithm.to_dict()["step_size"], 0.05)

    async def test_joint_space_pose(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", ("p1", {"motion_type": "PathJointPTP"}))
        )
        _, _, skills = await _round_trip(config)
        pose = skills[0].poses[1]

        self.assertEqual(pose.motion_type, "PathJointPTP")
        self.assertEqual(pose.selected_joint_config, DEFAULT_JOINTS)

    async def test_legacy_auto_blending_comes_back_canonical(self):
        """The pre-`global_blending` pair is normalized, so the ambiguity disappears."""
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1"),
            auto_blending=True,
            blending_min_velocity_percent=70,
        )
        _, _, skills = await _round_trip(config)
        self.assertEqual(
            skills[0].global_blending,
            {"blending_name": "BlendingAuto", "min_velocity_in_percent": 70},
        )

    async def test_multi_tcp_skill_returns_as_several_skills(self):
        """The documented consequence of the format having no program grouping."""
        config = FakePlannerConfig(
            poses=taught_poses(
                "p0", ("p1", {"tcp_name": "a"}), ("p2", {"tcp_name": "b"})
            )
        )
        _, _, skills = await _round_trip(config)

        self.assertEqual(len(skills), 2)
        self.assertEqual([s.name for s in skills], ["Weld seam #1", "Weld seam #2"])
        self.assertEqual([s.tcp_name for s in skills], ["a", "b"])

    async def test_a_large_skill_round_trips(self):
        config = FakePlannerConfig(poses=taught_poses(*[f"p{i}" for i in range(60)]))
        _, _, skills = await _round_trip(config)
        self.assertEqual(len(skills[0].poses), 60)


class TestMetadataIndependence(omni.kit.test.AsyncTestCase):
    """The round trip must not depend on annotations of our own."""

    def _config(self):
        return FakePlannerConfig(
            poses=taught_poses(
                "p0",
                ("p1", {"motion_type": "PathLine"}),
                ("p2", {"blending": {"position_zone_radius": 5.0}}),
                ("p3", {"motion_type": "PathJointPTP"}),
            ),
            global_blending={
                "blending_name": "BlendingAuto",
                "min_velocity_in_percent": 40,
            },
            global_limits_override={"tcp_velocity_limit": 250.0},
        )

    async def test_builder_writes_no_metadata(self):
        built, dataset, _ = await _round_trip(self._config())
        for routine in built.routines:
            self.assertIsNone(routine.metadata)

    async def test_result_is_identical_with_metadata_cleared(self):
        _, _, with_metadata = await _round_trip(self._config())
        _, _, without_metadata = await _round_trip(self._config(), clear_metadata=True)

        self.assertEqual(
            [_comparable(s) for s in with_metadata],
            [_comparable(s) for s in without_metadata],
        )

    async def test_collision_free_result_is_identical_with_metadata_cleared(self):
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1", "p2"), plan_collision_free=True
        )
        _, _, with_metadata = await _round_trip(config)
        config = FakePlannerConfig(
            poses=taught_poses("p0", "p1", "p2"), plan_collision_free=True
        )
        _, _, without_metadata = await _round_trip(config, clear_metadata=True)

        self.assertEqual(
            [_comparable(s) for s in with_metadata],
            [_comparable(s) for s in without_metadata],
        )


class TestForeignDatasets(omni.kit.test.AsyncTestCase):
    """A dataset written by another tool has no `isaacsim/*` anything."""

    async def test_routine_without_a_name_falls_back_to_its_identifier(self):
        from wandelbots_api_client.v2.models import CommandRoutine

        routine = CommandRoutine.from_dict(
            {
                "command_routine": "routine-from-elsewhere",
                "motion_group_setup": {"motion_group_model": "m", "cycle_time": 4},
                "start_joint_position": [0.0] * 6,
                "commands": [
                    {
                        "type": "motion_command",
                        "target": {"type": "local_pose", "dataset_pose": "p1"},
                        "path_type": {"path_definition_name": "PathLine"},
                    }
                ],
            }
        )
        dataset = _foreign_dataset(routine, ["p0", "p1"])
        skill = importer.import_routine(routine, dataset)

        self.assertEqual(skill.name, "routine-from-elsewhere")
        self.assertEqual(skill.poses[0].pose_id, "p0")
        self.assertEqual(skill.poses[1].pose_id, "p1")

    async def test_overlay_commands_come_back_as_planner_commands(self):
        from wandelbots_api_client.v2.models import CommandRoutine

        routine = CommandRoutine.from_dict(
            {
                "command_routine": "r",
                "motion_group_setup": {"motion_group_model": "m", "cycle_time": 4},
                "start_joint_position": [0.0] * 6,
                "commands": [
                    {
                        "type": "motion_command",
                        "target": {"type": "local_pose", "dataset_pose": "p1"},
                        "path_type": {"path_definition_name": "PathLine"},
                    },
                    {"type": "wait_for_time", "duration_ms": 500},
                ],
            }
        )
        dataset = _foreign_dataset(routine, ["p0", "p1"])
        skill = importer.import_routine(routine, dataset)

        self.assertEqual([o.type for o in skill.overlays], ["wait_for_time"])
        self.assertEqual(skill.overlays[0].fields["duration_ms"], 500)
        # It sits after the routine's single motion, which is where it goes back.
        self.assertEqual(skill.overlays[0].after_motion, 1)
        self.assertFalse(any("wait_for_time" in w for w in skill.warnings))
        self.assertEqual(len(skill.poses), 2)

    async def test_dangling_pose_reference_is_reported(self):
        from wandelbots_api_client.v2.models import CommandRoutine

        routine = CommandRoutine.from_dict(
            {
                "command_routine": "r",
                "motion_group_setup": {"motion_group_model": "m", "cycle_time": 4},
                "start_joint_position": [0.0] * 6,
                "commands": [
                    {
                        "type": "motion_command",
                        "target": {"type": "local_pose", "dataset_pose": "missing"},
                        "path_type": {"path_definition_name": "PathLine"},
                    }
                ],
            }
        )
        dataset = _foreign_dataset(routine, ["p0"])
        skill = importer.import_routine(routine, dataset)
        self.assertTrue(any("missing" in w for w in skill.warnings))


class TestPoseConfigReconstruction(omni.kit.test.AsyncTestCase):
    async def test_config_fields_build_a_real_pose_config(self):
        """What the importer returns has to be usable to construct the planner models."""
        config = FakePlannerConfig(
            poses=taught_poses("p0", ("p1", {"motion_type": "PathLine"}))
        )
        _, _, skills = await _round_trip(config)

        pose = PoseConfig(
            prim_path="/World/poses/p1", **skills[0].poses[1].config_fields()
        )
        self.assertEqual(pose.motion_type, "PathLine")

        skill = CommandRoutinePlannerConfig(**skills[0].config_fields())
        self.assertEqual(skill.name, "Weld seam")

    async def test_reconstructed_pose_config_omits_scene_state(self):
        fields = importer.ImportedPose(pose_id="p", name="n").config_fields()
        self.assertNotIn("prim_path", fields)
