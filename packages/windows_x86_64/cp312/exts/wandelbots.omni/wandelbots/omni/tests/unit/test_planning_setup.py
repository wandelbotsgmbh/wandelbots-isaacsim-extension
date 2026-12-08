"""Unit tests for the planning setup helpers."""

from __future__ import annotations

from unittest.mock import AsyncMock, MagicMock, patch

import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.tests.unit.test_fixtures import (
    SAMPLE_CELL,
    SAMPLE_CONTROLLER,
    SAMPLE_MOTION_GROUP,
    SAMPLE_TCP_NAME,
    make_mock_description,
)
from wandelbots_api_client.v2.exceptions import NotFoundException

from wandelbots.omni.manipulators import host_key
from wandelbots.omni.core.planning_setup import (
    CollisionSetupNotFoundError,
    MotionGroupContext,
    UnknownTcpError,
    build_global_limits,
    build_motion_group_setup,
    extract_joint_position_limits,
    fetch_motion_group_context,
    find_tcp_offset,
    pose_arrival_times,
    segment_boundary_times,
    segment_cycle_times,
)


class TestHostKey(omni.kit.test.AsyncTestCase):
    """Instance identity is hostname plus port: this repo runs same-host,
    different-port NOVA endpoints in parallel."""

    async def test_url_with_explicit_port(self):
        self.assertEqual(host_key("http://127.0.0.1:8011/api/v2"), ("127.0.0.1", 8011))

    async def test_same_host_different_port_are_distinct(self):
        self.assertNotEqual(
            host_key("http://127.0.0.1:8011/api/v2"),
            host_key("http://127.0.0.1:8012/api/v2"),
        )

    async def test_url_scheme_default_ports(self):
        self.assertEqual(host_key("http://nova.local/api/v2"), ("nova.local", 80))
        self.assertEqual(host_key("https://nova.local/api/v2"), ("nova.local", 443))

    async def test_bare_host_uses_secure_flag_for_default_port(self):
        self.assertEqual(host_key("172.31.11.31", secure=False), ("172.31.11.31", 80))
        self.assertEqual(host_key("172.31.11.31", secure=True), ("172.31.11.31", 443))
        self.assertEqual(host_key("172.31.11.31"), ("172.31.11.31", 80))

    async def test_bare_host_with_port_keeps_port(self):
        self.assertEqual(
            host_key("172.31.11.31:8012", secure=True), ("172.31.11.31", 8012)
        )

    async def test_client_url_matches_prim_bare_host(self):
        # api_client.configuration.host (URL) vs. the prim's stored bare host.
        self.assertEqual(
            host_key("http://172.31.11.31/api/v2"),
            host_key("172.31.11.31", secure=False),
        )

    async def test_unparsable_values_return_none(self):
        self.assertIsNone(host_key(None))
        self.assertIsNone(host_key(""))
        self.assertIsNone(host_key(123))
        self.assertIsNone(host_key("172.31.11.31:not-a-port"))


class TestExtractJointPositionLimits(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        pass

    async def tearDown(self):
        pass

    async def test_extracts_limits_from_valid_description(self):
        desc = make_mock_description(num_joints=6)
        limits = extract_joint_position_limits(desc)

        self.assertIsNotNone(limits)
        self.assertEqual(len(limits), 6)
        self.assertAlmostEqual(limits[0].lower_limit, -6.28)
        self.assertAlmostEqual(limits[0].upper_limit, 6.28)

    async def test_returns_none_when_no_operation_limits(self):
        desc = MagicMock()
        desc.operation_limits = None
        limits = extract_joint_position_limits(desc)
        self.assertIsNone(limits)

    async def test_returns_none_when_no_auto_limits(self):
        desc = MagicMock()
        desc.operation_limits = MagicMock()
        desc.operation_limits.auto_limits = None
        limits = extract_joint_position_limits(desc)
        self.assertIsNone(limits)

    async def test_returns_none_when_no_joints(self):
        desc = MagicMock()
        desc.operation_limits = MagicMock()
        desc.operation_limits.auto_limits = MagicMock()
        desc.operation_limits.auto_limits.joints = None
        limits = extract_joint_position_limits(desc)
        self.assertIsNone(limits)

    async def test_a_joint_without_position_limit_keeps_its_place(self):
        desc = make_mock_description(num_joints=3)
        desc.operation_limits.auto_limits.joints[1].position = None

        limits = extract_joint_position_limits(desc)

        self.assertEqual(len(limits), 3)
        self.assertIsNone(limits[1].lower_limit)
        self.assertIsNone(limits[1].upper_limit)
        self.assertAlmostEqual(limits[2].lower_limit, -6.28)


class TestFindTcpOffset(omni.kit.test.AsyncTestCase):
    async def test_a_known_tcp_gives_its_pose(self):
        tcp_pose = MagicMock()
        desc = make_mock_description(tcp_name=SAMPLE_TCP_NAME, tcp_pose=tcp_pose)

        self.assertIs(find_tcp_offset(desc, SAMPLE_TCP_NAME), tcp_pose)

    async def test_no_name_and_the_flange_mean_the_flange(self):
        desc = make_mock_description()

        self.assertIsNone(find_tcp_offset(desc, None))
        self.assertIsNone(find_tcp_offset(desc, ""))
        self.assertIsNone(find_tcp_offset(desc, "Flange"))

    async def test_an_unknown_tcp_raises_instead_of_using_the_flange(self):
        desc = make_mock_description(tcp_name=SAMPLE_TCP_NAME, tcp_pose=MagicMock())

        with self.assertRaises(UnknownTcpError) as raised:
            find_tcp_offset(desc, "renamed_gripper")

        self.assertIn("'renamed_gripper'", str(raised.exception))
        self.assertIn(SAMPLE_TCP_NAME, str(raised.exception))


class TestBuildGlobalLimits(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        pass

    async def tearDown(self):
        pass

    async def test_returns_base_limits_when_no_overrides(self):
        desc = make_mock_description()
        result = build_global_limits(desc, None)
        # No override returns auto_limits unchanged.
        self.assertEqual(result, desc.operation_limits.auto_limits)

    async def test_returns_base_limits_when_zero_overrides(self):
        desc = make_mock_description()
        result = build_global_limits(desc, {"velocity": 0.0, "acceleration": 0.0})
        self.assertEqual(result, desc.operation_limits.auto_limits)

    async def test_overrides_velocity(self):
        desc = make_mock_description()
        result = build_global_limits(desc, {"velocity": 200.0})

        self.assertIsNotNone(result)
        self.assertEqual(result.tcp.velocity, 200.0)
        # Acceleration should come from base
        self.assertEqual(result.tcp.acceleration, 4000.0)

    async def test_overrides_acceleration(self):
        desc = make_mock_description()
        result = build_global_limits(desc, {"acceleration": 1500.0})

        self.assertIsNotNone(result)
        self.assertEqual(result.tcp.acceleration, 1500.0)
        # Velocity should come from base
        self.assertEqual(result.tcp.velocity, 1000.0)

    async def test_overrides_both(self):
        desc = make_mock_description()
        result = build_global_limits(desc, {"velocity": 300.0, "acceleration": 1200.0})

        self.assertIsNotNone(result)
        self.assertEqual(result.tcp.velocity, 300.0)
        self.assertEqual(result.tcp.acceleration, 1200.0)

    async def test_overrides_orientation_limits(self):
        desc = make_mock_description()
        result = build_global_limits(
            desc, {"orientation_velocity": 3.0, "orientation_acceleration": 10.0}
        )

        self.assertEqual(result.tcp.orientation_velocity, 3.0)
        self.assertEqual(result.tcp.orientation_acceleration, 10.0)
        self.assertEqual(result.tcp.velocity, 1000.0)
        self.assertEqual(result.joints, desc.operation_limits.auto_limits.joints)

    async def test_a_tcp_override_keeps_the_robot_s_jerk_limits(self):
        desc = make_mock_description()
        base_tcp = desc.operation_limits.auto_limits.tcp
        base_tcp.jerk = 20000.0
        base_tcp.orientation_jerk = 100.0

        result = build_global_limits(desc, {"velocity": 200.0})

        self.assertAlmostEqual(result.tcp.jerk, 20000.0)
        self.assertAlmostEqual(result.tcp.orientation_jerk, 100.0)
        self.assertAlmostEqual(base_tcp.velocity, 1000.0)

    async def test_an_override_keeps_the_limits_it_does_not_name(self):
        desc = make_mock_description()
        auto_limits = desc.operation_limits.auto_limits
        auto_limits.elbow = wb_v2_models.CartesianLimits(velocity=800.0)
        auto_limits.coupled_shoulder_elbow_joint = wb_v2_models.JointLimits()

        result = build_global_limits(desc, {"velocity": 200.0}, [None, 120.0])

        self.assertIs(result.elbow, auto_limits.elbow)
        self.assertIs(
            result.coupled_shoulder_elbow_joint,
            auto_limits.coupled_shoulder_elbow_joint,
        )

    async def test_handles_no_base_limits(self):
        desc = make_mock_description()
        desc.operation_limits.auto_limits = None
        result = build_global_limits(desc, {"velocity": 500.0})

        self.assertIsNotNone(result)
        self.assertEqual(result.tcp.velocity, 500.0)

    async def test_a_torque_limit_overrides_the_robot_s_for_its_joint(self):
        desc = make_mock_description(num_joints=3)

        result = build_global_limits(desc, None, [None, 120.0])

        self.assertEqual(120.0, result.joints[1].torque)
        self.assertIs(desc.operation_limits.auto_limits.joints[0], result.joints[0])

    async def test_the_motion_group_setup_carries_the_torque_limits(self):
        desc = make_mock_description(num_joints=3)

        setup = build_motion_group_setup(desc, None, torque_limits=[None, 120.0])

        self.assertEqual(120.0, setup.global_limits.joints[1].torque)

    async def test_no_torque_override_keeps_the_robot_limits(self):
        desc = make_mock_description(num_joints=3)

        result = build_global_limits(desc, None, [None, 0.0])

        self.assertIs(desc.operation_limits.auto_limits, result)


class TestBuildMotionGroupSetup(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        pass

    async def tearDown(self):
        pass

    async def test_basic_setup_without_overrides(self):
        import wandelbots_api_client.v2.models as wb_v2_models

        desc = make_mock_description(model_name="UR10e")
        tcp_offset = wb_v2_models.Pose(
            position=[0.0, 0.0, 100.0], orientation=[0.0, 0.0, 0.0]
        )

        result = build_motion_group_setup(desc, tcp_offset)

        self.assertEqual(result.motion_group_model, "UR10e")
        self.assertEqual(result.cycle_time, 4)
        # Without an explicit mounting the setup carries none, and
        # description.mounting is never used.
        self.assertIsNone(result.mounting)
        self.assertEqual(result.tcp_offset, tcp_offset)
        self.assertIsNone(result.payload)

    async def test_setup_with_mounting_passthrough(self):
        # The stage-derived base pose is passed through verbatim.
        desc = make_mock_description()
        mounting = wb_v2_models.Pose(
            position=[3499.6, 0.0, 3752.5], orientation=[2.221, 2.221, 0.0]
        )
        result = build_motion_group_setup(desc, None, mounting=mounting)
        self.assertEqual(result.mounting, mounting)

    async def test_setup_with_payload(self):
        desc = make_mock_description()
        payload = wb_v2_models.Payload(name="gripper", payload=2.5)
        result = build_motion_group_setup(desc, None, payload=payload)

        self.assertEqual(result.payload, payload)

    async def test_setup_with_collision_setups(self):
        desc = make_mock_description()
        collision_setups = {"scene": wb_v2_models.CollisionSetup()}
        result = build_motion_group_setup(desc, None, collision_setups=collision_setups)

        self.assertEqual(result.collision_setups, collision_setups)
        self.assertIsNone(build_motion_group_setup(desc, None).collision_setups)

    async def test_setup_with_cycle_time_override(self):
        desc = make_mock_description()
        result = build_motion_group_setup(desc, None, cycle_time=8)
        self.assertEqual(result.cycle_time, 8)

    async def test_a_fractional_cycle_time_is_rounded_to_whole_milliseconds(self):
        desc = make_mock_description()

        self.assertEqual(
            build_motion_group_setup(desc, None, cycle_time=8.7).cycle_time, 9
        )

    async def test_a_cycle_time_below_one_millisecond_is_rejected(self):
        desc = make_mock_description()

        with self.assertRaises(ValueError):
            build_motion_group_setup(desc, None, cycle_time=0.4)

    async def test_a_missing_cycle_time_raises_with_the_model_name(self):
        desc = make_mock_description(model_name="UR10e")
        desc.cycle_time = None

        with self.assertRaises(ValueError) as raised:
            build_motion_group_setup(desc, None)

        self.assertIn("UR10e", str(raised.exception))

    async def test_setup_uses_description_cycle_time_when_none(self):
        desc = make_mock_description()
        result = build_motion_group_setup(desc, None, cycle_time=None)
        self.assertEqual(result.cycle_time, 4)

    async def test_setup_with_velocity_limits(self):
        desc = make_mock_description()
        result = build_motion_group_setup(
            desc, None, tcp_limits={"velocity": 250.0, "acceleration": 1000.0}
        )
        self.assertIsNotNone(result.global_limits)
        self.assertEqual(result.global_limits.tcp.velocity, 250.0)
        self.assertEqual(result.global_limits.tcp.acceleration, 1000.0)


class TestSegmentCycleTimes(omni.kit.test.AsyncTestCase):
    """The time of the motion into a pose is read off the samples between the
    arrivals at the previous pose and at this one."""

    def _assert_times(self, actual, expected):
        self.assertEqual(len(actual), len(expected))
        for actual_time, expected_time in zip(actual, expected):
            if expected_time is None:
                self.assertIsNone(actual_time)
            else:
                self.assertAlmostEqual(actual_time, expected_time)

    def _trajectory(self, times, locations):
        return wb_v2_models.JointTrajectory(
            joint_positions=[[0.0]] * len(times), times=times, locations=locations
        )

    async def test_start_pose_has_none_and_targets_get_their_motion_time(self):
        trajectory = self._trajectory(
            times=[0.0, 0.4, 0.8, 1.1, 1.4, 2.0],
            locations=[0.0, 0.5, 1.0, 1.5, 1.9, 2.0],
        )
        self._assert_times(segment_cycle_times(trajectory, 3), [None, 0.8, 1.2])

    async def test_last_pose_is_reached_by_the_final_sample(self):
        # NOVA does not always place a sample exactly on the last location.
        trajectory = self._trajectory(
            times=[0.0, 0.5, 1.0, 1.5], locations=[0.0, 0.6, 1.2, 1.99]
        )
        self._assert_times(segment_cycle_times(trajectory, 3), [None, 1.0, 0.5])

    async def test_poses_the_trajectory_never_reaches_have_none(self):
        trajectory = self._trajectory(times=[0.0, 0.5], locations=[0.0, 0.5])
        self.assertEqual(segment_cycle_times(trajectory, 4), [None] * 4)
        self.assertEqual(segment_cycle_times(trajectory, 0), [])

    async def test_boundaries_are_the_arrivals_between_start_and_end(self):
        trajectory = self._trajectory(
            times=[0.0, 0.4, 0.8, 1.1, 1.4, 2.0],
            locations=[0.0, 0.5, 1.0, 1.5, 1.9, 2.0],
        )
        self._assert_times(pose_arrival_times(trajectory, 3), [0.0, 0.8, 2.0])
        self._assert_times(segment_boundary_times(trajectory, 3), [0.8])
        self.assertEqual(segment_boundary_times(trajectory, 2), [])

    async def test_a_trajectory_without_samples_reaches_no_pose(self):
        trajectory = self._trajectory(times=[], locations=[])

        self.assertEqual(pose_arrival_times(trajectory, 2), [None, None])

    async def test_a_single_pose_is_reached_at_its_first_sample(self):
        trajectory = self._trajectory(times=[0.0, 0.5], locations=[0.0, 0.0])

        self._assert_times(pose_arrival_times(trajectory, 1), [0.0])
        self.assertEqual(segment_cycle_times(trajectory, 1), [None])

    async def test_a_boundary_pose_never_reached_is_left_out(self):
        trajectory = self._trajectory(times=[0.0, 1.0, 2.0], locations=[0.0, 0.5, 2.0])

        self.assertEqual(segment_boundary_times(trajectory, 3), [])


class TestFetchMotionGroupContext(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        pass

    async def tearDown(self):
        pass

    @patch(
        "wandelbots.omni.core.planning_setup.find_current_mounting",
        return_value=None,
    )
    @patch("wandelbots.omni.core.planning_setup.wb_v2.MotionGroupApi")
    async def test_fetches_basic_context(self, mock_mg_api_cls, mock_find_mounting):
        mock_api = AsyncMock()
        mock_mg_api_cls.return_value = mock_api
        desc = make_mock_description(model_name="UR10e")
        mock_api.get_motion_group_description.return_value = desc

        api_client = MagicMock()
        ctx = await fetch_motion_group_context(
            api_client, SAMPLE_CELL, SAMPLE_CONTROLLER, SAMPLE_MOTION_GROUP
        )

        self.assertIsInstance(ctx, MotionGroupContext)
        self.assertEqual(ctx.model_name, "UR10e")
        self.assertIsNone(ctx.tcp_offset)
        self.assertIsNone(ctx.collision_setups)
        self.assertIsNone(ctx.joint_position_limits)

    @patch("wandelbots.omni.core.planning_setup.find_current_mounting")
    @patch("wandelbots.omni.core.planning_setup.wb_v2.MotionGroupModelsApi")
    @patch("wandelbots.omni.core.planning_setup.wb_v2.StoreCollisionSetupsApi")
    @patch("wandelbots.omni.core.planning_setup.wb_v2.MotionGroupApi")
    async def test_fetches_context_with_tcp_and_collision(
        self,
        mock_mg_api_cls,
        mock_collision_api_cls,
        mock_models_api_cls,
        mock_find_mounting,
    ):
        mock_api = AsyncMock()
        mock_mg_api_cls.return_value = mock_api
        tcp_pose = MagicMock()
        desc = make_mock_description(tcp_name=SAMPLE_TCP_NAME, tcp_pose=tcp_pose)
        mock_api.get_motion_group_description.return_value = desc

        mock_collision_api = AsyncMock()
        mock_collision_api_cls.return_value = mock_collision_api
        collision_setup = MagicMock()
        # Stored statics must pass through untouched; the stored link chain
        # holds extras only and gets merged onto the fresh canonical model.
        statics = {"pallet": MagicMock()}
        collision_setup.colliders = statics
        collision_setup.link_chain = [{}, {"dresspack": "extra-collider"}]
        mock_collision_api.get_stored_collision_setup.return_value = collision_setup

        mock_models_api = AsyncMock()
        mock_models_api.get_motion_group_collision_model.return_value = [
            {"visuals": "model-link-0"},
            {"visuals": "model-link-1"},
        ]
        mock_models_api_cls.return_value = mock_models_api

        mounting = MagicMock()
        mock_find_mounting.return_value = mounting

        api_client = MagicMock()
        ctx = await fetch_motion_group_context(
            api_client,
            SAMPLE_CELL,
            SAMPLE_CONTROLLER,
            SAMPLE_MOTION_GROUP,
            tcp_name=SAMPLE_TCP_NAME,
            collision_setup_name="my_setup",
        )

        self.assertEqual(ctx.tcp_offset, tcp_pose)
        self.assertIsNotNone(ctx.collision_setups)
        self.assertIn("my_setup", ctx.collision_setups)
        # Statics untouched (world frame pass-through)
        self.assertIs(collision_setup.colliders, statics)
        # Robot geometry = fresh canonical model with extras merged per link
        self.assertEqual(
            collision_setup.link_chain,
            [
                {"visuals": "model-link-0"},
                {"visuals": "model-link-1", "dresspack": "extra-collider"},
            ],
        )
        # Stage-derived mounting is carried on the context
        self.assertIs(ctx.mounting, mounting)

    @patch(
        "wandelbots.omni.core.planning_setup.find_current_mounting",
        return_value=None,
    )
    @patch("wandelbots.omni.core.planning_setup.wb_v2.MotionGroupApi")
    async def test_fetches_joint_limits_when_requested(
        self, mock_mg_api_cls, mock_find_mounting
    ):
        mock_api = AsyncMock()
        mock_mg_api_cls.return_value = mock_api
        desc = make_mock_description(num_joints=6)
        mock_api.get_motion_group_description.return_value = desc

        api_client = MagicMock()
        ctx = await fetch_motion_group_context(
            api_client,
            SAMPLE_CELL,
            SAMPLE_CONTROLLER,
            SAMPLE_MOTION_GROUP,
            include_joint_limits=True,
        )

        self.assertIsNotNone(ctx.joint_position_limits)
        self.assertEqual(len(ctx.joint_position_limits), 6)

    @patch(
        "wandelbots.omni.core.planning_setup.find_current_mounting",
        return_value=None,
    )
    @patch("wandelbots.omni.core.planning_setup.wb_v2.StoreCollisionSetupsApi")
    @patch("wandelbots.omni.core.planning_setup.wb_v2.MotionGroupApi")
    async def test_handles_collision_setup_fetch_error(
        self, mock_mg_api_cls, mock_collision_api_cls, mock_find_mounting
    ):
        mock_api = AsyncMock()
        mock_mg_api_cls.return_value = mock_api
        desc = make_mock_description()
        mock_api.get_motion_group_description.return_value = desc

        mock_collision_api = AsyncMock()
        mock_collision_api_cls.return_value = mock_collision_api
        mock_collision_api.get_stored_collision_setup.side_effect = NotFoundException(
            status=404, reason="Not found"
        )

        api_client = MagicMock()
        ctx = await fetch_motion_group_context(
            api_client,
            SAMPLE_CELL,
            SAMPLE_CONTROLLER,
            SAMPLE_MOTION_GROUP,
            collision_setup_name="missing_setup",
        )

        # A missing setup must not raise; collision_setups stays None.
        self.assertIsNone(ctx.collision_setups)

    @patch(
        "wandelbots.omni.core.planning_setup.find_current_mounting",
        return_value=None,
    )
    @patch("wandelbots.omni.core.planning_setup.wb_v2.StoreCollisionSetupsApi")
    @patch("wandelbots.omni.core.planning_setup.wb_v2.MotionGroupApi")
    async def test_a_required_setup_the_instance_lacks_raises(
        self, mock_mg_api_cls, mock_collision_api_cls, mock_find_mounting
    ):
        mock_api = AsyncMock()
        mock_mg_api_cls.return_value = mock_api
        mock_api.get_motion_group_description.return_value = make_mock_description()
        mock_collision_api = AsyncMock()
        mock_collision_api_cls.return_value = mock_collision_api
        mock_collision_api.get_stored_collision_setup.side_effect = NotFoundException(
            status=404, reason="Not found"
        )

        with self.assertRaises(CollisionSetupNotFoundError) as raised:
            await fetch_motion_group_context(
                MagicMock(),
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                collision_setup_name="with part",
                require_collision_setup=True,
            )

        self.assertIn("'with part'", str(raised.exception))
        self.assertEqual(raised.exception.collision_setup, "with part")

    @patch(
        "wandelbots.omni.core.planning_setup.find_current_mounting",
        return_value=None,
    )
    @patch("wandelbots.omni.core.planning_setup.wb_v2.MotionGroupModelsApi")
    @patch("wandelbots.omni.core.planning_setup.wb_v2.StoreCollisionSetupsApi")
    @patch("wandelbots.omni.core.planning_setup.wb_v2.MotionGroupApi")
    async def test_carried_setups_are_copied_and_not_looked_up(
        self,
        mock_mg_api_cls,
        mock_collision_api_cls,
        mock_models_api_cls,
        mock_find_mounting,
    ):
        mock_api = AsyncMock()
        mock_mg_api_cls.return_value = mock_api
        mock_api.get_motion_group_description.return_value = make_mock_description()
        mock_models_api = AsyncMock()
        mock_models_api.get_motion_group_collision_model.return_value = [{}]
        mock_models_api_cls.return_value = mock_models_api
        carried = {"routine scene": wb_v2_models.CollisionSetup()}

        ctx = await fetch_motion_group_context(
            MagicMock(),
            SAMPLE_CELL,
            SAMPLE_CONTROLLER,
            SAMPLE_MOTION_GROUP,
            collision_setup_name="routine scene",
            collision_setups=carried,
        )

        mock_collision_api_cls.assert_not_called()
        self.assertEqual(list(ctx.collision_setups), ["routine scene"])
        self.assertIsNot(ctx.collision_setups, carried)
        self.assertIsNot(
            ctx.collision_setups["routine scene"], carried["routine scene"]
        )

    @patch(
        "wandelbots.omni.core.planning_setup.find_current_mounting",
        return_value=None,
    )
    @patch("wandelbots.omni.core.planning_setup.wb_v2.MotionGroupModelsApi")
    @patch("wandelbots.omni.core.planning_setup.wb_v2.MotionGroupApi")
    async def test_a_required_setup_without_robot_geometry_raises(
        self, mock_mg_api_cls, mock_models_api_cls, mock_find_mounting
    ):
        mock_api = AsyncMock()
        mock_mg_api_cls.return_value = mock_api
        mock_api.get_motion_group_description.return_value = make_mock_description()
        mock_models_api = AsyncMock()
        mock_models_api.get_motion_group_collision_model.side_effect = (
            NotFoundException(status=404, reason="Not found")
        )
        mock_models_api_cls.return_value = mock_models_api

        with self.assertRaises(CollisionSetupNotFoundError):
            await fetch_motion_group_context(
                MagicMock(),
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                collision_setups={"scene": wb_v2_models.CollisionSetup()},
                require_collision_setup=True,
            )
