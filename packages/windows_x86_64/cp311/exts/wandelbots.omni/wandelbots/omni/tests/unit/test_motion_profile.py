"""Unit tests for the motion profile (distance/velocity/acceleration) computation."""

from __future__ import annotations

import math

import omni.kit.test

from wandelbots.omni.ui.tool.command_routine_planner.motion_profile import (
    compute_motion_profile,
)


class TestComputeMotionProfile(omni.kit.test.AsyncTestCase):
    async def test_empty_for_fewer_than_two_poses(self):
        profile = compute_motion_profile([[0.0, 0.0, 0.0]], [0.0])
        self.assertEqual(profile.distance, [])
        self.assertEqual(profile.velocity, [])
        self.assertEqual(profile.acceleration, [])

    async def test_constant_velocity_straight_line(self):
        # 100 mm every 1 s along X: constant 100 mm/s velocity, zero acceleration.
        poses = [
            [0.0, 0.0, 0.0],
            [100.0, 0.0, 0.0],
            [200.0, 0.0, 0.0],
            [300.0, 0.0, 0.0],
        ]
        times = [0.0, 1.0, 2.0, 3.0]

        profile = compute_motion_profile(poses, times)

        self.assertEqual(
            profile.distance, [(0.0, 0.0), (1.0, 100.0), (2.0, 200.0), (3.0, 300.0)]
        )
        self.assertEqual(len(profile.velocity), 3)
        for _, speed in profile.velocity:
            self.assertAlmostEqual(speed, 100.0)
        self.assertEqual(len(profile.acceleration), 2)
        for _, accel in profile.acceleration:
            self.assertAlmostEqual(accel, 0.0)

    async def test_velocity_and_acceleration_time_alignment(self):
        # Distances 0, 100, 300 at t=0,1,2: velocities 100 mm/s then 200 mm/s,
        # each placed at the midpoint of its own interval.
        poses = [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [300.0, 0.0, 0.0]]
        times = [0.0, 1.0, 2.0]

        profile = compute_motion_profile(poses, times)

        self.assertEqual(profile.velocity, [(0.5, 100.0), (1.5, 200.0)])
        self.assertEqual(len(profile.acceleration), 1)
        accel_time, accel = profile.acceleration[0]
        self.assertAlmostEqual(accel_time, 1.0)
        self.assertAlmostEqual(accel, 100.0)

    async def test_non_positive_time_delta_yields_zero(self):
        poses = [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]]
        times = [1.0, 1.0]

        profile = compute_motion_profile(poses, times)

        self.assertEqual(profile.velocity, [(1.0, 0.0)])

    async def test_a_jump_in_no_time_is_flagged(self):
        poses = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [20.0, 0.0, 0.0]]
        times = [0.0, 1.0, 1.0, 2.0]

        profile = compute_motion_profile(poses, times)

        self.assertEqual([1.0], profile.instant_jumps)

    async def test_a_dwell_is_no_jump(self):
        poses = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.0, 0.0, 0.0]]
        times = [0.0, 1.0, 1.0]

        self.assertEqual([], compute_motion_profile(poses, times).instant_jumps)

    async def test_limits_pass_through(self):
        profile = compute_motion_profile(
            [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]],
            [0.0, 1.0],
            velocity_limit=1500.0,
            acceleration_limit=800.0,
        )
        self.assertAlmostEqual(profile.velocity_limit, 1500.0)
        self.assertAlmostEqual(profile.acceleration_limit, 800.0)

    async def test_limits_default_to_none(self):
        profile = compute_motion_profile([[0.0, 0.0, 0.0]], [0.0])
        self.assertIsNone(profile.velocity_limit)
        self.assertIsNone(profile.acceleration_limit)


class TestJointSeries(omni.kit.test.AsyncTestCase):
    _POSES = [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [200.0, 0.0, 0.0]]
    _TIMES = [0.0, 1.0, 2.0]

    async def test_each_joint_becomes_a_series_in_degrees(self):
        joints = [[0.0, 0.0], [math.pi / 2, 0.1], [math.pi, 0.2]]

        profile = compute_motion_profile(
            self._POSES, self._TIMES, joint_positions_rad=joints
        )

        self.assertEqual(2, len(profile.joint_positions))
        self.assertEqual([0.0, 1.0, 2.0], [t for t, _ in profile.joint_positions[0]])
        for (_, value), expected in zip(profile.joint_positions[0], (0.0, 90.0, 180.0)):
            self.assertAlmostEqual(expected, value)

    async def test_joint_velocities_sit_between_the_samples(self):
        joints = [[0.0], [math.pi / 2], [math.pi / 2]]

        profile = compute_motion_profile(
            self._POSES, self._TIMES, joint_positions_rad=joints
        )

        ((t_first, v_first), (t_second, v_second)) = profile.joint_velocities[0]
        self.assertEqual((0.5, 1.5), (t_first, t_second))
        self.assertAlmostEqual(90.0, v_first)
        self.assertAlmostEqual(0.0, v_second)

    async def test_joint_accelerations_are_the_rate_of_the_velocities(self):
        joints = [[0.0], [math.pi / 2], [math.pi / 2]]

        profile = compute_motion_profile(
            self._POSES, self._TIMES, joint_positions_rad=joints
        )

        ((time, acceleration),) = profile.joint_accelerations[0]
        self.assertAlmostEqual(1.0, time)
        # From 90 deg/s to 0 deg/s within one second.
        self.assertAlmostEqual(-90.0, acceleration)

    async def test_torques_are_plotted_at_the_times_of_their_rows(self):
        torques = [[10.0, -1.0], [20.0, -2.0], [30.0, -3.0]]

        profile = compute_motion_profile(
            self._POSES, self._TIMES, joint_torques_nm=torques
        )

        self.assertEqual(
            [
                list(zip(self._TIMES, [10.0, 20.0, 30.0])),
                list(zip(self._TIMES, [-1.0, -2.0, -3.0])),
            ],
            profile.joint_torques,
        )

    async def test_joints_that_do_not_match_the_times_are_left_out(self):
        profile = compute_motion_profile(
            self._POSES, self._TIMES, joint_positions_rad=[[0.0], [0.1]]
        )

        self.assertEqual([], profile.joint_positions)
        self.assertEqual([], profile.joint_velocities)


class TestColorTopSpeed(omni.kit.test.AsyncTestCase):
    _POSES = [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [400.0, 0.0, 0.0]]
    _TIMES = [0.0, 1.0, 2.0]

    async def test_the_tcp_velocity_limit_is_full_green(self):
        profile = compute_motion_profile(self._POSES, self._TIMES, velocity_limit=250.0)

        self.assertEqual(250.0, profile.color_top_speed)

    async def test_without_a_limit_the_fastest_point_of_the_plan_is_full_green(self):
        # A robot whose description carries joint limits only, such as the KR120.
        profile = compute_motion_profile(self._POSES, self._TIMES)

        self.assertAlmostEqual(300.0, profile.color_top_speed)

    async def test_without_motion_there_is_no_top_speed(self):
        profile = compute_motion_profile([[0.0, 0.0, 0.0]], [0.0])

        self.assertIsNone(profile.color_top_speed)
