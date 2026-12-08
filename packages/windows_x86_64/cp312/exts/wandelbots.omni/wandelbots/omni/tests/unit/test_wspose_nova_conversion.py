"""Unit tests for the WSPose <-> NOVA Pose conversion.

Both representations are millimetres plus a rotation vector in radians, so the
conversion must not scale in either direction. These tests are the regression guard
against reintroducing a metre conversion at the API boundary.
"""

from __future__ import annotations

import math

import omni.kit.test
import wandelbots_api_client.v2.models as nova_models

from wandelbots.omni.datatypes import WSPose


class TestWSPoseNovaConversion(omni.kit.test.AsyncTestCase):
    async def test_to_nova_pose_does_not_scale_position(self):
        """Millimetres stay millimetres: no division by 1000."""
        ws_pose = WSPose(pose=[100.0, 200.0, 300.0, 0.0, math.pi / 2, 0.0])
        nova_pose = ws_pose.to_nova_pose()

        self.assertEqual(list(nova_pose.position), [100.0, 200.0, 300.0])
        self.assertEqual(list(nova_pose.orientation), [0.0, math.pi / 2, 0.0])

    async def test_from_nova_pose_does_not_scale_position(self):
        """Millimetres stay millimetres: no multiplication by 1000."""
        nova_pose = nova_models.Pose(
            position=[100.0, 200.0, 300.0], orientation=[0.0, math.pi / 2, 0.0]
        )
        ws_pose = WSPose.from_nova_pose(nova_pose)

        self.assertEqual(ws_pose.pose, [100.0, 200.0, 300.0, 0.0, math.pi / 2, 0.0])

    async def test_round_trip_is_exact(self):
        """from_nova_pose is the exact inverse of to_nova_pose."""
        original = WSPose(pose=[512.25, -128.5, 934.75, 0.1, -2.4, 3.05])
        restored = WSPose.from_nova_pose(original.to_nova_pose())

        self.assertEqual(restored.pose, original.pose)

    async def test_round_trip_of_zero_pose(self):
        original = WSPose(pose=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        restored = WSPose.from_nova_pose(original.to_nova_pose())

        self.assertEqual(restored.pose, original.pose)

    async def test_from_nova_pose_defaults_absent_components_to_zero(self):
        """position and orientation are optional on the NOVA model."""
        ws_pose = WSPose.from_nova_pose(nova_models.Pose())

        self.assertEqual(ws_pose.pose, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    async def test_from_nova_pose_defaults_missing_orientation_only(self):
        nova_pose = nova_models.Pose(position=[1.0, 2.0, 3.0])
        ws_pose = WSPose.from_nova_pose(nova_pose)

        self.assertEqual(ws_pose.pose, [1.0, 2.0, 3.0, 0.0, 0.0, 0.0])
