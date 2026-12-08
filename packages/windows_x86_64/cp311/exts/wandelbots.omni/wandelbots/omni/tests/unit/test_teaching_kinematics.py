"""Unit tests for the kinematic configuration round trip."""

from __future__ import annotations

from unittest.mock import patch

import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models
from wandelbots_api_client.v2.exceptions import ApiException

from wandelbots.omni.utils import kinematics as kinematics_module
from wandelbots.omni.utils.kinematics import Kinematics
from wandelbots.omni.tests.unit.test_fixtures_teaching import (
    CELL,
    DEFAULT_JOINTS,
    MOTION_GROUP_MODEL,
)

_BRANCH = {
    "shoulder_branch": "FRONT",
    "elbow_branch": "UP",
    "wrist_branch": "NO_FLIP",
}


class StubKinematicsApi:
    """Stands in for the generated ``KinematicsApi``.

    Each behaviour is either a value to return or an exception to raise, and every call is
    recorded so the tests can assert that queries are batched rather than made per pose.
    """

    def __init__(self, **behaviours) -> None:
        self.behaviours = behaviours
        self.calls: list[tuple[str, object]] = []

    def _respond(self, name: str, request):
        self.calls.append((name, request))
        behaviour = self.behaviours.get(name)
        if isinstance(behaviour, Exception):
            raise behaviour
        return behaviour

    async def get_kinematic_configuration(
        self, cell, get_kinematic_configuration_request
    ):
        return self._respond("configurations", get_kinematic_configuration_request)

    async def configured_pose_inverse(self, cell, configured_pose_inverse_request):
        return self._respond("inverse", configured_pose_inverse_request)

    async def forward_kinematics(self, cell, forward_kinematics_request):
        return self._respond("forward", forward_kinematics_request)


def _kinematics(**behaviours):
    """Build a :class:`Kinematics` wired to a stub API. Returns ``(kinematics, stub)``."""
    stub = StubKinematicsApi(**behaviours)
    with patch.object(kinematics_module.wb, "KinematicsApi", lambda _client: stub):
        return Kinematics(api_client=object(), cell=CELL), stub


def _configuration_response(count: int):
    return wb_v2_models.GetKinematicConfigurationResponse(
        kinematic_configurations=[
            wb_v2_models.KinematicConfiguration(
                kinematic_branch=wb_v2_models.KinematicBranch(**_BRANCH)
            )
            for _ in range(count)
        ]
    )


def _inverse_response(joint_lists):
    return wb_v2_models.ConfiguredPoseInverseResponse(
        response=wb_v2_models.ConfiguredPoseInverseResponseResponse(joint_lists)
    )


def _inverse_failure():
    failure = wb_v2_models.ConfiguredPoseInverseFailedResponse(
        joint_positions=[], feedbacks=[]
    )
    return wb_v2_models.ConfiguredPoseInverseResponse(
        response=wb_v2_models.ConfiguredPoseInverseResponseResponse(failure)
    )


class TestConfigurationsForJoints(omni.kit.test.AsyncTestCase):
    async def test_one_request_covers_every_pose(self):
        """A robot with forty taught poses must not mean forty requests."""
        kinematics, stub = _kinematics(configurations=_configuration_response(3))
        result = await kinematics.configurations_for_joints(
            MOTION_GROUP_MODEL, [DEFAULT_JOINTS, DEFAULT_JOINTS, DEFAULT_JOINTS]
        )

        self.assertEqual(len(result), 3)
        self.assertEqual(len(stub.calls), 1)
        request = stub.calls[0][1]
        self.assertEqual(request.motion_group_model, MOTION_GROUP_MODEL)
        self.assertEqual(len(request.joint_positions), 3)

    async def test_configurations_are_returned_as_models(self):
        kinematics, _ = _kinematics(configurations=_configuration_response(1))
        result = await kinematics.configurations_for_joints(
            MOTION_GROUP_MODEL, [DEFAULT_JOINTS]
        )
        self.assertEqual(result[0].kinematic_branch.shoulder_branch, "FRONT")

    async def test_unsupported_motion_group_is_a_value_not_an_error(self):
        """422 means the branch model does not cover this robot.

        The caller then pins the posture on the command target instead, so this has to be
        a value it can branch on rather than an exception.
        """
        kinematics, _ = _kinematics(configurations=ApiException(status=422))
        result = await kinematics.configurations_for_joints(
            MOTION_GROUP_MODEL, [DEFAULT_JOINTS]
        )
        self.assertIsNone(result)

    async def test_other_failures_still_raise(self):
        """A 500 is not "this robot has no branches" and must not be swallowed."""
        kinematics, _ = _kinematics(configurations=ApiException(status=500))
        with self.assertRaises(ApiException):
            await kinematics.configurations_for_joints(
                MOTION_GROUP_MODEL, [DEFAULT_JOINTS]
            )

    async def test_no_joints_makes_no_request(self):
        kinematics, stub = _kinematics()
        self.assertEqual(
            await kinematics.configurations_for_joints(MOTION_GROUP_MODEL, []), []
        )
        self.assertEqual(stub.calls, [])


class TestJointsForPoses(omni.kit.test.AsyncTestCase):
    def _pose(self):
        return wb_v2_models.ConfiguredPose(
            pose=wb_v2_models.Pose(
                position=[500.0, 200.0, 300.0], orientation=[0.0, 1.57, 0.0]
            )
        )

    async def test_joint_positions_are_unwrapped_from_the_union(self):
        kinematics, _ = _kinematics(inverse=_inverse_response([DEFAULT_JOINTS]))
        result = await kinematics.joints_for_poses(MOTION_GROUP_MODEL, [self._pose()])
        self.assertEqual(result, [DEFAULT_JOINTS])

    async def test_one_request_covers_every_pose(self):
        kinematics, stub = _kinematics(
            inverse=_inverse_response([DEFAULT_JOINTS, DEFAULT_JOINTS])
        )
        await kinematics.joints_for_poses(
            MOTION_GROUP_MODEL, [self._pose(), self._pose()]
        )
        self.assertEqual(len(stub.calls), 1)
        self.assertEqual(len(stub.calls[0][1].tcp_poses), 2)

    async def test_tcp_offset_and_mounting_are_passed_through(self):
        kinematics, stub = _kinematics(inverse=_inverse_response([DEFAULT_JOINTS]))
        offset = wb_v2_models.Pose(position=[0.0, 0.0, 150.0])
        await kinematics.joints_for_poses(
            MOTION_GROUP_MODEL, [self._pose()], tcp_offset=offset
        )
        self.assertEqual(list(stub.calls[0][1].tcp_offset.position), [0.0, 0.0, 150.0])

    async def test_unreachable_poses_report_none_rather_than_raising(self):
        """One pose that cannot be reached is a data problem, not a broken import."""
        kinematics, _ = _kinematics(inverse=_inverse_failure())
        result = await kinematics.joints_for_poses(MOTION_GROUP_MODEL, [self._pose()])
        self.assertIsNone(result)

    async def test_api_failure_reports_none(self):
        kinematics, _ = _kinematics(inverse=ApiException(status=500))
        result = await kinematics.joints_for_poses(MOTION_GROUP_MODEL, [self._pose()])
        self.assertIsNone(result)

    async def test_no_poses_makes_no_request(self):
        kinematics, stub = _kinematics()
        self.assertEqual(await kinematics.joints_for_poses(MOTION_GROUP_MODEL, []), [])
        self.assertEqual(stub.calls, [])


class TestPosesForJoints(omni.kit.test.AsyncTestCase):
    async def test_poses_come_back_in_millimetres(self):
        """Used to identify the pose a routine starts from, so the units have to match."""
        response = wb_v2_models.ForwardKinematicsResponse(
            tcp_poses=[
                wb_v2_models.Pose(
                    position=[1200.0, 0.0, 850.0], orientation=[0.0, 3.14, 0.0]
                )
            ]
        )
        kinematics, _ = _kinematics(forward=response)
        result = await kinematics.poses_for_joints(MOTION_GROUP_MODEL, [DEFAULT_JOINTS])

        self.assertEqual(result[0].pose, [1200.0, 0.0, 850.0, 0.0, 3.14, 0.0])

    async def test_api_failure_reports_none(self):
        kinematics, _ = _kinematics(forward=ApiException(status=500))
        result = await kinematics.poses_for_joints(MOTION_GROUP_MODEL, [DEFAULT_JOINTS])
        self.assertIsNone(result)

    async def test_no_joints_makes_no_request(self):
        kinematics, stub = _kinematics()
        self.assertEqual(await kinematics.poses_for_joints(MOTION_GROUP_MODEL, []), [])
        self.assertEqual(stub.calls, [])
