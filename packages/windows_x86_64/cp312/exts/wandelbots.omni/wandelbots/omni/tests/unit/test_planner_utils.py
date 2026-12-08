"""Unit tests for planner_utils planning functions and error parsing utilities."""

from __future__ import annotations

import json
from unittest.mock import AsyncMock, MagicMock, patch

import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.tests.unit.test_fixtures import (
    SAMPLE_CELL,
    SAMPLE_CONTROLLER,
    SAMPLE_JOINT_CONFIGS,
    SAMPLE_MOTION_GROUP,
    SAMPLE_TCP_NAME,
    make_mock_api_configuration,
    make_mock_description,
)
from wandelbots.omni.ui.tool.planner_utils import (
    PlanFailure,
    PlanSuccess,
    joint_position_from_failed_response,
    plan_failure_from_raw,
    plan_failure_from_response,
    plan_trajectory,
)


def _failed_response(feedback, joint_trajectory=None, location=1.3):
    return wb_v2_models.PlanTrajectoryFailedResponse(
        error_feedback=wb_v2_models.PlanTrajectoryFailedResponseErrorFeedback(feedback),
        error_location_on_trajectory=location,
        joint_trajectory=joint_trajectory,
    )


def _out_of_workspace():
    return wb_v2_models.FeedbackOutOfWorkspace(
        error_feedback_name="FeedbackOutOfWorkspace"
    )


class TestParsePlanTrajectoryError(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        pass

    async def tearDown(self):
        pass

    async def test_returns_none_for_invalid_json(self):
        self.assertIsNone(plan_failure_from_raw("not json"))
        self.assertIsNone(plan_failure_from_raw(None))
        self.assertIsNone(plan_failure_from_raw(b""))

    async def test_returns_none_for_success_response(self):
        data = {"response": {"joint_positions": [[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]]}}
        self.assertIsNone(plan_failure_from_raw(json.dumps(data)))

    async def test_extracts_error_feedback_name(self):
        data = {
            "response": {
                "joint_positions": None,
                "error_feedback": {"error_feedback_name": "JointLimitViolation"},
            }
        }
        result = plan_failure_from_raw(json.dumps(data)).error
        self.assertIn("JointLimitViolation", result)

    async def test_extracts_error_with_invalid_tcp_pose(self):
        data = {
            "response": {
                "joint_positions": None,
                "error_feedback": {
                    "error_feedback_name": "UnreachablePose",
                    "invalid_tcp_pose": {"position": [100, 200, 300]},
                },
            }
        }
        result = plan_failure_from_raw(json.dumps(data)).error
        self.assertIn("UnreachablePose", result)
        self.assertIn("pose=", result)

    async def test_extracts_error_with_joint_index(self):
        data = {
            "response": {
                "joint_positions": None,
                "error_feedback": {
                    "error_feedback_name": "JointLimitExceeded",
                    "joint_index": 3,
                    "joint_position": 7.5,
                },
            }
        }
        result = plan_failure_from_raw(json.dumps(data)).error
        self.assertIn("joint_index=3", result)
        self.assertIn("joint_position=7.5", result)

    async def test_returns_fallback_error_name(self):
        data = {"response": {"error_feedback_name": "SomeError"}}
        result = plan_failure_from_raw(json.dumps(data)).error
        self.assertIn("SomeError", result)

    async def test_returns_none_when_no_response_dict(self):
        data = {"other_key": "value"}
        self.assertIsNone(plan_failure_from_raw(json.dumps(data)))


class TestFormatErrorFeedback(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        pass

    async def tearDown(self):
        pass

    async def test_format_with_error_feedback_name(self):
        feedback = MagicMock()
        feedback.actual_instance = feedback
        feedback.error_feedback_name = "CollisionDetected"
        feedback.invalid_tcp_pose = None
        feedback.joint_index = None

        result_inner = MagicMock()
        result_inner.error_feedback = feedback

        result = plan_failure_from_response(result_inner).error
        self.assertIn("CollisionDetected", result)

    async def test_format_with_invalid_tcp_pose(self):
        pose = MagicMock()
        pose.position = [100, 200, 300]
        feedback = MagicMock()
        feedback.actual_instance = feedback
        feedback.error_feedback_name = "UnreachablePose"
        feedback.invalid_tcp_pose = pose
        feedback.joint_index = None

        result_inner = MagicMock()
        result_inner.error_feedback = feedback

        result = plan_failure_from_response(result_inner).error
        self.assertIn("UnreachablePose", result)
        self.assertIn("pose.position=", result)

    async def test_format_without_feedback(self):
        result_inner = MagicMock()
        result_inner.error_feedback = None
        result = plan_failure_from_response(result_inner).error
        self.assertIsNotNone(result)


class TestPlanResult(omni.kit.test.AsyncTestCase):
    async def test_plan_success(self):
        trajectory = MagicMock()
        result = PlanSuccess(joint_trajectory=trajectory)
        self.assertIsInstance(result, PlanSuccess)
        self.assertEqual(result.joint_trajectory, trajectory)
        self.assertIsNone(result.via_joint_positions)

    async def test_plan_failure(self):
        result = PlanFailure(error="Planning failed")
        self.assertIsInstance(result, PlanFailure)
        self.assertEqual(result.error, "Planning failed")
        self.assertIsNone(result.failed_joint_position)
        self.assertIsNone(result.partial_joint_positions)
        self.assertIsNone(result.error_location_on_trajectory)
        self.assertIsNone(result.segment_index)


class TestJointPositionFromFailedResponse(omni.kit.test.AsyncTestCase):
    async def test_prefers_feedback_joint_position(self):
        feedback = wb_v2_models.FeedbackJointLimitExceeded(
            joint_index=2,
            joint_position=SAMPLE_JOINT_CONFIGS[2],
            error_feedback_name="FeedbackJointLimitExceeded",
        )
        response = _failed_response(feedback, _jt(SAMPLE_JOINT_CONFIGS[:2]))

        self.assertEqual(
            joint_position_from_failed_response(response), SAMPLE_JOINT_CONFIGS[2]
        )

    async def test_singularity_uses_singular_joint_position(self):
        feedback = wb_v2_models.FeedbackSingularity(
            singular_joint_position=SAMPLE_JOINT_CONFIGS[1],
            error_feedback_name="FeedbackSingularity",
        )

        self.assertEqual(
            joint_position_from_failed_response(_failed_response(feedback)),
            SAMPLE_JOINT_CONFIGS[1],
        )

    async def test_falls_back_to_last_trajectory_sample(self):
        response = _failed_response(_out_of_workspace(), _jt(SAMPLE_JOINT_CONFIGS[:2]))

        self.assertEqual(
            joint_position_from_failed_response(response), SAMPLE_JOINT_CONFIGS[1]
        )

    async def test_returns_none_without_joint_data(self):
        response = _failed_response(_out_of_workspace())

        self.assertIsNone(joint_position_from_failed_response(response))
        self.assertIsNone(joint_position_from_failed_response(None))

    async def test_plan_failure_from_response_carries_all_fields(self):
        feedback = wb_v2_models.FeedbackCollision(
            joint_position=SAMPLE_JOINT_CONFIGS[2],
            error_feedback_name="FeedbackCollision",
        )
        response = _failed_response(
            feedback, _jt(SAMPLE_JOINT_CONFIGS[:2]), location=1.3
        )

        failure = plan_failure_from_response(response)

        self.assertIn("FeedbackCollision", failure.error)
        self.assertEqual(failure.failed_joint_position, SAMPLE_JOINT_CONFIGS[2])
        self.assertEqual(failure.partial_joint_positions, SAMPLE_JOINT_CONFIGS[:2])
        self.assertAlmostEqual(failure.error_location_on_trajectory, 1.3, places=9)
        self.assertIsNone(failure.segment_index)

    async def test_plan_failure_from_response_tolerates_unknown_schema(self):
        failure = plan_failure_from_response(None)

        self.assertIn("did not match", failure.error)
        self.assertIsNone(failure.failed_joint_position)
        self.assertIsNone(failure.partial_joint_positions)


class TestPlanFailureFromRaw(omni.kit.test.AsyncTestCase):
    def _raw(self, error_feedback, joint_trajectory=None, location=0.5):
        response = {
            "joint_positions": None,
            "error_feedback": error_feedback,
            "error_location_on_trajectory": location,
        }
        if joint_trajectory is not None:
            response["joint_trajectory"] = {"joint_positions": joint_trajectory}
        return json.dumps({"response": response})

    async def test_extracts_joint_position_list(self):
        raw = self._raw(
            {"error_feedback_name": "FeedbackCollision", "joint_position": [0.1, 0.2]}
        )

        failure = plan_failure_from_raw(raw)

        self.assertIn("FeedbackCollision", failure.error)
        self.assertEqual(failure.failed_joint_position, [0.1, 0.2])
        self.assertAlmostEqual(failure.error_location_on_trajectory, 0.5, places=9)

    async def test_ignores_scalar_joint_position(self):
        raw = self._raw(
            {
                "error_feedback_name": "JointLimitExceeded",
                "joint_index": 3,
                "joint_position": 7.5,
            }
        )

        failure = plan_failure_from_raw(raw)

        self.assertIn("joint_index=3", failure.error)
        self.assertIsNone(failure.failed_joint_position)

    async def test_falls_back_to_trajectory_last_sample(self):
        raw = self._raw(
            {"error_feedback_name": "FeedbackOutOfWorkspace"},
            joint_trajectory=SAMPLE_JOINT_CONFIGS[:2],
        )

        failure = plan_failure_from_raw(raw)

        self.assertEqual(failure.failed_joint_position, SAMPLE_JOINT_CONFIGS[1])
        self.assertEqual(failure.partial_joint_positions, SAMPLE_JOINT_CONFIGS[:2])

    async def test_returns_none_for_success_response(self):
        data = {"response": {"joint_positions": [[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]]}}

        self.assertIsNone(plan_failure_from_raw(json.dumps(data)))
        self.assertIsNone(plan_failure_from_raw("not json"))


class TestPlanTrajectory(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.api_config = make_mock_api_configuration()

    async def tearDown(self):
        pass

    @patch("wandelbots.omni.core.planning_setup.fetch_motion_group_context")
    @patch("wandelbots.omni.ui.tool.planner_utils.get_api_client_from_config")
    async def test_plan_trajectory_simple_success(
        self, mock_get_client, mock_fetch_ctx
    ):
        import wandelbots_api_client.v2.models as wb_v2_models

        mock_client = AsyncMock()
        mock_get_client.return_value.__aenter__ = AsyncMock(return_value=mock_client)
        mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)

        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = wb_v2_models.Pose(
            position=[1.0, 2.0, 3.0], orientation=[0.0, 0.0, 0.0]
        )
        ctx.description = make_mock_description()
        ctx.joint_position_limits = None
        ctx.collision_setups = None
        ctx.mounting = None
        mock_fetch_ctx.return_value = ctx

        joint_trajectory = wb_v2_models.JointTrajectory(
            joint_positions=SAMPLE_JOINT_CONFIGS[:2],
            locations=[0.0, 1.0],
            times=[0.0, 2.0],
        )
        mock_response = MagicMock()
        mock_response.response.actual_instance = joint_trajectory

        mock_plan_api = AsyncMock()
        mock_plan_api.plan_trajectory.return_value = mock_response

        motion_commands = [
            wb_v2_models.MotionCommand(
                path=wb_v2_models.MotionCommandPath(
                    wb_v2_models.PathCartesianPTP(
                        target_pose=wb_v2_models.Pose(
                            position=[600.0, 200.0, 300.0],
                            orientation=[0.0, 3.14, 0.0],
                        ),
                        path_definition_name="PathCartesianPTP",
                    )
                )
            )
        ]

        with patch(
            "wandelbots.omni.ui.tool.planner_utils.wb.TrajectoryPlanningApi",
            return_value=mock_plan_api,
        ):
            result = await plan_trajectory(
                self.api_config,
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                motion_commands=motion_commands,
                start_joint_position=SAMPLE_JOINT_CONFIGS[0],
                tcp_name=SAMPLE_TCP_NAME,
            )

        self.assertIsInstance(result, PlanSuccess)
        self.assertEqual(result.joint_trajectory, joint_trajectory)
        self.assertEqual(mock_fetch_ctx.call_args.kwargs["tcp_name"], SAMPLE_TCP_NAME)
        request = mock_plan_api.plan_trajectory.call_args.kwargs[
            "plan_trajectory_request"
        ]
        self.assertEqual(request.start_joint_position, SAMPLE_JOINT_CONFIGS[0])
        self.assertEqual(request.motion_commands, motion_commands)
        self.assertEqual(request.motion_group_setup.tcp_offset, ctx.tcp_offset)

    @patch("wandelbots.omni.core.planning_setup.fetch_motion_group_context")
    @patch("wandelbots.omni.ui.tool.planner_utils.get_api_client_from_config")
    async def test_plan_trajectory_failure_carries_joint_data(
        self, mock_get_client, mock_fetch_ctx
    ):
        mock_client = AsyncMock()
        mock_get_client.return_value.__aenter__ = AsyncMock(return_value=mock_client)
        mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)

        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = None
        ctx.description = make_mock_description()
        ctx.joint_position_limits = None
        ctx.collision_setups = None
        ctx.mounting = None
        mock_fetch_ctx.return_value = ctx

        feedback = wb_v2_models.FeedbackCollision(
            joint_position=SAMPLE_JOINT_CONFIGS[2],
            error_feedback_name="FeedbackCollision",
        )
        mock_plan_api = AsyncMock()
        mock_plan_api.plan_trajectory.return_value = _plan_resp(
            _failed_response(feedback, _jt(SAMPLE_JOINT_CONFIGS[:2]), location=1.3)
        )

        with patch(
            "wandelbots.omni.ui.tool.planner_utils.wb.TrajectoryPlanningApi",
            return_value=mock_plan_api,
        ):
            result = await plan_trajectory(
                self.api_config,
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                motion_commands=[_cmd([600.0, 200.0, 300.0])],
                start_joint_position=SAMPLE_JOINT_CONFIGS[0],
                tcp_name=SAMPLE_TCP_NAME,
            )

        self.assertIsInstance(result, PlanFailure)
        self.assertIn("FeedbackCollision", result.error)
        self.assertEqual(result.failed_joint_position, SAMPLE_JOINT_CONFIGS[2])
        self.assertEqual(result.partial_joint_positions, SAMPLE_JOINT_CONFIGS[:2])
        self.assertAlmostEqual(result.error_location_on_trajectory, 1.3, places=9)

    @patch("wandelbots.omni.core.planning_setup.fetch_motion_group_context")
    @patch("wandelbots.omni.ui.tool.planner_utils.get_api_client_from_config")
    async def test_plan_trajectory_api_exception_with_raw_fallback(
        self, mock_get_client, mock_fetch_ctx
    ):
        mock_client = AsyncMock()
        mock_get_client.return_value.__aenter__ = AsyncMock(return_value=mock_client)
        mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)

        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = None
        ctx.description = make_mock_description()
        ctx.joint_position_limits = None
        ctx.collision_setups = None
        ctx.mounting = None
        mock_fetch_ctx.return_value = ctx

        mock_plan_api = AsyncMock()
        mock_plan_api.plan_trajectory.side_effect = Exception("Deserialization failed")

        error_json = json.dumps(
            {
                "response": {
                    "joint_positions": None,
                    "error_feedback": {"error_feedback_name": "UnreachablePose"},
                }
            }
        ).encode()
        mock_raw_response = AsyncMock()
        mock_raw_response.read.return_value = error_json
        mock_plan_api.plan_trajectory_without_preload_content.return_value = (
            mock_raw_response
        )

        import wandelbots_api_client.v2.models as wb_v2_models

        motion_commands = [
            wb_v2_models.MotionCommand(
                path=wb_v2_models.MotionCommandPath(
                    wb_v2_models.PathCartesianPTP(
                        target_pose=wb_v2_models.Pose(
                            position=[600.0, 200.0, 300.0],
                            orientation=[0.0, 3.14, 0.0],
                        ),
                        path_definition_name="PathCartesianPTP",
                    )
                )
            )
        ]

        with patch(
            "wandelbots.omni.ui.tool.planner_utils.wb.TrajectoryPlanningApi",
            return_value=mock_plan_api,
        ):
            result = await plan_trajectory(
                self.api_config,
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                motion_commands=motion_commands,
                start_joint_position=SAMPLE_JOINT_CONFIGS[0],
            )

        self.assertIsInstance(result, PlanFailure)
        self.assertIn("UnreachablePose", result.error)

    @patch("wandelbots.omni.core.planning_setup.fetch_motion_group_context")
    @patch("wandelbots.omni.ui.tool.planner_utils.get_api_client_from_config")
    async def test_plan_trajectory_api_exception_propagates(
        self, mock_get_client, mock_fetch_ctx
    ):
        mock_client = AsyncMock()
        mock_get_client.return_value.__aenter__ = AsyncMock(return_value=mock_client)
        mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)

        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = None
        ctx.description = make_mock_description()
        ctx.joint_position_limits = None
        ctx.collision_setups = None
        ctx.mounting = None
        mock_fetch_ctx.return_value = ctx

        mock_plan_api = AsyncMock()
        mock_plan_api.plan_trajectory.side_effect = Exception("API timeout")

        mock_raw_response = AsyncMock()
        mock_raw_response.read.return_value = b"not valid json"
        mock_plan_api.plan_trajectory_without_preload_content.return_value = (
            mock_raw_response
        )

        import wandelbots_api_client.v2.models as wb_v2_models

        motion_commands = [
            wb_v2_models.MotionCommand(
                path=wb_v2_models.MotionCommandPath(
                    wb_v2_models.PathCartesianPTP(
                        target_pose=wb_v2_models.Pose(
                            position=[600.0, 200.0, 300.0],
                            orientation=[0.0, 3.14, 0.0],
                        ),
                        path_definition_name="PathCartesianPTP",
                    )
                )
            )
        ]

        with patch(
            "wandelbots.omni.ui.tool.planner_utils.wb.TrajectoryPlanningApi",
            return_value=mock_plan_api,
        ):
            with self.assertRaises(Exception) as cm:
                await plan_trajectory(
                    self.api_config,
                    SAMPLE_CELL,
                    SAMPLE_CONTROLLER,
                    SAMPLE_MOTION_GROUP,
                    motion_commands=motion_commands,
                    start_joint_position=SAMPLE_JOINT_CONFIGS[0],
                )
            self.assertIn("API timeout", str(cm.exception))


def _cmd(pos):
    import wandelbots_api_client.v2.models as wb_v2_models

    return wb_v2_models.MotionCommand(
        path=wb_v2_models.MotionCommandPath(
            wb_v2_models.PathCartesianPTP(
                target_pose=wb_v2_models.Pose(
                    position=pos, orientation=[0.0, 3.14, 0.0]
                ),
                path_definition_name="PathCartesianPTP",
            )
        )
    )


def _joint_cmd(joints):
    return wb_v2_models.MotionCommand(
        path=wb_v2_models.MotionCommandPath(
            wb_v2_models.PathJointPTP(
                target_joint_position=joints, path_definition_name="PathJointPTP"
            )
        )
    )


def _jt(joint_positions):
    import wandelbots_api_client.v2.models as wb_v2_models

    return wb_v2_models.JointTrajectory(
        joint_positions=joint_positions,
        locations=[float(i) for i in range(len(joint_positions))],
        times=[float(i) for i in range(len(joint_positions))],
    )


def _plan_resp(joint_trajectory):
    resp = MagicMock()
    resp.response.actual_instance = joint_trajectory
    return resp


def _cf_resp(joint_trajectory, motion_commands):
    """A plan-collision-free response: a JointTrajectory plus the motion
    commands that produced it (a direct leg, or a leg plus a via-point when
    the segment needed to route around an obstacle)."""
    resp = MagicMock()
    resp.response.actual_instance = joint_trajectory
    resp.motion_commands = motion_commands
    return resp
