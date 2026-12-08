"""Unit tests for IKService."""

from __future__ import annotations

import asyncio
from unittest.mock import AsyncMock, MagicMock, patch

import aiohttp
import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.tests.unit.test_fixtures import (
    SAMPLE_CELL,
    SAMPLE_CONTROLLER,
    SAMPLE_JOINT_CONFIGS,
    SAMPLE_MOTION_GROUP,
    SAMPLE_POSE,
    SAMPLE_POSES,
    SAMPLE_TCP_NAME,
    make_mock_api_configuration,
)
from wandelbots.omni.ui.tool.command_routine_planner.service.ik_service import (
    IK_BATCH_CONCURRENCY,
    IKResult,
    IKService,
)

_SERVICE_MODULE = "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service"


class TestIKService(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.service = IKService()
        self.api_config = make_mock_api_configuration()

    async def tearDown(self):
        pass

    def _make_ik_response(self, joint_configs: list[list[float]] | None = None):
        response = MagicMock()
        if joint_configs:
            response.joints = [joint_configs]
        else:
            response.joints = [[]]
        return response

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.fetch_motion_group_context"
    )
    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.get_api_client_from_config"
    )
    async def test_fetch_ik_success(self, mock_get_client, mock_fetch_ctx):
        mock_client = AsyncMock()
        mock_get_client.return_value.__aenter__ = AsyncMock(return_value=mock_client)
        mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)

        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = None
        ctx.mounting = wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0])
        ctx.joint_position_limits = None
        ctx.collision_setups = None
        mock_fetch_ctx.return_value = ctx

        expected_joints = SAMPLE_JOINT_CONFIGS[:2]
        mock_ik_api = AsyncMock()
        mock_ik_api.inverse_kinematics.return_value = self._make_ik_response(
            expected_joints
        )

        with patch(
            "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.wb_v2.KinematicsApi",
            return_value=mock_ik_api,
        ):
            result = await self.service.fetch_ik(
                self.api_config,
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                SAMPLE_POSE,
                tcp_name=SAMPLE_TCP_NAME,
            )

        self.assertIsInstance(result, IKResult)
        self.assertEqual(result.joint_configs, expected_joints)
        self.assertIsNone(result.error)
        # World-frame convention: the request must carry the stage-derived
        # mounting from the context.
        sent_request = mock_ik_api.inverse_kinematics.call_args.kwargs[
            "inverse_kinematics_request"
        ]
        self.assertEqual(sent_request.mounting, ctx.mounting)

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.fetch_motion_group_context"
    )
    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.get_api_client_from_config"
    )
    async def test_fetch_ik_empty_result(self, mock_get_client, mock_fetch_ctx):
        mock_client = AsyncMock()
        mock_get_client.return_value.__aenter__ = AsyncMock(return_value=mock_client)
        mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)

        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = None
        ctx.mounting = wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0])
        ctx.joint_position_limits = None
        ctx.collision_setups = None
        mock_fetch_ctx.return_value = ctx

        mock_ik_api = AsyncMock()
        mock_ik_api.inverse_kinematics.return_value = self._make_ik_response(None)

        with patch(
            "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.wb_v2.KinematicsApi",
            return_value=mock_ik_api,
        ):
            result = await self.service.fetch_ik(
                self.api_config,
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                SAMPLE_POSE,
            )

        self.assertIsInstance(result, IKResult)
        self.assertEqual(result.joint_configs, [])
        self.assertIsNone(result.error)

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.fetch_motion_group_context"
    )
    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.get_api_client_from_config"
    )
    async def test_fetch_ik_batch_all_success(self, mock_get_client, mock_fetch_ctx):
        mock_client = AsyncMock()
        mock_get_client.return_value.__aenter__ = AsyncMock(return_value=mock_client)
        mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)

        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = None
        ctx.mounting = wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0])
        ctx.joint_position_limits = None
        ctx.collision_setups = None
        mock_fetch_ctx.return_value = ctx

        mock_ik_api = AsyncMock()
        # Each call returns different configs
        configs_per_pose = [
            [SAMPLE_JOINT_CONFIGS[0]],
            [SAMPLE_JOINT_CONFIGS[1]],
            [SAMPLE_JOINT_CONFIGS[2]],
        ]
        call_count = [0]

        async def mock_inverse_kinematics(**kwargs):
            idx = call_count[0]
            call_count[0] += 1
            return self._make_ik_response(configs_per_pose[idx % len(configs_per_pose)])

        mock_ik_api.inverse_kinematics = mock_inverse_kinematics

        callback_results = []

        def on_result(idx, result):
            callback_results.append((idx, result))

        with patch(
            "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.wb_v2.KinematicsApi",
            return_value=mock_ik_api,
        ):
            results = await self.service.fetch_ik_batch(
                self.api_config,
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                SAMPLE_POSES,
                on_result=on_result,
            )

        self.assertEqual(len(results), 3)
        for r in results:
            self.assertIsInstance(r, IKResult)
            self.assertGreater(len(r.joint_configs), 0)

        # Callback should have been called for each pose
        self.assertEqual(len(callback_results), 3)

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.fetch_motion_group_context"
    )
    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.get_api_client_from_config"
    )
    async def test_fetch_ik_batch_partial_failure(
        self, mock_get_client, mock_fetch_ctx
    ):
        mock_client = AsyncMock()
        mock_get_client.return_value.__aenter__ = AsyncMock(return_value=mock_client)
        mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)

        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = None
        ctx.mounting = wb_v2_models.Pose(position=[0, 0, 0], orientation=[0, 0, 0])
        ctx.joint_position_limits = None
        ctx.collision_setups = None
        mock_fetch_ctx.return_value = ctx

        mock_ik_api = AsyncMock()
        call_count = [0]

        async def mock_inverse_kinematics(**kwargs):
            idx = call_count[0]
            call_count[0] += 1
            if idx == 1:
                raise aiohttp.ClientError("Pose unreachable")
            return self._make_ik_response([SAMPLE_JOINT_CONFIGS[0]])

        mock_ik_api.inverse_kinematics = mock_inverse_kinematics

        with patch(
            "wandelbots.omni.ui.tool.command_routine_planner.service.ik_service.wb_v2.KinematicsApi",
            return_value=mock_ik_api,
        ):
            results = await self.service.fetch_ik_batch(
                self.api_config,
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                SAMPLE_POSES,
            )

        self.assertEqual(len(results), 3)
        # First and third should succeed
        self.assertGreater(len(results[0].joint_configs), 0)
        self.assertIsNone(results[0].error)
        # Second should have error
        self.assertIsNotNone(results[1].error)
        self.assertIn("unreachable", results[1].error)
        # Third should succeed
        self.assertGreater(len(results[2].joint_configs), 0)

    def _patch_batch(self, mock_ik_api):
        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = None
        ctx.mounting = None
        ctx.joint_position_limits = None
        ctx.collision_setups = None
        get_client = patch(f"{_SERVICE_MODULE}.get_api_client_from_config")
        fetch_context = patch(
            f"{_SERVICE_MODULE}.fetch_motion_group_context", return_value=ctx
        )
        kinematics_api = patch(
            f"{_SERVICE_MODULE}.wb_v2.KinematicsApi", return_value=mock_ik_api
        )
        return get_client, fetch_context, kinematics_api

    async def _run_batch(self, mock_ik_api, poses, **kwargs):
        get_client, fetch_context, kinematics_api = self._patch_batch(mock_ik_api)
        with get_client as mock_get_client, fetch_context as mock_fetch, kinematics_api:
            mock_get_client.return_value.__aenter__ = AsyncMock(
                return_value=AsyncMock()
            )
            mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)
            results = await self.service.fetch_ik_batch(
                self.api_config,
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                poses,
                **kwargs,
            )
        return results, mock_fetch

    async def test_a_failed_pose_differs_from_an_unreachable_one(self):
        async def inverse_kinematics(**kwargs):
            pose = kwargs["inverse_kinematics_request"].tcp_poses[0]
            if pose.position[0] > 550.0:
                raise RuntimeError("bug in the request")
            return self._make_ik_response(None)

        mock_ik_api = AsyncMock()
        mock_ik_api.inverse_kinematics = inverse_kinematics

        results, _ = await self._run_batch(mock_ik_api, SAMPLE_POSES[:2])

        self.assertEqual(results[0].joint_configs, [])
        self.assertIsNone(results[0].error)
        self.assertEqual(results[1].joint_configs, [])
        self.assertIn("bug in the request", results[1].error)
        self.assertIsNot(results[0], results[1])

    async def test_a_failing_callback_keeps_the_computed_result(self):
        mock_ik_api = AsyncMock()
        mock_ik_api.inverse_kinematics.return_value = self._make_ik_response(
            [SAMPLE_JOINT_CONFIGS[0]]
        )

        def on_result(index, result):
            raise RuntimeError("widget destroyed")

        results, _ = await self._run_batch(
            mock_ik_api, SAMPLE_POSES[:1], on_result=on_result
        )

        self.assertEqual(results[0].joint_configs, [SAMPLE_JOINT_CONFIGS[0]])
        self.assertIsNone(results[0].error)

    async def test_a_batch_keeps_a_limited_number_of_requests_open(self):
        open_requests = 0
        most_open_requests = 0

        async def inverse_kinematics(**kwargs):
            nonlocal open_requests, most_open_requests
            open_requests += 1
            most_open_requests = max(most_open_requests, open_requests)
            await asyncio.sleep(0)
            open_requests -= 1
            return self._make_ik_response([SAMPLE_JOINT_CONFIGS[0]])

        mock_ik_api = AsyncMock()
        mock_ik_api.inverse_kinematics = inverse_kinematics

        results, _ = await self._run_batch(
            mock_ik_api, [SAMPLE_POSE] * (IK_BATCH_CONCURRENCY * 3)
        )

        self.assertEqual(len(results), IK_BATCH_CONCURRENCY * 3)
        self.assertEqual(most_open_requests, IK_BATCH_CONCURRENCY)

    async def test_a_batch_pins_the_stage_robot_it_was_given(self):
        mock_ik_api = AsyncMock()
        mock_ik_api.inverse_kinematics.return_value = self._make_ik_response(None)

        _, mock_fetch = await self._run_batch(
            mock_ik_api, SAMPLE_POSES[:1], motion_group_prim_path="/World/robot"
        )

        self.assertEqual(
            mock_fetch.call_args.kwargs["motion_group_prim_path"], "/World/robot"
        )


class TestIKResult(omni.kit.test.AsyncTestCase):
    async def test_ik_result_defaults(self):
        result = IKResult(joint_configs=[[1.0, 2.0, 3.0]])
        self.assertIsNone(result.error)
        self.assertEqual(len(result.joint_configs), 1)

    async def test_ik_result_with_error(self):
        result = IKResult(joint_configs=[], error="Pose unreachable")
        self.assertEqual(result.joint_configs, [])
        self.assertEqual(result.error, "Pose unreachable")
