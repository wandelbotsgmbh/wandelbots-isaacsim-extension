"""Unit tests for ExecutionService."""

from __future__ import annotations

import asyncio
import json
from collections.abc import Callable
from unittest.mock import AsyncMock, MagicMock, patch

import omni.kit.test
import wandelbots_api_client.v2.models as wb_v2_models
from websockets.exceptions import ConnectionClosedError, ConnectionClosedOK

from wandelbots.omni.tests.unit.test_fixtures import (
    SAMPLE_CELL,
    SAMPLE_CONTROLLER,
    SAMPLE_JOINT_CONFIGS,
    SAMPLE_MOTION_GROUP,
    SAMPLE_TCP_NAME,
    make_mock_api_configuration,
    make_mock_description,
)
from wandelbots.omni.ui.tool.command_routine_planner.service.execution_service import (
    ExecutionLifecycle,
    ExecutionService,
    ExecutionStoppedError,
    ExecutionTimeoutError,
    NotVirtualControllerError,
    execution_timeout_s,
)
from wandelbots_api_client.v2.models import VirtualController

_SERVICE_MODULE = (
    "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service"
)


class TestExecutionService(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.service = ExecutionService()
        self.api_config = make_mock_api_configuration()

    async def tearDown(self):
        pass

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service.fetch_motion_group_context"
    )
    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service.get_api_client_from_config"
    )
    async def test_forward_kinematics_returns_tcp_poses(
        self, mock_get_client, mock_fetch_ctx
    ):
        mock_client = AsyncMock()
        mock_get_client.return_value.__aenter__ = AsyncMock(return_value=mock_client)
        mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)

        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = None
        ctx.description = make_mock_description()
        mock_fetch_ctx.return_value = ctx

        expected_tcp_poses = [
            [500.0, 200.0, 300.0, 0.0, 3.14, 0.0],
            [600.0, 200.0, 300.0, 0.0, 3.14, 0.0],
        ]

        mock_fk_response = MagicMock()
        # FK response returns poses with position and orientation
        tcp_pose_1 = MagicMock()
        tcp_pose_1.position = [500.0, 200.0, 300.0]
        tcp_pose_1.orientation = [0.0, 3.14, 0.0]
        tcp_pose_2 = MagicMock()
        tcp_pose_2.position = [600.0, 200.0, 300.0]
        tcp_pose_2.orientation = [0.0, 3.14, 0.0]
        mock_fk_response.tcp_poses = [tcp_pose_1, tcp_pose_2]

        mock_kin_api = AsyncMock()
        mock_kin_api.forward_kinematics.return_value = mock_fk_response

        with patch(
            "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service.wb_v2.KinematicsApi",
            return_value=mock_kin_api,
        ):
            result = await self.service.forward_kinematics(
                self.api_config,
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                SAMPLE_JOINT_CONFIGS[:2],
                tcp_name=SAMPLE_TCP_NAME,
            )

        self.assertEqual(len(result), 2)
        self.assertEqual(result[0], expected_tcp_poses[0])
        self.assertEqual(result[1], expected_tcp_poses[1])

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service.fetch_motion_group_context"
    )
    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service.get_api_client_from_config"
    )
    async def test_move_to_start_completes_within_tolerance(
        self, mock_get_client, mock_fetch_ctx
    ):
        mock_client = AsyncMock()
        mock_get_client.return_value.__aenter__ = AsyncMock(return_value=mock_client)
        mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)

        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = None
        ctx.description = make_mock_description()
        mock_fetch_ctx.return_value = ctx

        # Mock state response showing robot already at target
        mock_mg_api = AsyncMock()
        state = MagicMock()
        state.joint_position = SAMPLE_JOINT_CONFIGS[0]
        mock_mg_api.get_current_motion_group_state.return_value = state

        # Mock planning API (won't be called if already at target)
        mock_plan_api = AsyncMock()

        with patch(
            "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service.wb_v2.MotionGroupApi",
            return_value=mock_mg_api,
        ):
            with patch(
                "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service.wb_v2.TrajectoryPlanningApi",
                return_value=mock_plan_api,
            ):
                await self.service.move_to_start(
                    self.api_config,
                    SAMPLE_CELL,
                    SAMPLE_CONTROLLER,
                    SAMPLE_MOTION_GROUP,
                    target_joint_position=SAMPLE_JOINT_CONFIGS[0],
                    tcp_name=SAMPLE_TCP_NAME,
                )

        # Already there: nothing is planned.
        mock_plan_api.plan_trajectory.assert_not_called()

    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service.fetch_motion_group_context"
    )
    @patch(
        "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service.get_api_client_from_config"
    )
    async def test_move_to_start_respects_stop_event(
        self, mock_get_client, mock_fetch_ctx
    ):
        mock_client = AsyncMock()
        mock_get_client.return_value.__aenter__ = AsyncMock(return_value=mock_client)
        mock_get_client.return_value.__aexit__ = AsyncMock(return_value=False)

        ctx = MagicMock()
        ctx.model_name = "UR10e"
        ctx.tcp_offset = None
        ctx.mounting = None
        ctx.description = make_mock_description()
        mock_fetch_ctx.return_value = ctx

        # State shows robot far from target
        mock_mg_api = AsyncMock()
        state = MagicMock()
        state.joint_position = [5.0, 5.0, 5.0, 5.0, 5.0, 5.0]
        mock_mg_api.get_current_motion_group_state.return_value = state

        # Mock the planning API to return a valid response
        mock_plan_response = AsyncMock()
        mock_plan_response.status = 200
        mock_plan_response.json = AsyncMock(
            return_value={
                "response": {
                    "joint_positions": [SAMPLE_JOINT_CONFIGS[0]],
                    "locations": [0.0, 1.0],
                    "times": [0.0, 1.0],
                }
            }
        )
        mock_plan_api = AsyncMock()
        mock_plan_api.plan_trajectory_without_preload_content.return_value = (
            mock_plan_response
        )

        stop_event = asyncio.Event()
        stop_event.set()  # Already signaled

        with patch(
            "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service.wb_v2.MotionGroupApi",
            return_value=mock_mg_api,
        ):
            with patch(
                "wandelbots.omni.ui.tool.command_routine_planner.service.execution_service.wb_v2.TrajectoryPlanningApi",
                return_value=mock_plan_api,
            ):
                # move_to_start plans first, then sees the stop.
                with self.assertRaises(ExecutionStoppedError):
                    await self.service.move_to_start(
                        self.api_config,
                        SAMPLE_CELL,
                        SAMPLE_CONTROLLER,
                        SAMPLE_MOTION_GROUP,
                        target_joint_position=SAMPLE_JOINT_CONFIGS[0],
                        stop_event=stop_event,
                    )

        # The controller's cycle time, not a hard-coded one.
        request = (
            mock_plan_api.plan_trajectory_without_preload_content.call_args.kwargs[
                "plan_trajectory_request"
            ]
        )
        self.assertEqual(request.motion_group_setup.cycle_time, 4)

    async def test_move_to_start_rejects_a_target_of_another_joint_count(self):
        mock_mg_api = AsyncMock()
        mock_mg_api.get_current_motion_group_state.return_value = MagicMock(
            joint_position=SAMPLE_JOINT_CONFIGS[0]
        )
        with (
            patch(f"{_SERVICE_MODULE}.get_api_client_from_config") as get_client,
            patch(f"{_SERVICE_MODULE}.wb_v2.MotionGroupApi", return_value=mock_mg_api),
            patch(f"{_SERVICE_MODULE}.fetch_motion_group_context") as fetch_context,
        ):
            get_client.return_value.__aenter__ = AsyncMock(return_value=object())
            get_client.return_value.__aexit__ = AsyncMock(return_value=False)
            with self.assertRaises(ValueError):
                await self.service.move_to_start(
                    self.api_config,
                    SAMPLE_CELL,
                    SAMPLE_CONTROLLER,
                    SAMPLE_MOTION_GROUP,
                    target_joint_position=SAMPLE_JOINT_CONFIGS[0][:-1],
                )

        fetch_context.assert_not_called()


class TestPlacingTheRobot(omni.kit.test.AsyncTestCase):
    """Only a virtual robot is placed; a real controller is never switched."""

    async def _place_on(
        self,
        configuration,
        controller_api: AsyncMock,
        virtual_controller_api: AsyncMock | None = None,
    ) -> None:
        controller_api.get_robot_controller.return_value = MagicMock(
            configuration=MagicMock(actual_instance=configuration)
        )
        controller_api.get_current_robot_controller_state.return_value = MagicMock(
            mode="MODE_CONTROL"
        )
        with (
            patch(f"{_SERVICE_MODULE}.get_api_client_from_config") as get_client,
            patch(
                f"{_SERVICE_MODULE}.wb_v2.ControllerApi", return_value=controller_api
            ),
            patch(
                f"{_SERVICE_MODULE}.wb_v2.VirtualControllerApi",
                return_value=virtual_controller_api or AsyncMock(),
            ),
        ):
            get_client.return_value.__aenter__ = AsyncMock(return_value=object())
            get_client.return_value.__aexit__ = AsyncMock(return_value=False)
            await ExecutionService().set_virtual_joint_position(
                make_mock_api_configuration(),
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                SAMPLE_JOINT_CONFIGS[0],
            )

    async def test_a_real_controller_is_neither_switched_nor_placed(self):
        controller_api = AsyncMock()

        with self.assertRaises(NotVirtualControllerError):
            await self._place_on(object(), controller_api)

        controller_api.set_default_mode.assert_not_called()

    async def test_a_virtual_controller_is_switched_and_placed(self):
        controller_api = AsyncMock()
        virtual_controller_api = AsyncMock()

        await self._place_on(
            MagicMock(spec=VirtualController), controller_api, virtual_controller_api
        )

        controller_api.set_default_mode.assert_awaited_once()
        virtual_controller_api.set_motion_group_state.assert_awaited_once_with(
            cell=SAMPLE_CELL,
            controller=SAMPLE_CONTROLLER,
            motion_group=SAMPLE_MOTION_GROUP,
            motion_group_joints=wb_v2_models.MotionGroupJoints(
                positions=SAMPLE_JOINT_CONFIGS[0]
            ),
        )


_ACKNOWLEDGED = json.dumps({"result": {}})


class _FakeWebSocket:
    """Gives the queued replies in order, then waits until it is cancelled."""

    def __init__(
        self,
        replies: list[str | BaseException] | None = None,
        on_send: Callable[[str], None] | None = None,
    ) -> None:
        self.on_send = on_send
        self.sent: list[str] = []
        self.closed = False
        self.close_timeout: float | None = None
        self._replies: asyncio.Queue = asyncio.Queue()
        for reply in replies or []:
            self._replies.put_nowait(reply)

    async def send(self, message: str) -> None:
        self.sent.append(message)
        if self.on_send:
            self.on_send(message)

    async def recv(self) -> str:
        reply = await self._replies.get()
        if isinstance(reply, BaseException):
            raise reply
        return reply

    async def close(self) -> None:
        self.closed = True

    def sent_types(self) -> list[str]:
        return [json.loads(message)["message_type"] for message in self.sent]


class TestExecutingATrajectory(omni.kit.test.AsyncTestCase):
    """execute_trajectory against fake sockets: the execution socket first
    acknowledges the initialize and the start request."""

    def _trajectory(self) -> wb_v2_models.JointTrajectory:
        return wb_v2_models.JointTrajectory(
            joint_positions=[SAMPLE_JOINT_CONFIGS[0], SAMPLE_JOINT_CONFIGS[1]],
            times=[0.0, 1.0],
            locations=[0.0, 1.0],
        )

    async def _execute(
        self,
        execution_replies: list[str | BaseException],
        trajectory: wb_v2_models.JointTrajectory | None = None,
        on_send: Callable[[str], None] | None = None,
        **kwargs,
    ) -> tuple[_FakeWebSocket, _FakeWebSocket]:
        state_socket = _FakeWebSocket()
        execution_socket = _FakeWebSocket(execution_replies, on_send)
        connect = AsyncMock(side_effect=[state_socket, execution_socket])
        try:
            with patch(f"{_SERVICE_MODULE}.websockets.connect", connect):
                await ExecutionService().execute_trajectory(
                    make_mock_api_configuration(),
                    SAMPLE_CELL,
                    SAMPLE_CONTROLLER,
                    SAMPLE_MOTION_GROUP,
                    trajectory or self._trajectory(),
                    **kwargs,
                )
        finally:
            self.state_socket = state_socket
            self.execution_socket = execution_socket
        return state_socket, execution_socket

    async def test_a_closed_execution_socket_ends_the_run_and_both_close(self):
        closed = ConnectionClosedOK(None, None)

        state_socket, execution_socket = await self._execute(
            [_ACKNOWLEDGED, _ACKNOWLEDGED, closed], patch_start=False
        )

        self.assertEqual(
            execution_socket.sent_types(),
            ["InitializeMovementRequest", "StartMovementRequest"],
        )
        self.assertTrue(state_socket.closed)
        self.assertTrue(execution_socket.closed)

    async def test_a_stop_pauses_the_robot_and_raises_a_stop(self):
        stop_event = asyncio.Event()

        def stop_once_started(message: str) -> None:
            if "StartMovementRequest" in message:
                stop_event.set()

        with self.assertRaises(ExecutionStoppedError):
            await self._execute(
                [_ACKNOWLEDGED, _ACKNOWLEDGED],
                on_send=stop_once_started,
                patch_start=False,
                lifecycle=ExecutionLifecycle(stop_event=stop_event),
            )

        self.assertEqual(
            self.execution_socket.sent_types(),
            [
                "InitializeMovementRequest",
                "StartMovementRequest",
                "PauseMovementRequest",
            ],
        )
        self.assertTrue(self.state_socket.closed)
        self.assertTrue(self.execution_socket.closed)

    async def test_a_stop_before_the_start_closes_the_state_stream(self):
        stop_event = asyncio.Event()
        stop_event.set()

        with self.assertRaises(ExecutionStoppedError):
            await self._execute(
                [],
                patch_start=False,
                lifecycle=ExecutionLifecycle(stop_event=stop_event),
            )

        self.assertTrue(self.state_socket.closed)
        self.assertEqual(self.execution_socket.sent, [])

    async def test_a_run_that_does_not_end_in_time_stops_the_robot_and_raises(self):
        with patch(f"{_SERVICE_MODULE}.execution_timeout_s", return_value=0.0):
            with self.assertRaises(ExecutionTimeoutError):
                await self._execute([_ACKNOWLEDGED, _ACKNOWLEDGED], patch_start=False)

        self.assertEqual(self.execution_socket.sent_types()[-1], "PauseMovementRequest")
        self.assertTrue(self.state_socket.closed)
        self.assertTrue(self.execution_socket.closed)

    async def test_a_failed_initialize_closes_both_sockets(self):
        dropped = ConnectionClosedError(None, None)

        with self.assertRaises(ConnectionClosedError):
            await self._execute([dropped], patch_start=False)

        self.assertTrue(self.state_socket.closed)
        self.assertTrue(self.execution_socket.closed)

    async def test_an_empty_trajectory_is_rejected_before_connecting(self):
        empty = wb_v2_models.JointTrajectory(joint_positions=[], times=[], locations=[])

        with self.assertRaises(ValueError):
            await self._execute([], trajectory=empty)

        self.assertEqual(self.execution_socket.sent, [])

    async def _execute_with_start_patch(
        self, configuration, trajectory: wb_v2_models.JointTrajectory
    ) -> AsyncMock:
        """Runs *trajectory* with patch_start on a controller of the given
        configuration; returns the virtual controller API mock."""
        controller_api = AsyncMock()
        controller_api.get_robot_controller.return_value = MagicMock(
            configuration=MagicMock(actual_instance=configuration)
        )
        virtual_controller_api = AsyncMock()
        motion_group_api = AsyncMock()
        motion_group_api.get_current_motion_group_state.return_value = MagicMock(
            joint_position=SAMPLE_JOINT_CONFIGS[2]
        )
        closed = ConnectionClosedOK(None, None)
        with (
            patch(f"{_SERVICE_MODULE}.get_api_client_from_config") as get_client,
            patch(
                f"{_SERVICE_MODULE}.wb_v2.ControllerApi", return_value=controller_api
            ),
            patch(
                f"{_SERVICE_MODULE}.wb_v2.VirtualControllerApi",
                return_value=virtual_controller_api,
            ),
            patch(
                f"{_SERVICE_MODULE}.wb_v2.MotionGroupApi",
                return_value=motion_group_api,
            ),
        ):
            get_client.return_value.__aenter__ = AsyncMock(return_value=object())
            get_client.return_value.__aexit__ = AsyncMock(return_value=False)
            await self._execute(
                [_ACKNOWLEDGED, _ACKNOWLEDGED, closed], trajectory=trajectory
            )
        return virtual_controller_api

    def _initialized_start(self) -> list[float]:
        initialize = json.loads(self.execution_socket.sent[0])
        return initialize["trajectory"]["data"]["joint_positions"][0]

    async def test_a_virtual_robot_starts_where_it_stands_after_placing(self):
        trajectory = self._trajectory()

        virtual_controller_api = await self._execute_with_start_patch(
            MagicMock(spec=VirtualController), trajectory
        )

        virtual_controller_api.set_motion_group_state.assert_awaited_once()
        self.assertEqual(self._initialized_start(), SAMPLE_JOINT_CONFIGS[2])
        # The caller's trajectory is left as planned.
        self.assertEqual(trajectory.joint_positions[0], SAMPLE_JOINT_CONFIGS[0])

    async def test_a_real_robot_is_neither_placed_nor_patched(self):
        virtual_controller_api = await self._execute_with_start_patch(
            object(), self._trajectory()
        )

        virtual_controller_api.set_motion_group_state.assert_not_called()
        self.assertEqual(self._initialized_start(), SAMPLE_JOINT_CONFIGS[0])


class TestExecutionTimeout(omni.kit.test.AsyncTestCase):
    async def test_the_timeout_is_the_duration_with_a_margin(self):
        trajectory = wb_v2_models.JointTrajectory(
            joint_positions=[[0.0]] * 2, times=[0.0, 20.0], locations=[0.0, 1.0]
        )

        self.assertAlmostEqual(execution_timeout_s(trajectory), 30.0)

    async def test_a_short_trajectory_still_gets_the_minimum(self):
        trajectory = wb_v2_models.JointTrajectory(
            joint_positions=[[0.0]] * 2, times=[0.0, 1.0], locations=[0.0, 1.0]
        )

        self.assertAlmostEqual(execution_timeout_s(trajectory), 10.0)


class TestSelectingTheVirtualTcp(omni.kit.test.AsyncTestCase):
    async def test_the_tcp_is_selected_on_the_motion_group(self):
        virtual_controller_api = AsyncMock()

        with (
            patch(f"{_SERVICE_MODULE}.get_api_client_from_config") as get_client,
            patch(
                f"{_SERVICE_MODULE}.wb_v2.VirtualControllerApi",
                return_value=virtual_controller_api,
            ),
        ):
            get_client.return_value.__aenter__ = AsyncMock(return_value=object())
            get_client.return_value.__aexit__ = AsyncMock(return_value=False)
            await ExecutionService().select_virtual_tcp(
                make_mock_api_configuration(),
                SAMPLE_CELL,
                SAMPLE_CONTROLLER,
                SAMPLE_MOTION_GROUP,
                "Flange",
            )

        virtual_controller_api.select_virtual_controller_tcp.assert_awaited_once_with(
            cell=SAMPLE_CELL,
            controller=SAMPLE_CONTROLLER,
            motion_group=SAMPLE_MOTION_GROUP,
            tcp="Flange",
        )
