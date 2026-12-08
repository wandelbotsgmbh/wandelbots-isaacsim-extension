"""Execution service: WebSocket trajectory execution, FK, and move-to-start."""

from __future__ import annotations

import asyncio
import json
import time
from collections.abc import AsyncIterator, Awaitable, Callable
from contextlib import asynccontextmanager
from dataclasses import dataclass, field

import carb
import omni.kit.app
import websockets
from websockets.exceptions import ConnectionClosed, WebSocketException
import wandelbots_api_client.v2 as wb_v2
import wandelbots_api_client.v2.models as wb_v2_models

from wandelbots.omni.core.networks.reconnecting_websocket import _to_header_params
from wandelbots.omni.core.payload import payload_store
from wandelbots.omni.utils.api import (
    ApiConfiguration,
    get_api_client_from_config,
    get_base_headers,
)

from wandelbots.omni.core.planning_setup import (
    REQUEST_TIMEOUT,
    MotionGroupContext,
    build_motion_group_setup,
    fetch_motion_group_context,
)

_INIT_MAX_RETRIES = 3
_INIT_RETRY_DELAY_S = 0.5  # Doubled on each retry.
_SERVER_CANCEL_MARKER = "Cancelled on the server side"
_STATE_STREAM_RESPONSE_RATE_MS = 250
_OPEN_TIMEOUT_S = 10
_CLOSE_TIMEOUT_S = 0.5
_RESPONSE_TIMEOUT_S = 30.0
# A trajectory without times has no known duration; this still ends a run
# that never reports its end.
_FALLBACK_DURATION_S = 300.0
_TIMEOUT_MARGIN_FACTOR = 1.5
_MIN_EXECUTION_TIMEOUT_S = 10.0
# Share of the trajectory after which a vanished location counts as arrival.
_COMPLETION_LOCATION_FRACTION = 0.95
# Largest joint gap at which the robot already stands at the start, about
# 0.57 degrees.
_AT_TARGET_TOLERANCE = 0.01

_START_MESSAGE = wb_v2_models.StartMovementRequest(
    message_type="StartMovementRequest"
).to_json()
_PAUSE_MESSAGE = wb_v2_models.PauseMovementRequest(
    message_type="PauseMovementRequest"
).to_json()


@dataclass
class ExecutionCallbacks:
    """Callbacks invoked during trajectory execution."""

    on_location: Callable[[float, float], None] | None = None
    on_progress: Callable[[float], None] | None = None
    on_joint_position: Callable[[list[float]], None] | None = None


@dataclass
class ExecutionLifecycle:
    """Pause / resume / stop events and acknowledgement callbacks."""

    pause_event: asyncio.Event | None = None
    resume_event: asyncio.Event | None = None
    stop_event: asyncio.Event | None = None
    on_paused: Callable[[], None] | None = None
    on_resumed: Callable[[], None] | None = None


@dataclass
class _CompletionState:
    """Mutable state tracked across frames while awaiting completion."""

    # perf_counter time; moved on by every pause, which does not count.
    deadline: float
    last_location: float | None = None
    paused: bool = False
    paused_at: float = 0.0
    # Always live: it is restarted after every receive, never cleared.
    execution_recv_task: asyncio.Task = field(repr=False, kw_only=True)
    state_recv_task: asyncio.Task | None = field(default=None, repr=False)


class NotVirtualControllerError(RuntimeError):
    """A placement was asked of a real controller."""


class ExecutionStoppedError(Exception):
    """The stop event ended the execution. A cancel of the task stays
    asyncio.CancelledError."""


class ExecutionTimeoutError(RuntimeError):
    """The trajectory did not end in time; the robot was asked to stop."""


async def _is_virtual(
    controller_api: wb_v2.ControllerApi, cell: str, controller: str
) -> bool:
    robot_controller = await controller_api.get_robot_controller(
        cell=cell, controller=controller
    )
    return isinstance(
        robot_controller.configuration.actual_instance,
        wb_v2_models.VirtualController,
    )


class ExecutionService:
    """Trajectory execution and forward kinematics operations."""

    async def forward_kinematics(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
        joint_positions: list[list[float]],
        tcp_name: str | None = None,
        mounting: bool = False,
        motion_group_prim_path: str | None = None,
    ) -> list[list[float]]:
        """Compute FK for a list of joint positions, returning TCP poses as [x,y,z,rx,ry,rz].

        The poses are in the robot's base frame, where the trajectory curve is
        anchored; with *mounting* they are in the world, where poses stand.
        """
        async with get_api_client_from_config(api_configuration) as api_client:
            context = await fetch_motion_group_context(
                api_client,
                cell=cell,
                controller=controller,
                motion_group=motion_group,
                tcp_name=tcp_name,
                motion_group_prim_path=motion_group_prim_path,
            )

            kinematics_api = wb_v2.KinematicsApi(api_client)
            response = await kinematics_api.forward_kinematics(
                cell=cell,
                forward_kinematics_request=wb_v2_models.ForwardKinematicsRequest(
                    motion_group_model=context.model_name,
                    joint_positions=joint_positions,
                    tcp_offset=context.tcp_offset,
                    mounting=context.mounting if mounting else None,
                ),
                _request_timeout=REQUEST_TIMEOUT,
            )
            poses = []
            for tcp_pose in response.tcp_poses:
                position = tcp_pose.position if tcp_pose.position else [0, 0, 0]
                orientation = (
                    tcp_pose.orientation if tcp_pose.orientation else [0, 0, 0]
                )
                poses.append(list(position) + list(orientation))
            return poses

    async def set_virtual_joint_position(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
        joint_position: list[float],
    ) -> None:
        """Teleport the virtual robot to a joint position without executing motion.

        Switches the controller to MONITOR mode if needed, then sets the motion
        group state directly via the virtual controller. This is the same
        mechanism used to place the robot at the start pose before execution.
        """
        carb.log_info(f"Set virtual joint position: target={joint_position}")
        async with self.virtual_robot_placer(
            api_configuration, cell, controller, motion_group
        ) as place:
            await place(joint_position)

    @asynccontextmanager
    async def virtual_robot_placer(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
    ) -> AsyncIterator[Callable[[list[float]], Awaitable[None]]]:
        """Yields a function that places the virtual robot at joint positions.

        The client and the switch to MONITOR mode are set up once, so a series of
        placements, such as a slider being dragged, costs one request each.
        """
        async with get_api_client_from_config(api_configuration) as api_client:
            controller_api = wb_v2.ControllerApi(api_client)
            # Checked before the mode switch: a real controller is never touched.
            if not await _is_virtual(controller_api, cell, controller):
                raise NotVirtualControllerError(
                    f"'{controller}' is a real controller; only a virtual robot is "
                    "placed."
                )
            state = await controller_api.get_current_robot_controller_state(
                cell=cell,
                controller=controller,
            )
            if state.mode != wb_v2_models.RobotSystemMode.MODE_MONITOR:
                carb.log_info(
                    f"Controller in {state.mode}, switching to monitor before teleport"
                )
                await controller_api.set_default_mode(
                    cell=cell,
                    controller=controller,
                    mode=wb_v2_models.SettableRobotSystemMode.MODE_MONITOR,
                )
            virtual_controller_api = wb_v2.VirtualControllerApi(api_client)

            async def place(joint_position: list[float]) -> None:
                await virtual_controller_api.set_motion_group_state(
                    cell=cell,
                    controller=controller,
                    motion_group=motion_group,
                    motion_group_joints=wb_v2_models.MotionGroupJoints(
                        positions=joint_position
                    ),
                )

            yield place

    async def is_virtual_controller(
        self, api_configuration: ApiConfiguration, cell: str, controller: str
    ) -> bool:
        """Only a virtual controller can be placed with set_virtual_joint_position."""
        async with get_api_client_from_config(api_configuration) as api_client:
            return await _is_virtual(wb_v2.ControllerApi(api_client), cell, controller)

    async def current_tcp(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
    ) -> str | None:
        async with get_api_client_from_config(api_configuration) as api_client:
            state = await wb_v2.MotionGroupApi(
                api_client
            ).get_current_motion_group_state(
                cell=cell, controller=controller, motion_group=motion_group
            )
            return state.tcp

    async def select_virtual_tcp(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
        tcp: str,
    ) -> None:
        """Make *tcp* the current TCP of the virtual robot without restarting it. A
        flange payload named like the TCP becomes the current payload as well."""
        async with get_api_client_from_config(api_configuration) as api_client:
            await wb_v2.VirtualControllerApi(api_client).select_virtual_controller_tcp(
                cell=cell, controller=controller, motion_group=motion_group, tcp=tcp
            )

    async def load_payload(
        self, api_configuration: ApiConfiguration, cell: str, name: str
    ) -> wb_v2_models.Payload:
        """The stored payload by name; raises payload_store.STORE_ERRORS."""
        async with get_api_client_from_config(api_configuration) as api_client:
            return await payload_store.load_payload(
                wb_v2.StoreObjectApi(api_client), cell, name
            )

    async def move_to_start(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
        target_joint_position: list[float],
        tcp_name: str | None = None,
        payload: wb_v2_models.Payload | None = None,
        stop_event: asyncio.Event | None = None,
        motion_group_prim_path: str | None = None,
    ) -> None:
        """Plan and execute a PTP move to the target joint position.

        The payload is the one the trajectory starts with, so the approach is
        time-scaled for the same load as the first segment. The move uses the
        robot's auto limits and the controller's cycle time.
        """
        carb.log_info(f"Move to start: target={target_joint_position}")

        async with get_api_client_from_config(api_configuration) as api_client:
            current_joints = await _current_joint_position(
                api_client, cell, controller, motion_group
            )
            carb.log_info(f"Move to start: current={current_joints}")
            joint_gap = _largest_joint_gap(current_joints, target_joint_position)
            if joint_gap < _AT_TARGET_TOLERANCE:
                carb.log_info(
                    f"Move to start: already at target (gap={joint_gap:.6f}), skipping."
                )
                return

            context = await fetch_motion_group_context(
                api_client,
                cell=cell,
                controller=controller,
                motion_group=motion_group,
                tcp_name=tcp_name,
                motion_group_prim_path=motion_group_prim_path,
            )
            move_trajectory = await _plan_joint_move(
                api_client,
                cell,
                context,
                current_joints,
                target_joint_position,
                payload,
            )

        if stop_event and stop_event.is_set():
            raise ExecutionStoppedError("Stopped before move-to-start execution")

        await self.execute_trajectory(
            api_configuration=api_configuration,
            cell=cell,
            controller=controller,
            motion_group=motion_group,
            joint_trajectory=move_trajectory,
            tcp_name=tcp_name,
            lifecycle=ExecutionLifecycle(stop_event=stop_event),
        )
        carb.log_info("Move to start completed")

    async def execute_trajectory(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
        joint_trajectory: wb_v2_models.JointTrajectory,
        tcp_name: str | None = None,
        callbacks: ExecutionCallbacks | None = None,
        lifecycle: ExecutionLifecycle | None = None,
        patch_start: bool = True,
    ) -> None:
        """Execute a planned trajectory on the robot via websocket.

        *callbacks* -- optional progress / location / joint-position reporters.
        *lifecycle* -- optional pause / resume / stop events and acknowledgement
          callbacks.
        *patch_start* -- if True (default) and the controller is virtual, place
          the robot at the first waypoint and start the trajectory from where it
          then stands. The caller's trajectory is never changed.

        Raises ExecutionStoppedError when the stop event ends the run, and
        ExecutionTimeoutError when the run does not end in time.
        """
        if not joint_trajectory.joint_positions:
            raise ValueError("The trajectory has no joint positions to execute.")
        callbacks = callbacks or ExecutionCallbacks()
        lifecycle = lifecycle or ExecutionLifecycle()

        if patch_start:
            joint_trajectory = await self._patch_trajectory_start(
                api_configuration, cell, controller, motion_group, joint_trajectory
            )

        websocket_kwargs = _to_header_params(
            get_base_headers(api_configuration.access_token)
        )
        state_stream_ws = await _connect_state_stream(
            api_configuration, cell, controller, motion_group, websocket_kwargs
        )
        try:
            execution_ws = await self._connect_and_init(
                _execution_url(api_configuration, cell, controller),
                websocket_kwargs,
                _initialize_message(joint_trajectory, motion_group, tcp_name),
                lifecycle.stop_event,
            )
        except BaseException:
            # BaseException, so a stop or a task cancel during init closes it too.
            await _close_websocket(state_stream_ws, "state-stream")
            raise
        carb.log_verbose("Execution WS connected and initialised.")

        try:
            await execution_ws.send(_START_MESSAGE)
            await _receive_response(execution_ws, "StartMovement")
            execution_start_time = time.perf_counter()
            timeout_s = execution_timeout_s(joint_trajectory)
            carb.log_info(f"Execution timeout: {timeout_s:.1f}s")
            try:
                await self._await_completion(
                    execution_ws=execution_ws,
                    state_stream_ws=state_stream_ws,
                    timeout_s=timeout_s,
                    total_location=_total_location(joint_trajectory),
                    callbacks=callbacks,
                    lifecycle=lifecycle,
                )
            except ExecutionStoppedError:
                duration = time.perf_counter() - execution_start_time
                carb.log_info(f"Execution stopped after {duration:.2f}s")
                raise
        finally:
            await _close_websocket(execution_ws, "execution")
            await _close_websocket(state_stream_ws, "state-stream")

        duration = time.perf_counter() - execution_start_time
        carb.log_info(f"Execution completed in {duration:.2f}s")

    async def _patch_trajectory_start(
        self,
        api_configuration: ApiConfiguration,
        cell: str,
        controller: str,
        motion_group: str,
        joint_trajectory: wb_v2_models.JointTrajectory,
    ) -> wb_v2_models.JointTrajectory:
        """A copy of the trajectory that starts where the virtual robot stands
        after it was placed on the first waypoint.

        A real controller is neither placed nor patched: it can only be moved by
        motion, and NOVA checks the start of the trajectory itself.
        """
        async with get_api_client_from_config(api_configuration) as api_client:
            if not await _is_virtual(wb_v2.ControllerApi(api_client), cell, controller):
                carb.log_info("Real controller: the trajectory start is not patched.")
                return joint_trajectory
            await wb_v2.VirtualControllerApi(api_client).set_motion_group_state(
                cell=cell,
                controller=controller,
                motion_group=motion_group,
                motion_group_joints=wb_v2_models.MotionGroupJoints(
                    positions=joint_trajectory.joint_positions[0]
                ),
            )
            actual_joints = await _current_joint_position(
                api_client, cell, controller, motion_group
            )
        carb.log_info(
            f"Patching trajectory start: "
            f"planned={joint_trajectory.joint_positions[0]}, "
            f"actual={actual_joints}"
        )
        return joint_trajectory.model_copy(
            update={
                "joint_positions": [
                    actual_joints,
                    *joint_trajectory.joint_positions[1:],
                ]
            }
        )

    async def _await_completion(
        self,
        execution_ws: websockets.ClientConnection,
        state_stream_ws: websockets.ClientConnection,
        timeout_s: float,
        total_location: float,
        callbacks: ExecutionCallbacks,
        lifecycle: ExecutionLifecycle,
    ) -> None:
        """Poll both websockets each Kit frame until the trajectory ends.

        Completion signals (checked in order of authority):
        1. State-stream: location field disappears after being present.
        2. State-stream: END_OF_TRAJECTORY kind.
        3. Execution WS: ConnectionClosed.
        4. Execution WS: server-cancel marker string.

        Time spent paused does not count against *timeout_s*.
        """
        completion = _CompletionState(
            deadline=time.perf_counter() + timeout_s,
            execution_recv_task=asyncio.ensure_future(execution_ws.recv()),
            state_recv_task=asyncio.ensure_future(state_stream_ws.recv()),
        )
        carb.log_verbose("Awaiting trajectory completion...")
        try:
            while True:
                if _is_set(lifecycle.stop_event):
                    await _request_pause(execution_ws, completion)
                    raise ExecutionStoppedError("Execution stopped by user")
                if not completion.paused and _is_set(lifecycle.pause_event):
                    await _pause(execution_ws, completion, lifecycle)
                if completion.paused:
                    if not _is_set(lifecycle.resume_event):
                        await omni.kit.app.get_app().next_update_async()
                        continue
                    await _resume(execution_ws, completion, lifecycle)
                if time.perf_counter() >= completion.deadline:
                    await _request_pause(execution_ws, completion)
                    raise ExecutionTimeoutError(
                        f"The trajectory did not end within {timeout_s:.1f}s; "
                        "the robot was asked to stop."
                    )
                if _execution_ended(execution_ws, completion):
                    return
                if _state_stream_ended(
                    state_stream_ws, completion, total_location, callbacks
                ):
                    return
                await omni.kit.app.get_app().next_update_async()
        finally:
            await _cancel_and_drain(completion.execution_recv_task)
            if completion.state_recv_task is not None:
                await _cancel_and_drain(completion.state_recv_task)

    async def _connect_and_init(
        self,
        websocket_url: str,
        websocket_kwargs: dict,
        initialize_message: str,
        stop_event: asyncio.Event | None,
    ) -> websockets.ClientConnection:
        """Connect and send InitializeMovementRequest, retrying while the
        controller has not released control yet. The socket is closed on every
        failure, a cancel included."""
        delay_s = _INIT_RETRY_DELAY_S
        for attempt in range(_INIT_MAX_RETRIES):
            if stop_event and stop_event.is_set():
                raise ExecutionStoppedError("Stopped before movement started")
            websocket = await websockets.connect(
                websocket_url, open_timeout=_OPEN_TIMEOUT_S, **websocket_kwargs
            )
            try:
                await websocket.send(initialize_message)
                await _receive_response(websocket, "InitializeMovement")
            except RuntimeError as exc:
                await _close_websocket(websocket, "execution")
                last_attempt = attempt >= _INIT_MAX_RETRIES - 1
                if "Failed to claim control" not in str(exc) or last_attempt:
                    raise
                carb.log_info(
                    f"InitializeMovement attempt {attempt + 1}/{_INIT_MAX_RETRIES} "
                    f"failed (control not released yet), retrying in {delay_s:.1f}s..."
                )
                await asyncio.sleep(delay_s)
                delay_s *= 2
                continue
            except BaseException:
                await _close_websocket(websocket, "execution")
                raise
            return websocket
        # Only reached when _INIT_MAX_RETRIES is 0.
        raise RuntimeError("InitializeMovement was never attempted")


def execution_timeout_s(joint_trajectory: wb_v2_models.JointTrajectory) -> float:
    """Seconds to wait for a trajectory to end: its duration with a margin."""
    duration_s = _FALLBACK_DURATION_S
    times = joint_trajectory.times
    if times and len(times) >= 2:
        duration_s = times[-1] - times[0]
    return max(duration_s * _TIMEOUT_MARGIN_FACTOR, _MIN_EXECUTION_TIMEOUT_S)


def _largest_joint_gap(current: list[float], target: list[float]) -> float:
    if not target or len(current) != len(target):
        raise ValueError(
            f"The target has {len(target)} joint values, the robot has {len(current)}."
        )
    return max(abs(now - wanted) for now, wanted in zip(current, target))


async def _current_joint_position(
    api_client: wb_v2.ApiClient, cell: str, controller: str, motion_group: str
) -> list[float]:
    state = await wb_v2.MotionGroupApi(api_client).get_current_motion_group_state(
        cell=cell,
        controller=controller,
        motion_group=motion_group,
    )
    return list(state.joint_position)


async def _plan_joint_move(
    api_client: wb_v2.ApiClient,
    cell: str,
    context: MotionGroupContext,
    start_joint_position: list[float],
    target_joint_position: list[float],
    payload: wb_v2_models.Payload | None,
) -> wb_v2_models.JointTrajectory:
    motion_command = wb_v2_models.MotionCommand(
        path=wb_v2_models.MotionCommandPath(
            wb_v2_models.PathJointPTP(
                target_joint_position=target_joint_position,
                path_definition_name="PathJointPTP",
            )
        )
    )
    request = wb_v2_models.PlanTrajectoryRequest(
        start_joint_position=start_joint_position,
        motion_commands=[motion_command],
        motion_group_setup=build_motion_group_setup(
            context.description,
            context.tcp_offset,
            payload=payload,
            mounting=context.mounting,
        ),
    )
    response = await wb_v2.TrajectoryPlanningApi(
        api_client
    ).plan_trajectory_without_preload_content(
        cell=cell,
        plan_trajectory_request=request,
    )
    data = await response.json()
    if response.status != 200 or "error_feedback" in data.get("response", {}):
        error = data.get("response", {}).get("error_feedback", data)
        raise RuntimeError(f"Failed to plan move-to-start: {error}")

    move_trajectory = wb_v2_models.JointTrajectory.from_dict(data["response"])
    if move_trajectory is None:
        raise RuntimeError(f"Move-to-start response held no joint trajectory: {data}")
    carb.log_info(
        f"Move to start planned: {len(move_trajectory.joint_positions)} waypoints"
    )
    return move_trajectory


def _execution_url(
    api_configuration: ApiConfiguration, cell: str, controller: str
) -> str:
    return (
        f"{api_configuration.base_url_websocket}/cells/{cell}"
        f"/controllers/{controller}/execution/trajectory"
    )


async def _connect_state_stream(
    api_configuration: ApiConfiguration,
    cell: str,
    controller: str,
    motion_group: str,
    websocket_kwargs: dict,
) -> websockets.ClientConnection:
    state_stream_url = (
        f"{api_configuration.base_url_websocket}/cells/{cell}"
        f"/controllers/{controller}/motion-groups/{motion_group}"
        f"/state-stream?response_rate={_STATE_STREAM_RESPONSE_RATE_MS}"
    )
    carb.log_verbose(f"Connecting state-stream WS: {state_stream_url}")
    return await websockets.connect(
        state_stream_url,
        open_timeout=_OPEN_TIMEOUT_S,
        ping_interval=30,
        ping_timeout=60,
        **websocket_kwargs,
    )


def _initialize_message(
    joint_trajectory: wb_v2_models.JointTrajectory,
    motion_group: str,
    tcp_name: str | None,
) -> str:
    return wb_v2_models.InitializeMovementRequest(
        message_type="InitializeMovementRequest",
        trajectory=wb_v2_models.InitializeMovementRequestTrajectory(
            wb_v2_models.TrajectoryData(
                message_type="TrajectoryData",
                data=joint_trajectory,
                motion_group=motion_group,
                tcp=tcp_name,
            )
        ),
    ).to_json()


def _total_location(joint_trajectory: wb_v2_models.JointTrajectory) -> float:
    # locations[-1] is ground truth for the location range (0 -> n).
    if not joint_trajectory.locations:
        return 1
    return max(joint_trajectory.locations[-1], 1)


async def _close_websocket(websocket: websockets.ClientConnection, label: str) -> None:
    websocket.close_timeout = _CLOSE_TIMEOUT_S
    try:
        await websocket.close()
    except (WebSocketException, OSError) as exc:
        carb.log_verbose(f"{label} WS close error: {exc}")


async def _cancel_and_drain(task: asyncio.Task) -> None:
    """Cancel *task* and wait until it has finished.

    asyncio.wait never raises the task's own error or cancellation, so only a
    cancel of the calling task gets through, as it must.
    """
    task.cancel()
    await asyncio.wait({task})
    if not task.cancelled() and task.exception() is not None:
        carb.log_verbose(f"Receive task ended with {task.exception()!r}")


def _is_set(event: asyncio.Event | None) -> bool:
    return event is not None and event.is_set()


async def _request_pause(
    execution_ws: websockets.ClientConnection, completion: _CompletionState
) -> None:
    """Send a pause and start a fresh receive; the next receive reads the ack.

    Sent before the receive is cancelled, while the connection is surely
    healthy. A failed send raises: the robot may still be moving.
    """
    await execution_ws.send(_PAUSE_MESSAGE)
    carb.log_info("Sent PauseMovementRequest.")
    await _cancel_and_drain(completion.execution_recv_task)
    completion.execution_recv_task = asyncio.ensure_future(execution_ws.recv())


async def _pause(
    execution_ws: websockets.ClientConnection,
    completion: _CompletionState,
    lifecycle: ExecutionLifecycle,
) -> None:
    await _request_pause(execution_ws, completion)
    completion.paused = True
    completion.paused_at = time.perf_counter()
    # A location that vanishes while paused is no arrival.
    completion.last_location = None
    if lifecycle.on_paused:
        lifecycle.on_paused()
    carb.log_info("Execution paused, waiting for resume or stop.")


async def _resume(
    execution_ws: websockets.ClientConnection,
    completion: _CompletionState,
    lifecycle: ExecutionLifecycle,
) -> None:
    if lifecycle.pause_event:
        lifecycle.pause_event.clear()
    if lifecycle.resume_event:
        lifecycle.resume_event.clear()
    await _cancel_and_drain(completion.execution_recv_task)
    await execution_ws.send(_START_MESSAGE)
    await _receive_response(execution_ws, "ResumeMovement")
    completion.execution_recv_task = asyncio.ensure_future(execution_ws.recv())
    completion.paused = False
    completion.deadline += time.perf_counter() - completion.paused_at
    if lifecycle.on_resumed:
        lifecycle.on_resumed()
    carb.log_info("Execution resumed.")


def _execution_ended(
    execution_ws: websockets.ClientConnection, completion: _CompletionState
) -> bool:
    """True when the execution socket reports the end. Any receive error other
    than a closed connection raises."""
    task = completion.execution_recv_task
    if not task.done():
        return False
    try:
        raw = task.result()
    except ConnectionClosed:
        carb.log_info("Execution WS closed by server, completed.")
        return True
    if isinstance(raw, str) and _SERVER_CANCEL_MARKER in raw:
        carb.log_info("Server cancelled execution.")
        return True
    _log_execution_message(raw)
    completion.execution_recv_task = asyncio.ensure_future(execution_ws.recv())
    return False


def _log_execution_message(raw: str | bytes) -> None:
    try:
        message = json.loads(raw)
    except (json.JSONDecodeError, TypeError):
        carb.log_verbose(f"Execution WS raw (unparseable): {raw[:500]!r}")
        return
    result = message.get("result", {})
    if isinstance(result, dict):
        carb.log_verbose(
            f"Execution WS message: kind={result.get('kind', '')!r} "
            f"keys={list(result.keys())}"
        )
    else:
        carb.log_verbose(f"Execution WS result: {type(result)} = {result}")


def _state_stream_ended(
    state_stream_ws: websockets.ClientConnection,
    completion: _CompletionState,
    total_location: float,
    callbacks: ExecutionCallbacks,
) -> bool:
    """True when the state stream shows the trajectory has ended. A closed
    stream turns state tracking off; the execution socket still ends the run."""
    task = completion.state_recv_task
    if task is None or not task.done():
        return False
    try:
        raw = task.result()
    except ConnectionClosed as exc:
        carb.log_warn(f"State stream closed ({exc}); state tracking is off.")
        completion.state_recv_task = None
        return False
    end_of_trajectory, location = _parse_state_message(raw, total_location, callbacks)
    if end_of_trajectory:
        carb.log_info("Trajectory ended (END_OF_TRAJECTORY).")
        return True
    if location is None and _near_end(completion.last_location, total_location):
        _notify(callbacks.on_progress, 1.0)
        _notify(callbacks.on_location, total_location, total_location)
        carb.log_info("Trajectory completed (location disappeared near end).")
        return True
    if location is not None:
        completion.last_location = location
    completion.state_recv_task = asyncio.ensure_future(state_stream_ws.recv())
    return False


def _near_end(last_location: float | None, total_location: float) -> bool:
    return (
        last_location is not None
        and last_location / total_location >= _COMPLETION_LOCATION_FRACTION
    )


def _notify(callback: Callable[..., None] | None, *args: object) -> None:
    """Run a UI callback. Its errors are logged, so a destroyed widget cannot
    stop the completion tracking."""
    if callback is None:
        return
    try:
        callback(*args)
    except Exception as exc:  # A UI callback can raise anything.
        carb.log_warn(f"Execution callback {callback!r} raised: {exc!r}")


def _check_response(response: dict, step_name: str) -> None:
    if "error" in response:
        error = response["error"]
        error_message = (
            error.get("message", error) if isinstance(error, dict) else str(error)
        )
        raise RuntimeError(f"{step_name} failed: {error_message}")
    if "result" in response:
        result = response["result"]
        if isinstance(result, dict):
            trajectory_error = result.get("add_trajectory_error")
            if trajectory_error:
                error_message = trajectory_error.get("message", str(trajectory_error))
                raise RuntimeError(f"{step_name} failed: {error_message}")
            if result.get("message"):
                raise RuntimeError(f"{step_name} failed: {result['message']}")


async def _receive_response(
    websocket: websockets.ClientConnection, step_name: str
) -> dict:
    """Read websocket messages until we get a response with 'result' or 'error'."""
    while True:
        raw = await asyncio.wait_for(websocket.recv(), timeout=_RESPONSE_TIMEOUT_S)
        response: dict = json.loads(raw)
        carb.log_info(f"Execute {step_name} ws message: {response}")
        if "result" in response or "error" in response:
            _check_response(response, step_name)
            return response


def _parse_state_message(
    raw: str,
    total_location: float,
    callbacks: ExecutionCallbacks,
) -> tuple[bool, float | None]:
    """Parse a state-stream message and invoke callbacks.

    Returns ``(end_of_trajectory, location)``.
    *end_of_trajectory* is ``True`` only for an explicit ``END_OF_TRAJECTORY``
    signal.  *location* is the current trajectory location or ``None`` when the
    message carries no location data (e.g. during pause/resume transitions).
    The caller is responsible for deciding whether a ``None`` location implies
    trajectory completion (the "location disappeared near end" heuristic).
    """
    try:
        parsed = json.loads(raw)
        state = wb_v2_models.MotionGroupState.from_dict(parsed["result"])
    except (KeyError, ValueError, TypeError, json.JSONDecodeError):
        return False, None

    if state is None:
        return False, None

    end_of_trajectory = False
    location: float | None = None

    details = state.execute.details if state.execute else None
    trajectory_details = details.actual_instance if details else None
    if trajectory_details is not None:
        if hasattr(trajectory_details, "location"):
            location = trajectory_details.location
        if hasattr(trajectory_details, "state") and trajectory_details.state:
            traj_state = trajectory_details.state.actual_instance
            if (
                traj_state is not None
                and hasattr(traj_state, "kind")
                and traj_state.kind == "END_OF_TRAJECTORY"
            ):
                end_of_trajectory = True

    if state.joint_position:
        _notify(callbacks.on_joint_position, list(state.joint_position))

    if location is not None and location > 0:
        progress = min(location / total_location, 1.0)
        carb.log_verbose(
            f"State-stream location={location:.3f}/{total_location} "
            f"progress={progress:.1%}"
        )
        _notify(callbacks.on_progress, progress)
        _notify(callbacks.on_location, location, total_location)

    return end_of_trajectory, location
