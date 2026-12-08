import asyncio
import calendar
import json
import math
import time
from collections.abc import Callable
from enum import Enum
from typing import Any, NamedTuple

import aiohttp
import carb
import carb.settings
import omni.timeline
import omni.usd
import numpy as np
import torch
from pxr import PhysicsSchemaTools, UsdGeom
import wandelbots_api_client.v2 as wb
import wandelbots_api_client.v2.models as wb_models
from wandelbots_api_client.v2.models import JointTypeEnum
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.core.utils.types import ArticulationAction
from omni.physx import get_physx_simulation_interface

from wandelbots.omni.core.networks import (
    ReconnectingWebsocket,
    get_background_event_loop,
)
from wandelbots.omni.manipulators.utils import get_articulation_joint_indices
from wandelbots.omni.utils.api import ApiConfiguration, get_api_client_from_config

from .motion_group import MotionGroup, MotionStreamConfiguration
from .stream_playback import (
    CommandPlayback,
    CommandWaitLimits,
    JointTargets,
    PlaybackStep,
    StatePlayback,
)

# Joint targets closer to the last applied ones than this (radians for revolute,
# millimeters for prismatic) are treated as unchanged and not re-applied.
JOINT_TARGET_EPSILON = 1e-5

# Physics steps in a row without their command before the log says so. A
# frame that runs more steps than the ones before holds only a few.
STARVED_STEPS_TO_REPORT = 30

# The joint limits help the playback, but it works without them. A NOVA that
# is slow to send them holds the stream back no longer than this.
JOINT_LIMITS_TIMEOUT_S = 5.0

# A NOVA that does not send the controller's cycle time in this time fails
# the open, instead of leaving a stream that never connects.
CYCLE_TIME_TIMEOUT_S = 5.0

# Steps that go on without waiting try a wait again this often, in simulated
# time.
TRY_WAITING_AGAIN_AFTER_S = 1.0

# Frames without a new joint target before the articulation is put to sleep.
# PhysX's own sleep thresholds never engage: drive chatter keeps the joint
# velocities above them.
IDLE_SLEEP_FRAMES = 30


class _DirectPhysicsWriteUnavailable:
    """_direct_physics_write value meaning "checked, and unusable here"."""


DIRECT_PHYSICS_WRITE_UNAVAILABLE = _DirectPhysicsWriteUnavailable()


def get_physics_simulation_view():
    """isaacsim 5.1 only has the accessor that 6.x deprecates."""
    accessor = getattr(
        SimulationManager,
        "get_physics_simulation_view",
        SimulationManager.get_physics_sim_view,
    )
    return accessor()


# Off means replies echo the commanded positions with zero velocities, so the
# simulation reports perfect tracking whatever the scene does.
_PHYSICS_FEEDBACK_SETTING = "/exts/wandelbots.omni/externalJointStream/physicsFeedback"

_MILLISECONDS_PER_SECOND = 1000.0


class MissingCycleTimeError(ValueError):
    """NOVA gave no controller cycle time, so the external joint stream cannot
    be paced. The user is told, because the robot then does not move."""


class _Rejection(Enum):
    """What was unusable. Each kind is logged once."""

    SAMPLE = "sample"
    EMPTY_COMMAND = "empty command"
    COMMAND_WITHOUT_POSITIONS = "command without positions"
    TARGET = "target"


class JointState(NamedTuple):
    """Joint positions and velocities in stream joint order and API units."""

    positions: list[float]
    velocities: list[float]


class _TargetWrite(NamedTuple):
    """Joint targets that passed the checks, in API units as they came and
    as the tensors PhysX takes."""

    articulation: Any
    positions: list[float]
    velocities: list[float] | None
    positions_array: torch.Tensor
    velocities_array: torch.Tensor | None
    joint_indices_array: torch.Tensor


def apply_joint_positions(
    motion_group: MotionGroup,
    joint_positions: list[float],
    joint_indices: list[int] | None = None,
) -> bool:
    """Drive a motion group's Isaac articulation to the given joint targets.

    Mirrors ``MotionStreamConnector.apply_joints`` (prismatic joints scaled mm ->
    stage units; merged-articulation joint indices honoured) but is standalone so
    tools like the IK Playground can apply a solved configuration directly via
    dynamic control — for controllers with no virtual-controller backend (e.g. a
    real/non-NOVA-simulated controller), trajectory execution isn't available, so
    this is the only way to reflect a solved pose on the in-scene robot. Requires
    the timeline to be playing and the articulation to be valid/initialised (the
    physics view only exists while playing). Returns True on a successful apply.
    """
    articulation = motion_group.articulation
    if articulation is None or not articulation.is_valid():
        carb.log_error(f"Invalid articulation for {motion_group.identifier}")
        return False

    positions = list(joint_positions)
    dh_parameters = motion_group.motion_group_dh_parameters
    if any(dh.type == JointTypeEnum.PRISMATIC_JOINT for dh in dh_parameters):
        stage = omni.usd.get_context().get_stage()
        meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage)
        mm_to_stage_units = 0.001 / meters_per_unit
        for i, dh in enumerate(dh_parameters):
            if i < len(positions) and dh.type == JointTypeEnum.PRISMATIC_JOINT:
                positions[i] *= mm_to_stage_units

    positions_array = torch.tensor(positions, dtype=torch.float32)
    if joint_indices is not None:
        indices_array = torch.tensor(joint_indices, dtype=torch.long)
    else:
        indices_array = torch.tensor(range(len(positions)), dtype=torch.long)

    articulation.apply_action(
        ArticulationAction(joint_positions=positions_array, joint_indices=indices_array)
    )
    return True


class MotionStreamConnector:
    def __init__(
        self,
        motion_group: MotionGroup,
        *,
        place_first_target: bool,
        clock: Callable[[], float] = time.perf_counter,
    ):
        """*place_first_target* is False for a stream restarted while the
        timeline plays: its robot stands where the stream before left it.
        *clock* gives the seconds the samples' arrival is timed by."""
        self.motion_group = motion_group
        self.place_first_target = place_first_target
        self.clock = clock
        self.receive_lock = asyncio.Lock()

        # This configuration is updated with every connect/state call which needs a token
        self.api_configuration: ApiConfiguration = (
            self.configuration.get_api_configuration()
        )
        self.stream: ReconnectingWebsocket | None = None

        self.timeline = omni.timeline.get_timeline_interface()

        # Set once in open(), fixed for the lifetime of the connection.
        self.stream_joint_count: int | None = None
        self.joint_indices: list[int] | None = None

        # CACHES, derived once in open() from the values above.
        self._joint_indices_tensor: torch.Tensor | None = None
        self._has_prismatic_joints: bool = False
        self._stream_zeros: list[float] | None = None
        # CACHE, derived on first sleep/wake call (needs the live articulation)
        # and re-derived whenever PhysX rebuilds the simulation view.
        self._sleep_body_ids: list[int] | None = None
        self._sleep_paths: list[str] | None = None
        self._sleep_physics_view = None

        # Last applied target (dedupe) and newest received joint positions.
        self._last_applied_joints: list[float] | None = None
        self._last_applied_velocities: list[float] | None = None
        self._last_joints: list[float] | None = None
        # The stream's thread counts the samples it hands to the playback, and
        # the frame hub compares: a frame that brought samples is not idle.
        self._samples_received = 0
        self._samples_seen = 0
        # Plays the state stream back on every physics step.
        self._state_playback = StatePlayback()

        self._closed = False

        # External joint stream only, set in open().
        self._command_playback: CommandPlayback | None = None
        # Wakes the reply that waits until the simulation wants a command.
        self._command_wanted = asyncio.Event()
        self._reply_waiting = False
        # NOVA's joints at open, reported before the first reply.
        self._initial_positions: list[float] | None = None
        self._starved_steps_logged = False
        # A step waited for its commands in vain: the next ones do not wait.
        self._command_overdue = False
        # How long the steps have gone on without waiting, in simulated seconds.
        self._time_without_waiting_s = 0.0
        # Targets of the coming physics step, between advance_playback and
        # apply_step_targets.
        self._step_targets: JointTargets | None = None

        # Newest PhysX readback, replaced as a whole because the stream's
        # thread reads it for every reply. Replies echo the command while None.
        self._measured_state: JointState | None = None
        self._readback_failure_logged = False
        self._physics_view_probe_logged = False
        # Resolved from _PHYSICS_FEEDBACK_SETTING in open().
        self._physics_feedback = True
        # Bad samples can come with every message and bad targets with every
        # step, so each kind is logged once.
        self._logged_rejections: set[_Rejection] = set()
        # The simulation view stays invalid until the next Play; say so once.
        self._invalid_physics_view_logged = False

        # Direct physics-view apply path: None = not checked yet (or re-check
        # after a sim-view rebuild), DIRECT_PHYSICS_WRITE_UNAVAILABLE, or a ready
        # (physics_view, env_indices) pair (see _init_direct_physics_write).
        self._direct_physics_write: (
            tuple[Any, Any] | _DirectPhysicsWriteUnavailable | None
        ) = None

        # Frames since the last new sample. At or past IDLE_SLEEP_FRAMES the
        # robot was put to sleep, so the next target wakes it first.
        self._idle_frames = 0
        # The frame hub restarts the count for new states even when its wake
        # was not issued. The next target then still has to wake the robot.
        self._wake_owed = False
        self._sleep_unavailable = False
        self._sleep_failure_logged = False

    @property
    def configuration(self) -> MotionStreamConfiguration:
        return self.motion_group.configuration.motion_stream_configuration

    @property
    def is_external_joint_stream(self) -> bool:
        return self.configuration.use_external_joint_stream

    @property
    def has_applied_target(self) -> bool:
        """Whether a target was written since the timeline started."""
        return self._last_applied_joints is not None

    @property
    def is_reply_waiting(self) -> bool:
        """Whether a reply to NOVA is held back until the simulation wants
        the next command."""
        return self._reply_waiting

    @property
    def is_live(self) -> bool:
        """Whether joint state is actually flowing for this motion group.

        ``stream.streaming`` only says the websocket task was created - the
        connect itself, and the state message that follows it, take longer.
        ``_last_joints`` is set from the first parsed message, so this is the
        point from which driving the robot through the backend also moves the
        articulation in the scene.
        """
        return (
            self.stream is not None
            and self.stream.streaming
            and self._last_joints is not None
        )

    @property
    def _websocket_uri(self):
        base_url = self.api_configuration.base_url_websocket
        if self.is_external_joint_stream:
            return f"{base_url}/cells/{self.configuration.cell}/virtual-controllers/{self.configuration.controller}/external-joints-stream"
        return f"{base_url}/cells/{self.configuration.cell}/controllers/{self.configuration.controller}/motion-groups/{self.configuration.motion_group}/state-stream?response_rate={self.configuration.response_rate}"

    async def check_connection(self):
        """
        Tests if a connection can be established. Will throw an error if check failed
        """
        self.api_configuration = await self.configuration.get_api_configuration_async()
        await self.get_motion_group_state()

    async def get_motion_group_state(self) -> wb_models.MotionGroupState:
        async with get_api_client_from_config(self.api_configuration) as api_client:
            state = await wb.MotionGroupApi(
                api_client=api_client
            ).get_current_motion_group_state(
                self.configuration.cell,
                self.configuration.controller,
                self.configuration.motion_group,
            )
            return state

    async def get_motion_group_description(self) -> wb_models.MotionGroupDescription:
        async with get_api_client_from_config(self.api_configuration) as api_client:
            description = await wb.MotionGroupApi(
                api_client=api_client
            ).get_motion_group_description(
                self.configuration.cell,
                self.configuration.controller,
                self.configuration.motion_group,
            )
            return description

    async def close(self) -> None:
        """Close the stream. Called while open() still waits for NOVA, it keeps
        open() from connecting at all."""
        self._closed = True
        if self.stream is None:
            return
        # Not skipped while stream.streaming is still False: open() hands its
        # work to the stream's own loop, which sets the flag a moment later,
        # and this close queues up behind it there.
        await self.stream.close()

    async def receive_message(self, message: str) -> None:
        async with self.receive_lock:
            return await self._parse(json.loads(message))

    async def open(self):
        self.api_configuration = await self.configuration.get_api_configuration_async()

        if self.stream and self.stream.streaming:
            carb.log_warn(
                f"Websocket for MotionStreamConnector {self.configuration.motion_group} {self.api_configuration} is already open"
            )
            return

        await self._read_joint_layout()
        if self._closed:
            return
        carb.log_info(
            f"Start {self.configuration.motion_group} jointCount={self.stream_joint_count} externalJoints={self.is_external_joint_stream}"
        )
        if self.is_external_joint_stream:
            await self._prepare_external_joint_stream()
        else:
            self._state_playback = StatePlayback(await self._read_joint_speed_limits())
        if self._closed:
            # Closed while the requests above ran. A websocket opened now
            # would have nobody left to close it.
            return

        self.stream = self._create_websocket()
        await self.stream.open()

    async def _read_joint_layout(self) -> None:
        state = await self.get_motion_group_state()
        self.stream_joint_count = len(state.joint_position)
        self._stream_zeros = [0.0] * self.stream_joint_count

        self.joint_indices = get_articulation_joint_indices(self.motion_group)
        self._joint_indices_tensor = torch.tensor(self.joint_indices, dtype=torch.long)
        await self.motion_group.get_dh_parameters()
        self._has_prismatic_joints = any(
            dh_param.type == JointTypeEnum.PRISMATIC_JOINT
            for dh_param in self.motion_group.motion_group_dh_parameters
        )

    async def _read_joint_speed_limits(self) -> list[float]:
        """Empty when NOVA does not tell: the playback then learns how fast
        the joints go from their motion. The stream opens either way."""
        try:
            description = await asyncio.wait_for(
                self.get_motion_group_description(), JOINT_LIMITS_TIMEOUT_S
            )
        except (
            wb.ApiException,
            aiohttp.ClientError,
            asyncio.TimeoutError,
            # An answer the API client cannot read.
            ValueError,
        ) as error:
            carb.log_info(
                f"{self.configuration.motion_group}: no joint limits from NOVA "
                f"({error!r})"
            )
            return []
        return _automatic_mode_speed_limits(description, self.stream_joint_count)

    async def _prepare_external_joint_stream(self) -> None:
        cycle_time_ms = await self._read_controller_cycle_time_ms()
        self._physics_feedback = _read_physics_feedback_setting()
        self._drop_measured_state()
        self._readback_failure_logged = False
        if self._closed:
            # Closed while the cycle time was read. The controller's mode is
            # no longer this stream's to change.
            return

        # NOVA only sends joint states to an external joint stream in control mode.
        await self._ensure_control_mode()

        # NOVA takes the state the simulation reports on connect as its robot's,
        # so it gets its own pose back. The robot in the scene may still stand
        # in the authored pose, and NOVA's robot would jump there and back.
        # Read last: the requests above take time, and a robot that moved
        # meanwhile would jump back to where it stood before them.
        state = await self.get_motion_group_state()
        self._initial_positions = list(state.joint_position)
        self._reset_command_playback(cycle_time_ms)

    def _reset_command_playback(self, cycle_time_ms: int) -> None:
        self._command_playback = CommandPlayback(
            cycle_time_ms / _MILLISECONDS_PER_SECOND
        )
        self._starved_steps_logged = False
        self._command_overdue = False
        self._time_without_waiting_s = 0.0
        carb.log_info(
            f"{self.configuration.motion_group}: external joint stream answers "
            f"once per {cycle_time_ms} ms controller cycle of simulated time"
        )

    async def _read_controller_cycle_time_ms(self) -> int:
        """No fallback: replies are paced by it, so a wrong cycle time would
        rescale every motion."""
        try:
            description = await asyncio.wait_for(
                self.get_motion_group_description(), CYCLE_TIME_TIMEOUT_S
            )
        except asyncio.TimeoutError as error:
            # The timeout itself carries no text for the log.
            raise MissingCycleTimeError(
                f"NOVA did not report the controller cycle time of "
                f"{self.configuration.motion_group} within "
                f"{CYCLE_TIME_TIMEOUT_S} s, so the external joint stream "
                "cannot be paced to the simulation."
            ) from error
        cycle_time_ms = description.cycle_time
        if not cycle_time_ms:
            raise MissingCycleTimeError(
                f"NOVA reports no controller cycle time for "
                f"{self.configuration.motion_group}, so the external joint "
                "stream cannot be paced to the simulation."
            )
        return cycle_time_ms

    def _create_websocket(self) -> ReconnectingWebsocket:
        # Kit runs its own loop once per frame. A state read there is up to a
        # frame old before anyone sees it, and NOVA, which moves on only after
        # each reply, would advance one cycle per rendered frame.
        external = self.is_external_joint_stream
        return ReconnectingWebsocket(
            self._websocket_uri,
            on_receive=self.receive_message,
            token=self.api_configuration.access_token,
            loop=get_background_event_loop(),
            on_connect=self._send_simulation_state if external else None,
            on_disconnect=self._on_disconnect if external else None,
        )

    async def _on_disconnect(self) -> None:
        # At once, so that no physics step waits for the rest of the commands.
        self._forget_commands()

    def _forget_commands(self) -> None:
        """NOVA counts its cycles anew after a connect, so the commands of a
        lost connection belong to no simulated time."""
        if self._command_playback is not None:
            self._command_playback.restart()

    async def _send_simulation_state(self) -> None:
        """NOVA waits for the simulation's state after every connect, not only
        the first."""
        self._forget_commands()
        measured_state = self._measured_state
        if measured_state is not None:
            await self.send_joint_positions(
                measured_state.positions, measured_state.velocities
            )
            return
        # Unmeasured, the state is the last command NOVA sent, or before its
        # first one NOVA's own joints at open.
        if self._last_joints is not None:
            await self.send_joint_positions(self._last_joints)
            return
        if self._initial_positions is None:
            # open() reads them before it creates the websocket. Sending
            # nothing would leave NOVA waiting for the state, without a word.
            raise RuntimeError(
                f"{self.configuration.motion_group}: no joint state to report "
                "to NOVA on connect"
            )
        await self.send_joint_positions(self._initial_positions)

    async def _ensure_control_mode(self) -> None:
        async with get_api_client_from_config(self.api_configuration) as api_client:
            controller_api = wb.ControllerApi(api_client=api_client)

            controller_state = await controller_api.get_current_robot_controller_state(
                self.configuration.cell, self.configuration.controller
            )

            controller_mode = controller_state.mode
            if controller_mode == wb_models.RobotSystemMode.MODE_MONITOR:
                carb.log_info(
                    f"MotionGroup {self.configuration.motion_group} is in monitor mode, switching to control mode"
                )
                await controller_api.set_default_mode(
                    self.configuration.cell,
                    self.configuration.controller,
                    wb_models.SettableRobotSystemMode.ROBOT_SYSTEM_MODE_CONTROL,
                )
            elif controller_mode != wb_models.RobotSystemMode.MODE_CONTROL:
                carb.log_warn(
                    f"MotionGroup {self.configuration.motion_group} is in unexpected mode: {controller_mode}, expected control mode"
                )

    async def send_joint_positions(
        self, positions: list[float] | None, velocities: list[float] | None = None
    ) -> None:
        if positions is None:
            carb.log_warn(
                f"Cannot send {self.configuration.motion_group} position because its None"
            )
            return
        if self.stream is None:
            carb.log_warn(
                f"Cannot send {self.configuration.motion_group} position because the stream is closed"
            )
            return

        joint_state_request = wb_models.ExternalJointStreamDatapoint(
            motion_group=self.configuration.motion_group,
            value=wb_models.MotionGroupJoints(
                positions=positions,
                velocities=velocities if velocities is not None else self._stream_zeros,
                accelerations=self._stream_zeros,
                torques=self._stream_zeros,
            ),
        ).to_dict()
        await self.stream.send(json.dumps({"states": [joint_state_request]}))

    async def _send_positions_raw(
        self, positions: list[float], velocities: list[float] | None = None
    ) -> None:
        """Hot-path variant of send_joint_positions: identical wire format,
        built with plain dicts instead of pydantic model construction +
        to_dict. Runs once per received external-stream message (up to the
        controller's cycle rate), so per-call cost matters here. Velocities
        default to zeros (command echo); the measured-feedback path passes
        the per-frame PhysX sample."""
        if self.stream is None:
            return
        await self.stream.send(
            json.dumps(
                {
                    "states": [
                        {
                            "motion_group": self.configuration.motion_group,
                            "value": {
                                "positions": positions,
                                "velocities": velocities
                                if velocities is not None
                                else self._stream_zeros,
                                "accelerations": self._stream_zeros,
                                "torques": self._stream_zeros,
                            },
                        }
                    ]
                }
            )
        )

    async def _parse(self, data: dict) -> None:
        if "error" in data:
            error_message = data["error"]["message"]
            carb.log_error(
                f"{self.configuration.motion_group_id} Received error {error_message}"
            )
            return
        if not data:
            carb.log_warn(
                f"Received empty data from RobotState {self.configuration.motion_group} websocket stream"
            )
            return

        result = data["result"]

        if self.is_external_joint_stream:
            await self._answer_external_command(result)
        else:
            # TODO the API state stream violates its spec in several ways; relax
            # parsing until resolved server-side:
            # - `execute` is null while the robot is idle, so the nested lookups
            #   must not assume dicts at any level
            # - `state.kind` can be KIND_UNKNOWN, which is not part of the spec
            # - int64 fields (`jogger_session_timestamp_ms`) arrive as strings
            #   (protobuf JSON convention) and fail the strict generated models
            execute = result.get("execute") or {}
            details = execute.get("details") or {}
            state = details.get("state") or {}
            if state.get("kind") == "KIND_UNKNOWN":
                carb.log_info(
                    f"Unsupported state kind KIND_UNKNOWN from {self.configuration.cell}/{self.configuration.motion_group}"
                )
                return
            # Raw dict access: only joint_position is read, and from_dict
            # reduces to obj.get("joint_position") for it, so skipping the
            # MotionGroupState construction (14 validated fields plus nested
            # sub-models, per message, faster than frame rate) is equivalent.
            # Profiling isolated essentially the whole 48ms frame time to this
            # parse path. No model also means the int64-as-string coercion of
            # jogger_session_timestamp_ms is no longer needed.
            joint_position = result.get("joint_position")
            if joint_position is not None:
                self._receive_state(joint_position, result.get("timestamp"))

    def _receive_state(self, joint_position: list[float], timestamp: Any) -> None:
        """Runs on the stream's own thread, so it must not call Kit, USD or PhysX."""
        if not self._sample_usable(joint_position):
            return
        self._last_joints = joint_position
        arrival_s = self.clock()
        remote_s = timestamp_seconds(timestamp)
        # Without a readable time stamp the arrival time places the sample;
        # that carries the network's timing noise but still plays back.
        self._state_playback.add_sample(
            arrival_s if remote_s is None else remote_s, joint_position, arrival_s
        )
        self._samples_received += 1

    def _sample_usable(self, joint_positions: list[float]) -> bool:
        """Checked before playback, because one bad sample would spoil every
        target interpolated from it."""
        # A null or a string would raise in isfinite, and an error on the
        # stream's thread closes the connection.
        if len(joint_positions) == self.stream_joint_count and all(
            isinstance(value, (int, float)) and math.isfinite(value)
            for value in joint_positions
        ):
            return True
        return self._reject(
            _Rejection.SAMPLE,
            f"Discarding joint sample for {self.configuration.motion_group}: "
            f"expected {self.stream_joint_count} finite value(s), got {joint_positions}",
        )

    async def _answer_external_command(self, result: list) -> None:
        """Runs on the stream's own thread, so it must not call Kit, USD or PhysX."""
        positions = self._external_command_positions(result)
        if positions is not None and self._sample_usable(positions):
            self._last_joints = positions
        # An unusable command still stands for one controller cycle. Holding
        # the last usable positions for it keeps the later commands on their
        # simulated time, and its reply waits like any other. A message
        # without positions is answered the same way: NOVA sends its next
        # command only after a reply, so unanswered it would end the stream.
        command = self._last_joints or self._initial_positions
        if command is None:
            return
        playback = self._command_playback
        if playback is not None:
            playback.add_command(command)
            self._samples_received += 1
            await self._wait_until_command_wanted(playback)
        reply = self._state_to_report(command)
        await self._send_positions_raw(reply.positions, reply.velocities)

    def _external_command_positions(self, result: list) -> list[float] | None:
        # Raw dict access: only value.positions is read, so skip the full
        # ExternalJointStreamDatapoint.from_dict validation per message.
        if len(result) == 0:
            self._reject(
                _Rejection.EMPTY_COMMAND,
                f"Received empty motion state response for {self.configuration.motion_group_id}",
            )
            return None
        if len(result) > 1:
            carb.log_warn(
                f"Received multiple motion states for {self.configuration.motion_group_id}, only using the first one"
            )
        value = result[0].get("value") or {}
        positions: list[float] | None = value.get("positions")
        if positions is None:
            self._reject(
                _Rejection.COMMAND_WITHOUT_POSITIONS,
                f"Received external joint datapoint without positions for {self.configuration.motion_group_id}",
            )
        return positions

    async def _wait_until_command_wanted(self, playback: CommandPlayback) -> None:
        """NOVA sends its next command as soon as it gets the reply, so the
        reply waits until the simulation wants that command. This keeps NOVA's
        clock on simulated time; while the timeline is paused, NOVA waits."""
        # Set before the first look at the playback: a physics step that
        # makes room in between then still asks for this reply.
        self._reply_waiting = True
        try:
            while not playback.wants_command():
                self._command_wanted.clear()
                await self._command_wanted.wait()
        finally:
            self._reply_waiting = False

    def _ask_for_commands(self) -> None:
        # The event belongs to the stream's loop; set from Kit's thread it
        # would not wake the reply that waits there.
        get_background_event_loop().call_soon_threadsafe(self._command_wanted.set)

    def _state_to_report(self, command_positions: list[float]) -> JointState:
        """The measured state, or the command echoed at rest while there is none.

        Read once, so a reply never pairs positions and velocities of two
        frames.
        """
        measured_state = self._measured_state
        if measured_state is not None:
            return measured_state
        return JointState(command_positions, [0.0] * len(command_positions))

    def on_frame(self) -> None:
        """Once per rendered frame, after its physics steps.

        For the external joint stream this samples the measured joint state
        from PhysX: once per frame, because physics only advances between
        frames. The replies on the stream's thread reuse that sample, which
        keeps the GPU->CPU readback off the message hot path.
        """
        if self._physics_feedback and self.is_external_joint_stream:
            self._refresh_measured_state()
        if not self.timeline.is_playing():
            # Physics does not step, so the state stream's playback would
            # fall behind and catch up in fast motion on resume.
            self._state_playback.restart()
        self._wake_for_new_samples()

    def _wake_for_new_samples(self) -> None:
        received = self._samples_received
        if received == self._samples_seen:
            return
        self._samples_seen = received
        if self.timeline.is_stopped():
            self._idle_frames = 0
            return
        if self._idle_frames >= IDLE_SLEEP_FRAMES:
            # We put the articulation to sleep; the direct physics-view write
            # in apply_joints does not wake it by itself.
            self._wake_owed = not self._set_articulation_sleep(False)
        self._idle_frames = 0

    def advance_playback(self, step: PlaybackStep) -> None:
        """Move the playback on by one physics step.

        The targets wait for apply_step_targets, so that one robot's failing
        write cannot hold back another robot's controller.
        """
        playback = self._command_playback
        if playback is None:
            self._step_targets = self._state_playback.advance(
                step.length_s, step.now_s, step.frame, step.pace
            )
        else:
            self._step_targets = self._advance_command_playback(playback, step)

    def _advance_command_playback(
        self, playback: CommandPlayback, step: PlaybackStep
    ) -> JointTargets | None:
        self._wait_for_command(playback, step.length_s, step.wait_limits)
        targets = playback.advance(step.length_s, step.frame)
        # Only for a reply that waits: each ask wakes the stream's loop
        # across threads, on every step of every robot.
        if self._reply_waiting and playback.wants_command():
            self._ask_for_commands()
        self._report_starved_steps(playback)
        return targets

    def _wait_for_command(
        self, playback: CommandPlayback, step_s: float, wait_limits: CommandWaitLimits
    ) -> None:
        """Blocks Kit's thread until NOVA has sent what the coming step plays.

        Without the wait a pause of NOVA leaves the robot standing for some
        steps in the middle of a move. After a wait in vain the steps go on
        without waiting, until one finds its commands there again or gets
        them in a short try.
        """
        commands_are_late = playback.misses_commands(step_s)
        if not commands_are_late:
            self._wait_again_from_now_on()
            return
        if self._command_overdue and not self._tries_again(step_s):
            return
        commands_arrived = self._wait(playback, step_s, wait_limits)
        if commands_arrived:
            self._wait_again_from_now_on()
        else:
            self._command_overdue = True

    def _wait_again_from_now_on(self) -> None:
        self._command_overdue = False
        self._time_without_waiting_s = 0.0

    def _wait(
        self, playback: CommandPlayback, step_s: float, wait_limits: CommandWaitLimits
    ) -> bool:
        """Whether the commands came. The time it took comes off the allowance."""
        started_s = self.clock()
        longest_s = self._longest_wait_s(step_s, wait_limits, started_s)
        commands_arrived = playback.wait_for_step(step_s, longest_s)
        wait_limits.spend(self.clock() - started_s)
        return commands_arrived

    def _longest_wait_s(
        self, step_s: float, wait_limits: CommandWaitLimits, now_s: float
    ) -> float:
        """A try gets one step, whatever the allowance holds: a NOVA that spent
        it has to be found again when it is fast again."""
        if self._command_overdue:
            return min(step_s, wait_limits.time_left_in_step_s(now_s))
        return wait_limits.time_left_s(now_s)

    def _tries_again(self, step_s: float) -> bool:
        self._time_without_waiting_s += step_s
        if self._time_without_waiting_s < TRY_WAITING_AGAIN_AFTER_S:
            return False
        self._time_without_waiting_s = 0.0
        return True

    def _report_starved_steps(self, playback: CommandPlayback) -> None:
        if self._starved_steps_logged:
            return
        if playback.starved_steps < STARVED_STEPS_TO_REPORT:
            return
        self._starved_steps_logged = True
        carb.log_warn(
            f"{self.configuration.motion_group}: NOVA answers slower than the "
            "simulation; moves take longer than planned."
        )

    def apply_step_targets(self) -> None:
        """Write the targets of the last advance_playback to PhysX."""
        targets, self._step_targets = self._step_targets, None
        if self.timeline.is_stopped():
            return
        if targets is None:
            # Before the first sample and after a reconnect. The drives would
            # keep their last velocity target and run off their positions.
            self.hold_position()
            return
        positions, velocities = targets
        # The direct write does not wake a sleeping articulation. A target
        # that changes nothing is not written, so it must not wake it either.
        asleep = self._wake_owed or self._idle_frames >= IDLE_SLEEP_FRAMES
        if asleep and not self._already_applied(positions, velocities):
            self._wake()
        is_first_target = self.place_first_target and not self.has_applied_target
        if is_first_target:
            # Driven there from its authored pose, the robot would shove
            # whatever it stands on.
            self.place_joints(positions, velocities)
        else:
            self.apply_joints(positions, velocities)

    def _already_applied(
        self, positions: list[float], velocities: list[float] | None
    ) -> bool:
        return _unchanged(self._last_applied_joints, positions) and (
            velocities is None or _unchanged(self._last_applied_velocities, velocities)
        )

    def hold_position(self) -> None:
        """Write the last position targets again, with a speed of zero.

        A stream that closes while the robot moves would otherwise leave its
        last velocity target in the drives: as long as physics steps without a
        new target, the joints settle off their position targets.

        While the timeline is paused the joints are stopped as well. PhysX
        keeps their speed through a pause, and the drives would brake them in
        the first step after it, with a force that shoves whatever the robot
        stands on.
        """
        positions = self._last_applied_joints
        if positions is None or self._last_applied_velocities is None:
            return
        if self.timeline.is_stopped():
            return
        articulation = self.motion_group.articulation
        if not articulation or not articulation.is_valid():
            return
        # Without a physics view Isaac Sim writes targets to the USD
        # attributes instead, and closing a stream must not edit the stage.
        if self._live_physics_view(articulation) is None:
            return
        self.apply_joints(positions, [0.0] * len(positions))
        if not self.timeline.is_playing() and self._joint_indices_tensor is not None:
            self._stop_joints(self._joint_indices_tensor)

    def _encoded_sleep_body_ids(self) -> list[int]:
        """Bodies to sleep/wake as a unit: the articulation (any link path
        puts the whole articulation to sleep -- we use the PhysX anchor the
        SingleArticulation was resolved to) plus the link_0 satellite body,
        which is welded on via an excludeFromArticulation fixed joint and
        would otherwise stay awake and keep re-waking its neighbor. The prim
        lookups and path encoding run once per simulation view."""
        if self._sleep_body_ids is None:
            articulation = self.motion_group.articulation
            if articulation is None:
                # Caught by _set_articulation_sleep, which retries on a later
                # idle window instead of latching idle-sleep off.
                raise ValueError(
                    f"{self.motion_group.identifier} has no articulation to sleep"
                )
            paths = [articulation.prim_path]
            link_0 = f"{self.motion_group.identifier}/link_0"
            stage = omni.usd.get_context().get_stage()
            if stage and stage.GetPrimAtPath(link_0).IsValid():
                paths.append(link_0)
            self._sleep_paths = paths
            self._sleep_body_ids = [
                PhysicsSchemaTools.sdfPathToInt(path) for path in paths
            ]
        return self._sleep_body_ids

    def _sleep_targets_are_live(self) -> bool:
        """Whether every cached sleep/wake path still names an active rigid
        body on the current stage. A cached body id alone cannot tell a live
        body apart from one on a stage that has since been replaced (e.g. a
        playback merge): the path can still resolve there, only with
        physics:rigidBodyEnabled forced off for clean playback."""
        stage = omni.usd.get_context().get_stage()
        if not stage:
            return False
        for path in self._sleep_paths or []:
            prim = stage.GetPrimAtPath(path)
            if not prim.IsValid():
                return False
            enabled_attr = prim.GetAttribute("physics:rigidBodyEnabled")
            if enabled_attr.IsValid() and not enabled_attr.Get():
                return False
        return True

    def _drop_sleep_targets(self) -> None:
        """Force the next sleep/wake to re-resolve paths and body ids."""
        self._sleep_body_ids = None
        self._sleep_paths = None

    def _set_articulation_sleep(self, sleep: bool) -> bool:
        """Idempotent PhysX sleep/wake; safe to re-issue in any state.

        False when nothing was issued, so a caller can retry rather than
        record a state the articulation is not in.
        """
        if self._sleep_unavailable:
            return False
        try:
            # The ids address the simulation the paths were encoded against.
            # A stage change while the timeline plays makes PhysX rebuild the
            # simulation view, so re-resolve when the view moved rather than
            # addressing bodies of the previous one, exactly as
            # _try_direct_physics_write re-inits its cached view.
            live_view = self._live_physics_view(self.motion_group.articulation)
            if live_view is not self._sleep_physics_view:
                self._sleep_physics_view = live_view
                self._drop_sleep_targets()

            physx = get_physx_simulation_interface()
            stage_id = omni.usd.get_context().get_stage_id()
            body_ids = self._encoded_sleep_body_ids()
            if not self._sleep_targets_are_live():
                # Transient: a playback merge disables the bodies and a reload
                # replaces them. Retry on a later idle window instead of
                # latching idle-sleep off for the connection's lifetime.
                self._drop_sleep_targets()
                return False
            for body_id in body_ids:
                if sleep:
                    physx.put_to_sleep(stage_id, body_id)
                else:
                    physx.wake_up(stage_id, body_id)
            # Sleeping works again, so a later failure is new information.
            self._sleep_failure_logged = False
            return True
        except AttributeError as error:
            # The interface or the isaacsim internals are not the shape this
            # relies on, which no later frame changes, so stop trying. Same
            # reading of AttributeError as _live_physics_view.
            self._sleep_unavailable = True
            carb.log_warn(
                f"Idle-sleep unavailable for {self.motion_group.identifier}: {error}"
            )
            return False
        except Exception as error:
            # Broad on purpose: this wraps a native binding and runs from the
            # per-frame hub, where an escaping exception would spam every
            # frame. A rebuilt simulation view can still restore sleeping, so
            # only the message is one-shot and the next idle window retries.
            self._drop_sleep_targets()
            if not self._sleep_failure_logged:
                self._sleep_failure_logged = True
                carb.log_warn(
                    f"Idle-sleep failed for {self.motion_group.identifier}, "
                    f"retrying on later idle windows: {error}"
                )
            return False

    def wake_for_reset(self):
        """Wake the articulation so a timeline STOP can write its reset back.

        Idle-sleep exists to stop PhysX's per-frame transform writeback for a
        robot at rest. That writeback is also what carries the reset-on-stop
        state out to USD and Fabric, so an articulation still asleep when the
        timeline stops keeps the last simulated joint values in both - the
        robot looks frozen mid-pose instead of returning to its authored one.

        The targets applied so far belong to the play that ends here. They
        are forgotten, or hold_position would write them into the next play
        when that starts before this stream is closed.
        """
        self._last_applied_joints = None
        self._last_applied_velocities = None
        self._wake()

    def _wake(self) -> None:
        """Clears the idle counter only once the wake was issued: left set, it
        makes the next target and the frame hub try again."""
        if self._set_articulation_sleep(False):
            self._idle_frames = 0
            self._wake_owed = False

    def maybe_sleep_when_idle(self):
        """Called once per frame by the hub: after IDLE_SLEEP_FRAMES frames
        without a new joint target, put the articulation to sleep -- exactly
        once, on the frame the counter hits the threshold."""
        if self._sleep_unavailable or not self.timeline.is_playing():
            return
        self._idle_frames += 1
        if self._idle_frames == IDLE_SLEEP_FRAMES:
            self._set_articulation_sleep(True)

    def _select_stream_joints(self, all_values: np.ndarray) -> list[float]:
        """Articulation DOF order -> stream joint order (see joint_indices)."""
        if self.joint_indices is None:
            return [float(x) for x in list(all_values)][: self.stream_joint_count]
        return [float(all_values[i]) for i in self.joint_indices]

    def _to_api_units(self, values: list[float]) -> list[float]:
        """Stage units -> API units. Positions and their derivatives alike."""
        return self._scale_prismatic_joints(values, to_api_units=True)

    def _to_stage_units(self, values: list[float]) -> list[float]:
        """API units -> stage units."""
        return self._scale_prismatic_joints(values, to_api_units=False)

    def _scale_prismatic_joints(
        self, values: list[float], to_api_units: bool
    ) -> list[float]:
        """Scale the prismatic entries of `values` between stage units and the
        API's millimeters, mutating and returning the list. Revolute joints are
        radians on both sides, so they are left alone."""
        if not self._has_prismatic_joints:
            return values
        stage = omni.usd.get_context().get_stage()
        meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage)
        factor = meters_per_unit / 0.001 if to_api_units else 0.001 / meters_per_unit
        for index, dh_param in enumerate(self.motion_group.motion_group_dh_parameters):
            if dh_param.type == JointTypeEnum.PRISMATIC_JOINT:
                values[index] *= factor
        return values

    def _refresh_measured_state(self) -> None:
        """Sample the measured joint state (positions + velocities) from PhysX.

        Selection and units mirror the command direction. When the sample
        cannot be taken the old one is dropped, so replies fall back to
        echoing the command rather than repeating a frozen state the
        controller would wait on forever.
        """
        # Before this stream's first target the robot may still stand in the
        # authored pose. Reported, that pose would show NOVA's robot jumping
        # there and back, so replies echo the commands until then.
        if self._last_applied_joints is None:
            self._drop_measured_state()
            return
        articulation = self.motion_group.articulation
        if (
            not articulation
            or not articulation.is_valid()
            or self.stream_joint_count is None
            or self._live_physics_view(articulation) is None
            or not self._physics_view_is_live()
        ):
            self._drop_measured_state()
            return
        try:
            all_positions = articulation.get_joint_positions()
            all_velocities = articulation.get_joint_velocities()
        except (RuntimeError, ValueError, AttributeError) as error:
            if not self._readback_failure_logged:
                self._readback_failure_logged = True
                carb.log_warn(
                    f"Measured-state readback failed for {self.motion_group.identifier}; "
                    f"external joint stream falls back to echoing commands: {error}"
                )
            self._drop_measured_state()
            return
        if all_positions is None or all_velocities is None:
            self._drop_measured_state()
            return
        self._measured_state = JointState(
            positions=self._to_api_units(self._select_stream_joints(all_positions)),
            velocities=self._to_api_units(self._select_stream_joints(all_velocities)),
        )

    def _drop_measured_state(self) -> None:
        self._measured_state = None

    def _physics_view_is_live(self) -> bool:
        """False while the stage's physics simulation view is invalidated.

        physics.tensors invalidates it when a PhysX shape one of its views
        references is deleted, for example when a stage edit rebuilds a rigid
        body's colliders, and isaacsim rebuilds it on the next Play only.
        Until then every target write and readback raises, so both are
        skipped. No view at all means physics has not started, which the
        callers handle themselves.
        """
        simulation_view = get_physics_simulation_view()
        if simulation_view is None or simulation_view.is_valid:
            self._invalid_physics_view_logged = False
            return True
        if not self._invalid_physics_view_logged:
            self._invalid_physics_view_logged = True
            carb.log_error(
                f"{self.motion_group.identifier}: the physics simulation view was "
                "invalidated by a stage edit. Joint targets are dropped until the "
                "timeline is stopped and played again."
            )
        return False

    def _live_physics_view(self, articulation):
        """The articulation's physics view, or None when there is none.

        isaacsim offers no public accessor, so this reads a private attribute.
        A missing attribute means those internals changed, which is reported
        once rather than swallowed. Without a view the articulation falls back
        to the USD JointStateAPI attributes, which are stale on Fabric-only
        stages because physics state is never written back to USD there.
        """
        try:
            return articulation._articulation_view._physics_view
        except AttributeError as error:
            if not self._physics_view_probe_logged:
                self._physics_view_probe_logged = True
                carb.log_warn(
                    f"Cannot read the physics view of {self.motion_group.identifier} "
                    f"({error}); isaacsim internals this relies on have changed. "
                    "Measured feedback and direct target writes are disabled."
                )
            return None

    def _init_direct_physics_write(self):
        """One-time check whether joint targets can be written directly to
        the physics view, bypassing apply_action/set_joint_position_targets:
        both fetch the CURRENT target array from the physics view before
        splicing our values in and writing it back (the isaacsim source has
        its own "# TODO: optimize this operation" there). Profiling traced
        ~100ms of a ~112ms frame to that get-then-splice round trip across
        4 motion-group connections.

        Only safe when joint_indices is a full permutation of this
        articulation's DOF range: then every DOF target is overwritten anyway
        and the fetch-current step is pure waste. If that does not hold (e.g.
        a connection owning a subset of a shared articulation's DOFs), the
        check fails and every call takes the slow-but-always-correct path.
        """
        try:
            articulation = self.motion_group.articulation
            if articulation is None:
                raise ValueError("the motion group has no articulation")
            view = articulation._articulation_view
            physics_view = view._physics_view
            if physics_view is None:
                # The physics view isn't built yet (or was just torn down).
                # Stay None so the next frame re-checks instead of latching
                # the direct write off permanently.
                self._direct_physics_write = None
                return
            num_dof = articulation.num_dof
            indices = (
                self.joint_indices
                if self.joint_indices is not None
                else list(range(num_dof))
            )
            if sorted(indices) != list(range(num_dof)):
                carb.log_info(
                    f"{self.configuration.motion_group}: joint_indices isn't a full DOF "
                    "permutation, direct physics-view target write not used"
                )
                self._direct_physics_write = DIRECT_PHYSICS_WRITE_UNAVAILABLE
                return
            env_indices = view._backend_utils.resolve_indices(
                None, view.count, view._device
            )
            self._direct_physics_write = (physics_view, env_indices)
        except Exception as error:
            carb.log_info(
                f"Direct physics-view target write unavailable, using apply_action instead: {error}"
            )
            self._direct_physics_write = DIRECT_PHYSICS_WRITE_UNAVAILABLE

    def _try_direct_physics_write(
        self,
        joint_positions_array: torch.Tensor,
        joint_velocities_array: torch.Tensor | None = None,
    ) -> bool:
        # apply_joints derives the index tensor before it calls this, so the
        # slow apply_action path below is what runs if it ever is missing.
        if self._joint_indices_tensor is None:
            return False
        if self._direct_physics_write is None:
            self._init_direct_physics_write()
        if self._direct_physics_write is None or isinstance(
            self._direct_physics_write, _DirectPhysicsWriteUnavailable
        ):
            return False
        physics_view, env_indices = self._direct_physics_write
        # The cached physics view is a direct reference captured once. Any
        # stage change while the timeline plays (e.g. creating a ghost object)
        # makes PhysX rebuild the simulation view, leaving our cached one
        # detached: set_dof_position_targets would then write into a buffer
        # the live sim no longer reads -- silently, every frame -- and the arm
        # loses joint control and collapses. Re-read the live view and re-init
        # if it moved; SingleArticulation.is_valid() does not catch this.
        live_view = self._live_physics_view(self.motion_group.articulation)
        if live_view is not physics_view:
            self._init_direct_physics_write()
            if self._direct_physics_write is None or isinstance(
                self._direct_physics_write, _DirectPhysicsWriteUnavailable
            ):
                return False
            physics_view, env_indices = self._direct_physics_write
        try:
            all_dof_targets = torch.empty(
                (1, self._joint_indices_tensor.shape[0]), dtype=torch.float32
            )
            all_dof_targets[0, self._joint_indices_tensor] = joint_positions_array
            physics_view.set_dof_position_targets(all_dof_targets, env_indices)
            if joint_velocities_array is not None:
                all_dof_velocities = torch.empty_like(all_dof_targets)
                all_dof_velocities[0, self._joint_indices_tensor] = (
                    joint_velocities_array
                )
                physics_view.set_dof_velocity_targets(all_dof_velocities, env_indices)
            return True
        except Exception as error:
            carb.log_warn(
                f"Direct physics-view target write failed, falling back to apply_action and "
                f"re-checking the physics view next frame: {error}"
            )
            # Back to None so a rebuilt simulation view can restore the
            # direct write, instead of latching it off for the connection's
            # lifetime.
            self._direct_physics_write = None
            return False

    def _reject(self, rejection: _Rejection, message: str) -> bool:
        """Log *message* once per *rejection* and report the values as unusable.

        Samples and targets are separate kinds, so a bad sample from NOVA
        cannot silence the check that guards the GPU write.
        """
        if rejection not in self._logged_rejections:
            self._logged_rejections.add(rejection)
            carb.log_error(message)
        return False

    def _targets_applicable(self, joint_positions: list[float]) -> bool:
        """Whether these targets can be handed to PhysX without corrupting it.

        ``apply_action`` indexes the value tensor with the index tensor in native
        code, so a length mismatch or an out-of-range index is an out-of-bounds
        GPU write: it kills the CUDA context and takes PhysX and RTX down for the
        rest of the session. Non-finite targets are equally fatal. Both are
        reachable when the articulation root could not be resolved (see
        ``get_root_articulation_path``) and the indices come from a different
        articulation than the stream's values.
        """
        for index, value in enumerate(joint_positions):
            if not math.isfinite(value):
                return self._reject(
                    _Rejection.TARGET,
                    f"Discarding joint target for {self.configuration.motion_group}: "
                    f"value at index {index} is not finite ({value!r}). "
                    f"Targets: {joint_positions}",
                )

        if self.joint_indices is None:
            return True

        if len(self.joint_indices) != len(joint_positions):
            return self._reject(
                _Rejection.TARGET,
                f"Discarding joint target for {self.configuration.motion_group}: "
                f"{len(joint_positions)} value(s) for {len(self.joint_indices)} "
                f"joint index/indices {self.joint_indices} on articulation "
                f"'{self.motion_group.identifier}'. The stream and the resolved "
                f"articulation disagree about the joint count.",
            )

        num_dof = getattr(self.motion_group.articulation, "num_dof", None)
        if num_dof is not None and max(self.joint_indices, default=-1) >= num_dof:
            return self._reject(
                _Rejection.TARGET,
                f"Discarding joint target for {self.configuration.motion_group}: "
                f"joint indices {self.joint_indices} exceed the "
                f"{num_dof} degree(s) of freedom of articulation "
                f"'{self.motion_group.identifier}'.",
            )

        return True

    def apply_joints(
        self,
        joint_positions: list[float],
        joint_velocities: list[float] | None = None,
    ) -> None:
        """Write joint targets of this motion group to PhysX.

        Runs on Kit's thread only: apply_step_targets calls it once per
        physics step with the playback's targets, and hold_position when a
        stream closes. A target equal to the last one is not written again.

        Args:
            joint_positions (float): New position target for motion_group joints (needs to match joint count)
            joint_velocities (float): Velocity targets in API units per second, or
                None to leave the drives' velocity targets as they are
        """
        write = self._checked_target_write(joint_positions, joint_velocities)
        if write is not None:
            self._write_targets(write)

    def place_joints(
        self,
        joint_positions: list[float],
        joint_velocities: list[float] | None = None,
    ) -> None:
        """Set the joints to the positions, at rest, and write the targets.

        Takes what apply_joints takes. The joints are not driven there, so
        nothing the robot stands on is pushed.
        """
        write = self._checked_target_write(joint_positions, joint_velocities)
        if write is None:
            return
        self._set_joints_at_rest(write.positions_array, write.joint_indices_array)
        self._write_targets(write)

    def _checked_target_write(
        self, joint_positions: list[float], joint_velocities: list[float] | None
    ) -> _TargetWrite | None:
        """None for targets that cannot be written, or need not be."""
        if (
            not self.motion_group.articulation
            or not self.motion_group.articulation.is_valid()
        ):
            carb.log_error(f"Invalid articulation for {(self.motion_group.identifier)}")
            return None

        if not self._physics_view_is_live():
            return None

        if self.stream_joint_count is None:
            carb.log_error(
                f'Attempted to set joints for "{self.configuration.controller}" but joint count is unknown'
            )
            return None

        if self.stream_joint_count < len(joint_positions):
            carb.log_verbose(
                f'Attempted to set "{self.configuration.controller}" joints with more joint values than known joint count {self.stream_joint_count}'
            )
            return None

        # Re-applying an unchanged target keeps the PhysX articulation awake and
        # dirties USD every frame; Kit's selection-coupled listeners (property
        # widgets, transform gizmo) then reprocess those notices per frame. Skip
        # the apply entirely while the incoming target does not move.
        incoming_positions = list(joint_positions)

        if not self._targets_applicable(incoming_positions):
            return None

        incoming_velocities = (
            list(joint_velocities) if joint_velocities is not None else None
        )
        if self._already_applied(incoming_positions, incoming_velocities):
            return None

        joint_positions = self._to_stage_units(list(joint_positions))

        # NOTE: reusing a buffer via as_tensor()/copy_() was measured ~35%
        # slower than a fresh torch.tensor at this size; the values change
        # every call, so there is no reuse to be had anyway.
        joint_positions_array = torch.tensor(joint_positions, dtype=torch.float32)
        joint_velocities_array = (
            torch.tensor(
                self._to_stage_units(list(incoming_velocities)), dtype=torch.float32
            )
            if incoming_velocities is not None
            else None
        )

        if self._joint_indices_tensor is None:
            # open() derives the tensor from joint_indices; this fallback only
            # runs when they were never resolved (sequential legacy layout).
            self._joint_indices_tensor = torch.tensor(
                range(len(joint_positions)), dtype=torch.long
            )
        return _TargetWrite(
            self.motion_group.articulation,
            incoming_positions,
            incoming_velocities,
            joint_positions_array,
            joint_velocities_array,
            self._joint_indices_tensor,
        )

    def _write_targets(self, write: _TargetWrite) -> None:
        # Direct physics-view write when verified safe (see _init_direct_physics_write).
        if not self._try_direct_physics_write(
            write.positions_array, write.velocities_array
        ):
            motion_group_action = ArticulationAction(
                joint_positions=write.positions_array,
                joint_velocities=write.velocities_array,
                joint_indices=write.joint_indices_array,
            )
            write.articulation.apply_action(motion_group_action)
        # Snapshot of the unscaled incoming values for the unchanged-target check.
        self._last_applied_joints = write.positions
        if write.velocities is not None:
            self._last_applied_velocities = write.velocities

    def _set_joints_at_rest(
        self, positions: torch.Tensor, indices: torch.Tensor
    ) -> None:
        """Set the joints without a drive force, so nothing the robot stands on
        is pushed. Isaac Sim sets the joints' position targets with them."""
        articulation = self.motion_group.articulation
        if articulation is None:
            return
        other_targets = self._targets_of_other_joints(articulation)
        articulation.set_joint_positions(positions, joint_indices=indices)
        _set_speeds_to_zero(articulation, indices)
        _apply_targets(articulation, other_targets)

    def _stop_joints(self, indices: torch.Tensor) -> None:
        """Set the joints' speed to zero, without a drive force."""
        articulation = self.motion_group.articulation
        if articulation is None:
            return
        other_targets = self._targets_of_other_joints(articulation)
        _set_speeds_to_zero(articulation, indices)
        _apply_targets(articulation, other_targets)

    def _targets_of_other_joints(self, articulation: Any) -> ArticulationAction | None:
        """The drive targets of the articulation's joints that belong to other
        motion groups, or None when this one has them all.

        Isaac Sim sets joints by writing the positions and speeds of the whole
        articulation back as its targets. That replaces the targets of the
        other motion groups' joints, which are written back after it.
        """
        if self.joint_indices is None:
            return None
        own_joints = set(self.joint_indices)
        other_joints = [
            joint for joint in range(articulation.num_dof) if joint not in own_joints
        ]
        if not other_joints:
            return None
        applied = articulation.get_applied_action()
        if applied is None:
            return None
        return ArticulationAction(
            joint_positions=_values_at(applied.joint_positions, other_joints),
            joint_velocities=_values_at(applied.joint_velocities, other_joints),
            joint_indices=torch.tensor(other_joints, dtype=torch.long),
        )


def _set_speeds_to_zero(articulation: Any, indices: torch.Tensor) -> None:
    articulation.set_joint_velocities(
        torch.zeros(indices.shape[0], dtype=torch.float32), joint_indices=indices
    )


def _apply_targets(articulation: Any, targets: ArticulationAction | None) -> None:
    if targets is not None:
        articulation.apply_action(targets)


def _values_at(values: Any, joints: list[int]) -> Any:
    return None if values is None else values[joints]


def _read_physics_feedback_setting() -> bool:
    """On unless the setting says otherwise."""
    settings_value = carb.settings.get_settings().get(_PHYSICS_FEEDBACK_SETTING)
    return True if settings_value is None else bool(settings_value)


def _automatic_mode_speed_limits(
    description: wb_models.MotionGroupDescription, joint_count: int | None
) -> list[float]:
    """The joints' speed limits in automatic mode, the mode NOVA runs programs
    in. Empty unless there is one for each joint."""
    limit_set = getattr(description.operation_limits, "auto_limits", None)
    joints = (limit_set.joints if limit_set else None) or []
    speeds = [joint.velocity for joint in joints]
    if len(speeds) != joint_count:
        return []
    # A joint cannot be told to have jumped by a limit of zero or less.
    if any(speed is None or speed <= 0.0 for speed in speeds):
        return []
    return speeds


def timestamp_seconds(timestamp: Any) -> float | None:
    """Seconds of an RFC 3339 UTC time stamp like 2026-11-23T11:27:53.951067442Z.

    None for anything else. Only differences between time stamps matter, so
    other zones are not worth a slower parser on the stream's hot path.
    """
    if not isinstance(timestamp, str) or not timestamp.endswith("Z"):
        return None
    date, _, clock = timestamp[:-1].partition("T")
    whole, _, fraction = clock.partition(".")
    try:
        year, month, day = (int(part) for part in date.split("-"))
        hour, minute, second = (int(part) for part in whole.split(":"))
        seconds = calendar.timegm((year, month, day, hour, minute, second))
        return seconds + (float(f"0.{fraction}") if fraction else 0.0)
    except ValueError:
        return None


def _unchanged(last: list[float] | None, new: list[float]) -> bool:
    return (
        last is not None
        and len(last) == len(new)
        and all(
            abs(previous - value) <= JOINT_TARGET_EPSILON
            for previous, value in zip(last, new)
        )
    )
