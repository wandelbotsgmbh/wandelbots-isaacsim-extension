import asyncio
import time
from collections.abc import Callable, Coroutine
from copy import deepcopy
from enum import Enum
import traceback
from typing import Any, NamedTuple

import carb
import omni.kit.app
import omni.kit.notification_manager as nm
import omni.timeline
import omni.usd
from isaacsim.core.simulation_manager import IsaacEvents, SimulationManager
from pxr import Sdf, Usd

import wandelbots.usd as wb_schema
from wandelbots.omni.manipulators import (
    MotionGroup,
    MotionGroupConfiguration,
    get_motion_group_configuration_from_prim,
    is_prim_motion_group,
)

from .motion_stream_configuration import MotionStreamConfiguration
from .motion_stream_connector import MissingCycleTimeError, MotionStreamConnector
from .stream_playback import CommandWaitLimits, PlaybackStep, SimulationPace
from .utils import get_scene_motion_group_prim_paths

# How long to wait for the PLAY-triggered start_streams to bring a motion group
# up: it probes every configured host over the network (multi-second timeout per
# host) before any stream opens.
_STREAM_READY_TIMEOUT_S = 12.0
# Follow-up window after rebuilding a single stream - no host probing involved,
# so this only covers the state request plus the websocket handshake.
_STREAM_RESTART_TIMEOUT_S = 5.0


class StreamIdentity(NamedTuple):
    """What makes two stream configurations the same robot connection."""

    host: str
    cell: str
    controller: str
    motion_group: str


class _StreamCall(Enum):
    """The calls a stream gets on every physics step and frame, as the log
    names the one that failed."""

    ADVANCE_PLAYBACK = "Advancing the playback"
    APPLY_STEP_TARGETS = "Writing the joint targets"
    FRAME = "The frame update"
    IDLE_SLEEP = "The idle sleep"


class MotionGroupService:
    def __init__(self, clock: Callable[[], float] = time.perf_counter):
        """*clock* gives the seconds the physics steps are timed by."""
        self._clock = clock
        self.stream_action_lock = asyncio.Lock()
        self.motion_group_lock = asyncio.Lock()
        self.timeline = omni.timeline.get_timeline_interface()
        self.streams: dict[str, MotionStreamConnector] = {}
        self._apply_update_sub: carb.events.ISubscription | None = None
        self._physics_step_callback_id: int | None = None
        # Counts rendered frames, so the streams can tell which physics steps
        # ran in the same one.
        self._frame = 0
        # How fast the simulation runs against the wall clock, measured once
        # for all streams.
        self._pace = SimulationPace()
        # How long Kit's thread may still wait for NOVA's commands, shared by
        # all streams because they all wait on it.
        self._wait_limits = CommandWaitLimits()
        # A start_streams pass is probing hosts / opening streams right now.
        # ensure_stream_live waits for it instead of starting a second one.
        self._streams_starting = False
        # Failures logged already, by stream and call. The stream itself, not
        # its id: a stream built later can get the id of one that is gone.
        self._failures_logged: set[tuple[MotionStreamConnector, _StreamCall]] = set()
        # Cleanups started from callbacks that cannot await them, kept so
        # they are not garbage-collected while they run.
        self._cleanups: set[asyncio.Future[None]] = set()
        # The connection of the stream that last wrote a target to a motion
        # group and was closed since. A stream restarted for the same
        # connection finds its robot where that one left it.
        self._stream_identity_at_close_by_prim_path: dict[str, StreamIdentity] = {}

    def on_frame(self, _event: carb.events.IEvent) -> None:
        # Once per rendered frame, after its physics steps: the streams
        # refresh the measured state their replies carry, and articulations
        # that have been idle for a while go to sleep (stops PhysX's per-frame
        # transform writeback for a robot at rest; the next sample wakes them).
        self._frame += 1
        for stream in list(self.streams.values()):
            self._run_for_stream(stream, _StreamCall.FRAME, stream.on_frame)
            self._run_for_stream(
                stream, _StreamCall.IDLE_SLEEP, stream.maybe_sleep_when_idle
            )

    def on_pre_physics_step(self, step_s: float, *_context: object) -> None:
        # Isaac Sim 5.1 passes the step length only, 6.x adds a step context.
        streams = list(self.streams.values())
        step_start_s = self._clock()
        self._pace.note_step(step_s, step_start_s, self._frame)
        self._wait_limits.start_step(step_s, step_start_s, self._frame)
        # Every playback moves on before any target is written, so one
        # robot's failing write cannot hold back another robot's controller.
        for stream in streams:
            # The clock is read anew: a stream before this one may have
            # waited for its commands, and a state stream is placed by it.
            step = PlaybackStep(
                step_s, self._clock(), self._frame, self._pace, self._wait_limits
            )
            self._run_for_stream(
                stream, _StreamCall.ADVANCE_PLAYBACK, stream.advance_playback, step
            )
        for stream in streams:
            self._run_for_stream(
                stream, _StreamCall.APPLY_STEP_TARGETS, stream.apply_step_targets
            )

    def _run_for_stream(
        self,
        stream: MotionStreamConnector,
        stream_call: _StreamCall,
        call: Callable[..., None],
        *args: object,
    ) -> None:
        """Run one stream's part of a physics step or frame; log its failure once.

        These run on every step and frame, so a failure is logged once per
        stream and call rather than every time.
        """
        try:
            call(*args)
        # Broad on purpose: whatever one stream raises, the streams after it
        # must still get their turn.
        except Exception as error:
            key = (stream, stream_call)
            if key in self._failures_logged:
                return
            self._failures_logged.add(key)
            carb.log_error(
                f"{stream_call.value} failed for "
                f"{stream.motion_group.identifier}: {error}\n"
                + "".join(traceback.format_exception(error))
            )

    def _subscribe_physics_steps(self) -> None:
        # SimulationManager forgets every callback when a stage opens or
        # closes, so an id from before may stand for nothing. Registering anew
        # each time is the only way to be sure the callback exists.
        self._unsubscribe_physics_steps()
        self._physics_step_callback_id = SimulationManager.register_callback(
            self.on_pre_physics_step, event=IsaacEvents.PRE_PHYSICS_STEP
        )

    def _unsubscribe_physics_steps(self) -> None:
        callback_id = self._physics_step_callback_id
        self._physics_step_callback_id = None
        if callback_id is None:
            return
        try:
            SimulationManager.deregister_callback(callback_id)
        except Exception as error:
            # Isaac Sim 5.1 raises a bare Exception for an id it has dropped
            # itself; 6.x only warns. Either way the callback is gone, and the
            # streams still have to be closed after this.
            carb.log_info(f"Physics step callback was already removed: {error}")

    def on_stage_changed(self) -> None:
        """A stage opened or closed.

        SimulationManager has dropped its callbacks and counts its ids anew,
        so the id kept here may soon be somebody else's callback.
        Deregistering it later would remove that one.

        Streams still open are closed: without the callback no target reaches
        PhysX any more, and their motion groups belong to the stage that is
        gone. The next PLAY builds them anew against the current stage.
        """
        self._physics_step_callback_id = None
        # Dropped at once: stop_streams may wait for the lock, and no frame
        # must run on the streams of the stage that is gone meanwhile.
        self._apply_update_sub = None
        self._forget_closed_streams()
        if self.streams:
            self._start_cleanup(self.stop_streams())

    def _forget_closed_streams(self) -> None:
        """The next streams set their joints with their first target.

        After a stop, a pause or a stage change the robot does not stand
        where a stream left it: it was reset, or NOVA's robot has moved on.
        """
        self._stream_identity_at_close_by_prim_path.clear()

    def _start_cleanup(self, cleanup: Coroutine[Any, Any, None]) -> None:
        task = asyncio.ensure_future(cleanup)
        self._cleanups.add(task)
        task.add_done_callback(self._cleanups.discard)

    def on_timeline_stop(self) -> None:
        """Tell every stream the timeline stopped, while the stage is still live.

        Synchronous on purpose: stop_streams() is scheduled as a task and runs
        a frame or more later, by which time each stream has missed the frame
        the stop gave it.
        """
        self._forget_closed_streams()
        for stream in list(self.streams.values()):
            try:
                stream.wake_for_reset()
            except Exception as error:
                carb.log_warn(
                    f"Could not wake {stream.motion_group.identifier} for the "
                    f"timeline reset: {error}"
                )

    @property
    def _stage(self) -> Usd.Stage:
        return omni.usd.get_context().get_stage()

    def _get_prim(self, prim_path: Sdf.Path | str) -> Usd.Prim:
        if isinstance(prim_path, str):
            prim_path = Sdf.Path(prim_path)
        prim = self._stage.GetPrimAtPath(prim_path)
        if not prim.IsValid():
            raise ValueError(f"Prim at path {prim_path} is not valid")
        return prim

    def has_motion_group(self, motion_group_prim_path: str) -> bool:
        return is_prim_motion_group(self._get_prim(motion_group_prim_path))

    def get_motion_group_configuration(
        self,
        motion_group_prim_path: Sdf.Path | str,
    ) -> MotionGroupConfiguration | None:
        return get_motion_group_configuration_from_prim(
            self._get_prim(motion_group_prim_path)
        )

    def get_all_motion_group_prim_paths(self) -> list[str]:
        return get_scene_motion_group_prim_paths(include_prims_without_api=False)

    def get_connectable_motion_group_prim_paths(self) -> list[str]:
        """Stage motion groups assigned to a controller, whether their stream is live or not."""
        return [
            motion_group_prim_path
            for motion_group_prim_path in self.get_all_motion_group_prim_paths()
            if self._is_connectable(motion_group_prim_path)
        ]

    def _is_connectable(self, motion_group_prim_path: str) -> bool:
        configuration = self.get_motion_group_configuration(motion_group_prim_path)
        return (
            configuration is not None
            and configuration.motion_stream_configuration.is_connectable
        )

    def _get_motion_group_stream(
        self, motion_group_prim_path: str
    ) -> MotionStreamConnector | None:
        return self.streams.get(motion_group_prim_path, None)

    @staticmethod
    def _stream_identity(configuration: MotionStreamConfiguration) -> StreamIdentity:
        return StreamIdentity(
            configuration.host,
            configuration.cell,
            configuration.controller,
            configuration.motion_group,
        )

    def _find_stream_connector(
        self, configuration: MotionStreamConfiguration
    ) -> MotionStreamConnector | None:
        """Connector serving *configuration*, whether it is live yet or not."""
        identity = self._stream_identity(configuration)
        for connector in self.streams.values():
            if self._stream_identity(connector.configuration) == identity:
                return connector
        return None

    def _find_streamable_prim_path(
        self, configuration: MotionStreamConfiguration
    ) -> str | None:
        """Stage motion group that *configuration* would stream from.

        Same eligibility as ``_collect_streamable_configurations``: matched by
        connection identity, enabled for simulation, and fully assigned. None
        means nothing in this scene ever streams that connection (a real
        controller, or a robot deliberately not simulated).
        """
        identity = self._stream_identity(configuration)
        for motion_group_prim_path in self.get_all_motion_group_prim_paths():
            try:
                candidate = self.get_motion_group_configuration(motion_group_prim_path)
            except Exception:
                continue
            if candidate is None or not candidate.enabled:
                continue
            candidate_stream = candidate.motion_stream_configuration
            if not candidate_stream.is_connectable:
                continue
            if self._stream_identity(candidate_stream) == identity:
                return motion_group_prim_path
        return None

    def is_stream_live(self, configuration: MotionStreamConfiguration) -> bool:
        """Whether joint state is flowing for *configuration*'s motion group."""
        connector = self._find_stream_connector(configuration)
        return connector is not None and connector.is_live

    def has_streamable_motion_group(
        self, configuration: MotionStreamConfiguration
    ) -> bool:
        """Whether a robot in the scene is set up to follow *configuration*.

        False for a real controller or a robot not enabled for simulation -
        those never stream, so a missing stream is not a problem to report.
        """
        return self._find_streamable_prim_path(configuration) is not None

    async def ensure_stream_live(
        self,
        configuration: MotionStreamConfiguration,
        timeout_s: float = _STREAM_READY_TIMEOUT_S,
    ) -> bool:
        """Wait until *configuration*'s motion stream carries joint state.

        Streams are only built on the timeline PLAY event, and ``start_streams``
        probes every host over the network first, so for several seconds after
        play there is no live connection yet. Anything that drives the robot
        through the backend (trajectory execution) started in that window moves
        the robot in NOVA while the articulation in the scene is not listening
        yet - which is why such a move used to need a stop/play cycle to show
        up. Awaiting this first makes the move land in the scene as well.

        Returns False when no stream can be established (timeline stopped, not
        simulated, host unreachable): that is informational, callers are free to
        proceed - a real controller has no stream to wait for in the first
        place, and those cases return without waiting.
        """
        if self.is_stream_live(configuration):
            return True
        if not self.timeline.is_playing():
            # Streams exist only while the timeline plays, and playing is the
            # caller's decision. An external joint stream opened while paused
            # would hold NOVA's controller: its replies wait for physics steps.
            return False
        motion_group_prim_path = self._find_streamable_prim_path(configuration)
        if motion_group_prim_path is None:
            carb.log_info(
                f"No simulated motion group streams {configuration.cell}/"
                f"{configuration.controller}/{configuration.motion_group} - "
                f"nothing to wait for."
            )
            return False
        # Only wait when something is actually on its way: a start_streams pass
        # in flight (it probes every host before opening anything), or a
        # connector that exists and is still connecting.
        if self._streams_starting or self._find_stream_connector(configuration):
            if await self._wait_for_live_stream(configuration, timeout_s):
                return True
            if not self.timeline.is_playing():
                return False
        # PLAY never brought this one up (host was unreachable back then, or the
        # motion group was assigned afterwards). Rebuild THIS stream only:
        # start_streams() recreates every other robot's stream as a side effect.
        if not await self._restart_stream(motion_group_prim_path):
            return False
        return await self._wait_for_live_stream(
            configuration, _STREAM_RESTART_TIMEOUT_S
        )

    async def _wait_for_live_stream(
        self, configuration: MotionStreamConfiguration, timeout_s: float
    ) -> bool:
        """Poll per frame - the stream comes up from tasks driven by the app loop."""
        app = omni.kit.app.get_app()
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            await app.next_update_async()
            if self.is_stream_live(configuration):
                return True
            if not self.timeline.is_playing():
                return False
            if not self._is_stream_on_its_way(configuration):
                # Its open failed and it was dropped: nothing left to wait for.
                return False
        return False

    def _is_stream_on_its_way(self, configuration: MotionStreamConfiguration) -> bool:
        return (
            self._streams_starting
            or self.stream_action_lock.locked()
            or self._find_stream_connector(configuration) is not None
        )

    async def _restart_stream(self, motion_group_prim_path: str) -> bool:
        async with self.stream_action_lock:
            try:
                await self._recreate_stream(motion_group_prim_path)
            except Exception as ex:
                carb.log_warn(
                    f"Could not start the motion stream for "
                    f"{motion_group_prim_path}: {ex}"
                )
                return False
            self._subscribe_joint_application()
        return True

    async def create_motion_group(
        self, configuration: MotionGroupConfiguration
    ) -> None:
        async with self.motion_group_lock:
            try:
                await configuration.check_connection()
            except Exception as ex:
                # Chained, so a caller can recover the API status instead of
                # reading it out of the message text.
                raise RuntimeError(
                    f"Connection validation failed {ex} ({ex.__class__.__name__})"
                ) from ex

            configuration.apply_to_prim(self._stage)

    async def update_motion_group_stream_configuration(
        self,
        motion_group_prim_path: str,
        motion_stream_configuration: MotionStreamConfiguration,
    ) -> None:
        async with self.motion_group_lock:
            old_configuration = self.get_motion_group_configuration(
                motion_group_prim_path
            )
            if old_configuration is None:
                raise RuntimeError(
                    f"Configuration of {motion_group_prim_path} not found"
                )

            updated_configuration = deepcopy(old_configuration)
            updated_configuration.motion_stream_configuration = (
                motion_stream_configuration
            )
            try:
                await updated_configuration.check_connection()
            except Exception as ex:
                raise RuntimeError(
                    f"Connection validation failed {ex} ({ex.__class__.__name__})"
                ) from ex

            updated_configuration.apply_to_prim(self._stage)

        # Create new stream from config if exists
        async with self.stream_action_lock:
            motion_stream = self._get_motion_group_stream(motion_group_prim_path)
            if motion_stream is None:
                return

            # Store for new stream starting state
            was_streaming = (
                motion_stream.stream is not None and motion_stream.stream.streaming
            )

            await self._remove_stream(motion_group_prim_path)
            if not updated_configuration.enabled:
                carb.log_verbose(
                    f"Motion group {motion_group_prim_path} is not enabled, skipping stream creation"
                )
                return

            motion_stream = await self._create_stream(motion_group_prim_path)
            if was_streaming:
                await self._start_stream(motion_stream)

    async def remove_motion_group(self, motion_group_prim_path: str) -> None:
        async with self.motion_group_lock:
            if not self.has_motion_group(motion_group_prim_path):
                raise RuntimeError(f"MotionGroup {motion_group_prim_path} not found")

            await self._remove_stream(motion_group_prim_path)

            prim: Usd.Prim = self._get_prim(motion_group_prim_path)
            prim.RemoveAPI(wb_schema.MotionGroupAPI)

    def _collect_streamable_configurations(
        self,
    ) -> list[tuple[str, MotionGroupConfiguration]]:
        """Stage motion groups that are enabled for simulation and fully assigned."""
        candidates: list[tuple[str, MotionGroupConfiguration]] = []
        for motion_group_prim_path in self.get_all_motion_group_prim_paths():
            try:
                configuration = get_motion_group_configuration_from_prim(
                    self._get_prim(motion_group_prim_path)
                )
            except Exception as ex:
                carb.log_error(
                    f"Failed to read motion group {motion_group_prim_path}. {ex}"
                )
                continue

            if configuration is None:
                continue

            if not configuration.enabled:
                # Info, not verbose: verbose is off by default, and this is the
                # first thing one looks for when a robot does not stream.
                carb.log_info(
                    f"Skipping stream for {motion_group_prim_path}: "
                    f"not enabled for simulation."
                )
                continue

            if not configuration.motion_stream_configuration.is_connectable:
                carb.log_warn(
                    f"Skipping stream for {motion_group_prim_path}: not assigned to a "
                    f"virtual controller (missing host/cell/controller/motion_group)."
                )
                continue

            candidates.append((motion_group_prim_path, configuration))
        return candidates

    async def _probe_connections(
        self, candidates: list[tuple[str, MotionGroupConfiguration]]
    ) -> list[str]:
        """Probe every candidate concurrently; return the reachable prim paths.

        Each probe waits on a network round trip with a multi-second timeout, so
        serially this grew with the robot count and one dead host stalled every
        robot behind it.
        """
        if not candidates:
            return []

        results = await asyncio.gather(
            *(configuration.check_connection() for _, configuration in candidates),
            return_exceptions=True,
        )

        reachable: list[str] = []
        for (motion_group_prim_path, configuration), result in zip(candidates, results):
            if isinstance(result, asyncio.CancelledError):
                # Playback was aborted while probing; do not swallow it.
                raise result
            if isinstance(result, BaseException):
                host = configuration.motion_stream_configuration.host
                carb.log_warn(
                    f"Skipping stream for {motion_group_prim_path}: host "
                    f"'{host}' is not reachable ({result})."
                )
                continue
            reachable.append(motion_group_prim_path)
        return reachable

    async def start_streams(self):
        self._streams_starting = True
        try:
            await self._start_streams()
        finally:
            self._streams_starting = False

    async def _start_streams(self):
        async with self.stream_action_lock:
            candidates = self._collect_streamable_configurations()
            reachable = await self._probe_connections(candidates)
            if not self.timeline.is_playing():
                # Paused or stopped while the hosts were probed. The next
                # Play opens the streams.
                reachable = []
            for motion_group_prim_path in reachable:
                try:
                    await self._recreate_stream(motion_group_prim_path)
                except Exception as ex:
                    carb.log_error(f"Failed to stream {motion_group_prim_path}. {ex}")

            self._subscribe_joint_application()

    async def _recreate_stream(self, motion_group_prim_path: str) -> None:
        """A new stream connector for the motion group, started.

        Always new, so that the MotionGroup reflects the articulation as it is
        now: articulations may have been connected or disconnected since the
        last run. One that fails to start is not left behind, or
        ensure_stream_live would wait on a stream that never opens.
        """
        await self._remove_stream(motion_group_prim_path)
        stream = await self._create_stream(
            motion_group_prim_path, check_connection=False
        )
        try:
            await self._start_stream(stream)
        except Exception:
            await self._remove_stream(motion_group_prim_path)
            raise

    def _subscribe_joint_application(self) -> None:
        """Per-frame and per-physics-step hubs; without them no target reaches PhysX."""
        if not self.streams:
            return
        if self._apply_update_sub is None:
            self._apply_update_sub = (
                omni.kit.app.get_app()
                .get_update_event_stream()
                .create_subscription_to_pop(
                    self.on_frame,
                    name="wandelbots.omni.motion_group_apply_pending",
                )
            )
        self._subscribe_physics_steps()

    async def stop_streams(self):
        """Close and forget every stream.

        Removing the connector, not just closing its websocket, matters
        beyond bookkeeping: each connector's MotionGroup holds the Usd.Stage
        it was built against, so a connector left in streams keeps that
        stage resident and, once _apply_update_sub gets recreated by a later
        start_streams(), still runs its per-frame update loop against it.
        """
        async with self.stream_action_lock:
            self._apply_update_sub = None
            self._unsubscribe_physics_steps()
            self._failures_logged.clear()
            # The streams, not the stage's motion groups: a stream whose prim was
            # deleted or whose stage was replaced must close too, or an external
            # joint stream holds NOVA.
            for motion_group_prim_path in list(self.streams):
                try:
                    await self._remove_stream(motion_group_prim_path)
                except Exception as ex:
                    carb.log_error(
                        f"Failed to stop stream {motion_group_prim_path}. {ex}"
                    )
            self._forget_closed_streams()

    async def _create_stream(
        self, motion_group_prim_path: str, check_connection: bool = True
    ) -> MotionStreamConnector:
        """Build the stream connector for *motion_group_prim_path*.

        ``check_connection=False`` is for callers that already probed (see
        ``_probe_connections``); the probe's only side effect is refreshing
        ``connector.api_configuration``, which ``__init__`` and ``open()`` set anyway.
        """
        if self._get_motion_group_stream(motion_group_prim_path):
            raise RuntimeError(
                f"{motion_group_prim_path} is already created. Please delete it first to create a new stream"
            )
        try:
            configuration = self.get_motion_group_configuration(motion_group_prim_path)
            if configuration is None:
                raise ValueError(f"{motion_group_prim_path} is not a motion group")
            # The robot of another controller may stand anywhere, so only a
            # stream for the same connection finds its robot where it was left.
            left_in_place = self._stream_identity_at_close_by_prim_path.get(
                motion_group_prim_path
            ) == self._stream_identity(configuration.motion_stream_configuration)
            stream = MotionStreamConnector(
                motion_group=MotionGroup(self._stage, configuration),
                place_first_target=not left_in_place,
            )
            if check_connection:
                await stream.check_connection()
        except Exception as e:
            raise RuntimeError(f"Unable to connect stream: {str(e)}") from e
        self.streams[motion_group_prim_path] = stream
        return stream

    async def _start_stream(self, stream_connector: MotionStreamConnector) -> None:
        if not self.timeline.is_playing():
            raise RuntimeError("Simulation has to be playing first")

        try:
            carb.log_info(f"Opening {stream_connector.motion_group.identifier} stream")
            articulation = stream_connector.motion_group.articulation
            if articulation is None:
                raise ValueError("its prim resolves to no articulation")
            articulation.initialize()
            task = asyncio.create_task(stream_connector.open())

            def _on_open_done(completed_task: asyncio.Task) -> None:
                if completed_task.cancelled():
                    return
                exception = completed_task.exception()
                if exception is None:
                    return
                traceback_str = "".join(
                    traceback.format_exception(
                        type(exception), exception, exception.__traceback__
                    )
                )
                carb.log_error(
                    f"Stream {stream_connector.motion_group.identifier} failed: {exception}"
                )
                carb.log_verbose(traceback_str)
                if isinstance(exception, MissingCycleTimeError):
                    # A robot that stands still with only a log line to say
                    # why looks like a broken scene. The warning is long, so
                    # it stays until the user closes it.
                    nm.post_notification(
                        f"{stream_connector.motion_group.identifier} does not "
                        f"follow NOVA. {exception}",
                        hide_after_timeout=False,
                        status=nm.NotificationStatus.WARNING,
                    )
                self._start_cleanup(self._drop_stream(stream_connector))

            task.add_done_callback(_on_open_done)
        except Exception as e:
            raise RuntimeError(
                f"Failed to start motion_group {stream_connector.motion_group.identifier}: {str(e)}",
            ) from e

        carb.log_info(f"Stream {stream_connector.motion_group.identifier} started")

    async def _drop_stream(self, stream_connector: MotionStreamConnector) -> None:
        """Forget a stream whose open failed.

        Left behind it would never connect, and ensure_stream_live would wait
        for it every time.
        """
        async with self.stream_action_lock:
            for motion_group_prim_path, candidate in list(self.streams.items()):
                if candidate is not stream_connector:
                    continue
                try:
                    await self._remove_stream(motion_group_prim_path)
                except RuntimeError as error:
                    carb.log_warn(
                        f"Could not drop the stream of {motion_group_prim_path} "
                        f"after its open failed: {error}"
                    )

    async def _stop_stream(self, stream_connector: MotionStreamConnector) -> None:
        try:
            await stream_connector.close()
        except Exception as e:
            raise RuntimeError(
                f"Stream {stream_connector.motion_group.identifier} could not be stopped: {str(e)}",
            ) from e
        carb.log_info(f"Stream:{stream_connector.motion_group.identifier} stopped")

    async def _remove_stream(self, motion_group_prim_path: str) -> None:
        # Popped without a stage lookup, which raises for a deleted prim.
        stream_connector = self.streams.pop(motion_group_prim_path, None)
        if not stream_connector:
            return
        self._remember_stream_identity_at_close(
            motion_group_prim_path, stream_connector
        )
        self._forget_logged_failures(stream_connector)

        # Closed even before its websocket exists: open() may still be waiting
        # for NOVA, and a stream it opened after this would hold NOVA forever.
        try:
            await self._stop_stream(stream_connector)
        except (RuntimeError, asyncio.CancelledError):
            # Still running, also when the caller was cancelled during the
            # close: kept, so that a later stop can reach it.
            self.streams[motion_group_prim_path] = stream_connector
            raise
        finally:
            # After the close, so that nothing here can keep the stream open.
            self._hold_position_after_close(stream_connector)

    def _remember_stream_identity_at_close(
        self, motion_group_prim_path: str, stream_connector: MotionStreamConnector
    ) -> None:
        if stream_connector.has_applied_target:
            self._stream_identity_at_close_by_prim_path[motion_group_prim_path] = (
                self._stream_identity(stream_connector.configuration)
            )

    def _forget_logged_failures(self, stream_connector: MotionStreamConnector) -> None:
        for stream_call in _StreamCall:
            self._failures_logged.discard((stream_connector, stream_call))

    def _hold_position_after_close(
        self, stream_connector: MotionStreamConnector
    ) -> None:
        """A stream still running overwrites the held target on its next step."""
        try:
            stream_connector.hold_position()
        # Broad on purpose: whatever the write raises, the close's own error
        # must reach the caller.
        except Exception as error:
            carb.log_warn(
                f"Could not hold {stream_connector.motion_group.identifier} "
                f"in place: {error}"
            )


_motion_group_service = MotionGroupService()


def get_motion_group_service() -> MotionGroupService:
    return _motion_group_service
