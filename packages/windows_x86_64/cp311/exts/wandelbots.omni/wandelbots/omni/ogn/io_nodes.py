"""What the six IO nodes share: finding the robot's NOVA instance and IO
source, watching an IO, writing one without waiting in ``compute``, and the
nodes' ``compute`` and ``release`` themselves."""

import asyncio
import concurrent.futures
import threading
from collections.abc import Callable
from typing import Any, NamedTuple, Optional

import carb
import omni.timeline
import usdrt.Sdf
from omni.graph.action_core import get_interface
from omni.kit.async_engine import run_coroutine

from wandelbots.omni.manipulators import (
    MotionGroupConfiguration,
    get_motion_group_service,
)
from wandelbots.omni.nova_sdk import io as nova_io
from wandelbots.omni.nova_sdk.errors import NovaSdkError
from wandelbots.omni.nova_sdk.io import (
    RETRY_FIRST_SECONDS,
    RETRY_MAX_SECONDS,
    IoNotFound,
    IoPlainValue,
    IoSource,
    IoValueType,
    IoWatch,
    next_retry_delay,
)

timeline = omni.timeline.get_timeline_interface()


class InputValues(NamedTuple):
    """The bool, int and float inputs of a write node."""

    value_bool: bool
    value_int: int
    value_float: float


def set_outputs(outputs: Any, value: IoPlainValue) -> None:
    """Set the output of *value*'s type."""
    # bool first: a bool is an int too.
    if isinstance(value, bool):
        outputs.value_bool = value
    elif isinstance(value, int):
        outputs.value_int = value
    else:
        outputs.value_float = value


class IoNodeState:
    """The robot and IO a node uses. ``bus`` nodes use the bus IOs of the
    robot's cell, the others its controller's IOs."""

    bus = False

    def __init__(self):
        self.robot_prim: Optional[usdrt.Sdf.Path] = None
        self.io_id: Optional[str] = None
        self.robot_config: Optional[MotionGroupConfiguration] = None
        # Set with the robot, before start().
        self.host = ""
        self.secure = False
        self.source = IoSource("")
        self._reported_problem: Optional[str] = None

    def is_new_problem(self, problem: Optional[str]) -> bool:
        """Whether *problem* differs from the one asked about last. A robot
        that cannot be used is tried again by every compute; None once it can."""
        if problem == self._reported_problem:
            return False
        self._reported_problem = problem
        return True

    def update(self, robot: list[usdrt.Sdf.Path], io_id: str) -> None:
        """Follow the node's inputs. Raises ValueError for a robot without a
        configuration."""
        if not robot:
            raise ValueError("Robot prim is not set")
        if robot[0] == self.robot_prim and io_id == self.io_id:
            return
        if io_id is None:
            raise ValueError("IO is None")
        # Also when the new robot cannot be used. The inputs are kept only once
        # they work, so a failed update is tried again by the next compute.
        self.stop()
        self.robot_prim = None
        self.io_id = None
        self.robot_config = get_motion_group_service().get_motion_group_configuration(
            robot[0].pathString
        )
        if self.robot_config is None:
            raise ValueError(
                f"No robot configuration found for {robot[0]}. Make sure to create a robot for the selected prim"
            )
        if not self.robot_config.enabled:
            carb.log_verbose(f"Motion group for {robot[0]} is disabled.")
            self.robot_prim, self.io_id = robot[0], io_id
            return
        stream = self.robot_config.motion_stream_configuration
        self.host, self.secure = stream.host, stream.secure_connection
        self.source = IoSource(stream.cell, None if self.bus else stream.controller)
        self.start(io_id)
        self.robot_prim, self.io_id = robot[0], io_id

    def start(self, io_id: str) -> None:
        """Called once the robot and IO are known and enabled."""

    def stop(self) -> None:
        """Let go of the IO ``start`` took."""

    def reset(self) -> None:
        self.robot_prim = None
        self.io_id = None
        self._reported_problem = None
        self.stop()

    @property
    def enabled(self) -> bool:
        return self.robot_config is not None and self.robot_config.enabled


class WatchingState(IoNodeState):
    """Watches the IO. Values come a few frames after ``start``."""

    def __init__(self):
        super().__init__()
        self.io_watch: Optional[IoWatch] = None
        self._reported_failure: Optional[str] = None

    def start(self, io_id: str) -> None:
        self.io_watch = nova_io.watch(self.host, self.secure, self.source, [io_id])

    def stop(self) -> None:
        if self.io_watch is not None:
            self.io_watch.close()
        self.io_watch = None
        self._reported_failure = None

    def value(self) -> Optional[IoPlainValue]:
        if self.io_watch is None or self.io_id is None:
            return None
        return self.io_watch.value(self.io_id)

    def take_change(self) -> Optional[IoPlainValue]:
        if self.io_watch is None:
            return None
        change = self.io_watch.take_change()
        return None if change is None else change[1]

    def new_failure(self) -> Optional[str]:
        """Why the IO is not watched, when that differs from the reason
        returned last. A failed watch stays failed for many frames."""
        failure = self.io_watch.failure if self.io_watch is not None else None
        if failure == self._reported_failure:
            return None
        self._reported_failure = failure
        return failure


class WritingState(IoNodeState):
    """Writes the IO without waiting in ``compute``.

    The IO's type is looked up in the background, and again after a failure,
    until the timeline stops. An IO the controller does not have is not
    looked up again until the next PLAY, like a watch of one. Until the type
    is known nothing is written. The
    values go to the IO's sender in ``nova_sdk.io``, which every node writing
    that IO shares. Every value handed over is sent, also one equal to the
    last: another node, the NOVA UI or a program may have changed the IO
    meanwhile.
    """

    def __init__(self):
        super().__init__()
        # compute may run off Kit's main thread, the lookup runs on it.
        self._lock = threading.Lock()
        self.value_type: Optional[IoValueType] = None
        # Raised with every new IO and every reset; a lookup of an older one
        # is dropped.
        self._generation = 0
        self._type_lookup: Optional[asyncio.Future | concurrent.futures.Future] = None
        # The generation and stop count the running lookup was started for.
        self._type_lookup_started_for = (0, 0)
        self._io_is_unknown = False

    def start(self, io_id: str) -> None:
        self._look_up_type(io_id)

    def stop(self) -> None:
        with self._lock:
            self._generation += 1
            self.value_type = None
            self._io_is_unknown = False

    @property
    def io_is_unknown(self) -> bool:
        """The controller or cell has no such IO. Stays until the node lets
        go of the IO, as it does while the timeline does not play."""
        with self._lock:
            return self._io_is_unknown

    def write(self, inputs: InputValues) -> Optional[IoPlainValue]:
        """The input of the IO's type, sent in the background. None while the
        type is not known."""
        io_id = self.io_id
        if io_id is None:
            return None
        with self._lock:
            value_type = self.value_type
        if value_type is None:
            self._look_up_type(io_id)
            return None
        value = pick_input(inputs, value_type)
        nova_io.write_in_background(self.host, self.secure, self.source, io_id, value)
        return value

    def _look_up_type(self, io_id: str) -> None:
        """Start a lookup unless one runs for this IO. One that ended without
        a type, as at a stop, is started again by the next write."""
        with self._lock:
            if self._io_is_unknown:
                return
            looking_for = (self._generation, nova_io.stop_count())
            lookup = self._type_lookup
            running = lookup is not None and not lookup.done()
            if running and self._type_lookup_started_for == looking_for:
                return
            self._type_lookup_started_for = looking_for
            self._type_lookup = run_coroutine(self._type_of_io(*looking_for, io_id))

    def _is_current(self, generation: int, stops: int) -> bool:
        return generation == self._generation and stops == nova_io.stop_count()

    async def _type_of_io(self, generation: int, stops: int, io_id: str) -> None:
        host, secure, source = self.host, self.secure, self.source
        delay = RETRY_FIRST_SECONDS
        logged: Optional[str] = None
        while self._is_current(generation, stops):
            try:
                value_type = await nova_io.value_type(host, secure, source, io_id)
            except IoNotFound as error:
                self._give_up_unknown_io(generation, str(error))
                return
            except NovaSdkError as error:
                # Each reason once, not with every retry.
                if str(error) != logged:
                    logged = str(error)
                    carb.log_warn(
                        f"{self.robot_prim}: the type of IO {io_id} is not known, "
                        f"trying again: {error}"
                    )
                await asyncio.sleep(delay)
                delay = next_retry_delay(delay, RETRY_MAX_SECONDS)
                continue
            with self._lock:
                # A later update may have picked another IO or robot meanwhile.
                if generation == self._generation:
                    self.value_type = value_type
            return

    def _give_up_unknown_io(self, generation: int, reason: str) -> None:
        with self._lock:
            # A later update may have picked another IO or robot meanwhile.
            if generation != self._generation:
                return
            self._io_is_unknown = True
        carb.log_warn(
            f"{self.robot_prim}: {reason}. Nothing is written to it; "
            "it is looked up again at the next PLAY"
        )


def pick_input(inputs: InputValues, value_type: IoValueType) -> IoPlainValue:
    if value_type == IoValueType.BOOL:
        return inputs.value_bool
    if value_type == IoValueType.INTEGER:
        return inputs.value_int
    return inputs.value_float


def _exec_in_enabled() -> bool:
    return bool(get_interface().get_execution_enabled("inputs:exec_in"))


def _fire_exec_out() -> None:
    get_interface().set_execution_enabled("outputs:exec_out")


def _compute(db: Any, state: IoNodeState, step: Callable[[], bool]) -> bool:
    """What every IO node does first: let go of the IO while the timeline
    does not play, follow the robot and IO inputs, then run *step*."""
    if not timeline.is_playing():
        state.reset()
        return False
    if len(db.inputs.robot) == 0:
        db.log_error("Robot root prim not defined")
        return False
    try:
        state.update(db.inputs.robot, db.inputs.io_id)
        state.is_new_problem(None)
        if not state.enabled:
            return False
        return step()
    except ValueError as error:
        # Most likely a robot without configuration, which fails every frame.
        if state.is_new_problem(str(error)):
            db.log_warn(str(error))
        return False
    except NovaSdkError as error:
        db.log_error(str(error))
        return False


def compute_read(db: Any, state: WatchingState) -> bool:
    """Read IO and Read Bus IO: the IO's latest value, never waiting."""

    def read() -> bool:
        if not _exec_in_enabled():
            return False
        # None until the first value came.
        value = state.value()
        _warn_new_failure(db, state)
        if value is None:
            return False
        set_outputs(db.outputs, value)
        _fire_exec_out()
        return True

    return _compute(db, state, read)


def compute_on_change(db: Any, state: WatchingState) -> bool:
    """On IO Change and On Bus IO Change: one change per compute, oldest
    first, as they came."""
    kind = "Bus IO" if state.bus else "IO"

    def take_change() -> bool:
        value = state.take_change()
        _warn_new_failure(db, state)
        if value is None:
            return False
        carb.log_info(f"New {kind} value {value}")
        set_outputs(db.outputs, value)
        _fire_exec_out()
        return True

    return _compute(db, state, take_change)


def _warn_new_failure(db: Any, state: WatchingState) -> None:
    failure = state.new_failure()
    if failure:
        db.log_warn(failure)


def compute_write(db: Any, state: WritingState) -> bool:
    """Write IO and Write Bus IO: hand the input of the IO's type to the
    node's sender and pass it on. While the type is not known the node waits
    in a latent state, computed every frame, and writes and fires exec_out
    once it is, so the downstream nodes wait too. It then writes the inputs
    of that frame, not those of the frame that triggered it. It keeps waiting
    through a pause and writes after PLAY; a stop ends the wait, and so does
    an IO the controller does not have."""
    if timeline.is_stopped():
        _end_waiting()
    return _compute(db, state, lambda: _write_inputs(db, state))


def _write_inputs(db: Any, state: WritingState) -> bool:
    waiting = bool(get_interface().get_latent_state())
    if not waiting and not _exec_in_enabled():
        return False
    if state.io_is_unknown:
        _end_waiting()
        return False
    inputs = InputValues(
        bool(db.inputs.value_bool),
        int(db.inputs.value_int),
        float(db.inputs.value_float),
    )
    # Never waits for NOVA; the write goes out in the background.
    written = state.write(inputs)
    if written is None:
        if not waiting:
            get_interface().start_latent_state()
        # As in Kit's own latent nodes (OgnCountdown, OgnDelay): a compute
        # that starts or goes on waiting succeeded.
        return True
    if waiting:
        get_interface().end_latent_state()
    set_outputs(db.outputs, written)
    _fire_exec_out()
    return True


def _end_waiting() -> None:
    if get_interface().get_latent_state():
        get_interface().end_latent_state()


def release(database: Any, node: Any) -> None:
    """Let go of the node's watch or writes when Kit removes the node."""
    state: IoNodeState = database.per_instance_internal_state(node)
    state.reset()


def update_node_version(node: Any, old_version: int, new_version: int) -> bool:
    """Take a node saved at an older version of its type at the new one.

    The attributes did not change between versions, so nothing is migrated.
    Returning True tells OmniGraph the node is upgraded; it then runs and
    saves the node at the new version. A node saved by a newer release is
    left alone.
    """
    if old_version >= new_version:
        return False
    carb.log_info(
        f"{node.get_prim_path()}: upgraded from version {old_version} to {new_version}"
    )
    return True
