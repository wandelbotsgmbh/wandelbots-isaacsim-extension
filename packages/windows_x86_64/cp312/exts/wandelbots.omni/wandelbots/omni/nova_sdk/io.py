"""Controller and bus IOs through nova-sim-sdk's ``IoService``, for the IO
graph nodes.

``watch`` returns at once, and ``IoWatch.value`` and ``IoWatch.take_change``
never wait, so a node calls them in ``compute``. Values are plain ``bool``,
``int`` and ``float``, as ``nova_sim_sdk.IoValue.value`` gives them.

One ``InstanceIo`` per NOVA instance holds one ``IoService``, which every
watch of that instance shares. Over TLS the service takes its token from the
instance's ``SignIn`` (``IoService.from_sign_in``), which the instance's motion
streams share, and renews it itself. What the extension adds:

- ``InstanceIo._load_providers``: lists the portals before the service takes
  its first token, so the session knows a cloud host's provider.
- ``IoWatch._poll``: a subscription the instance refused is begun again at
  most every ``AUTH_RETRY_SECONDS``; one that failed for another reason is
  begun again after a growing delay, except an unknown IO, which stays until
  the next PLAY.
- ``InstanceIo.write_in_background``: one sender per IO, shared by every
  node that writes it, so the value handed over last is the one that lands.
- ``pause_all`` and ``resume_all``: the streams stop while the timeline does
  not play, and writes still waiting are dropped. A watch keeps its last
  values meanwhile, but the IO nodes drop their watches when they compute
  while the timeline does not play.
"""

import asyncio
import concurrent.futures
import math
import threading
import time
import weakref
from collections import deque
from collections.abc import Awaitable, Callable, Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, Optional, TypeVar

import carb
import nova_sim_sdk
from omni.kit.async_engine import run_coroutine

from wandelbots.omni.nova_sdk.errors import NovaSdkError, describe
from wandelbots.omni.nova_sdk.hosts import address_to_send, normalize_host

if TYPE_CHECKING:
    from wandelbots.omni.nova_sdk.session import Session

IoPlainValue = bool | int | float
# The SDK's type of an IO's value. io.io_descriptions.IOValueType is another
# enum, of the NOVA API client's IO descriptions; the two do not compare equal.
IoValueType = nova_sim_sdk.IoValueType
# A subscription the instance refused is made again at most this often. The
# sign-in renews a refused token once by itself; a subscription refused after
# that fails again until the user signs in anew.
AUTH_RETRY_SECONDS = 10.0
# A subscription that failed for another reason is begun again after this
# long, then after twice as long each time, up to the maximum. A controller
# still restarting at PLAY answers a little later.
RETRY_FIRST_SECONDS = 1.0
RETRY_MAX_SECONDS = 10.0

T = TypeVar("T")


def next_retry_delay(delay: float, maximum: float) -> float:
    """The delay after *delay* in a retry that doubles up to *maximum*."""
    return min(delay * 2, maximum)


def same_value(first: IoPlainValue, second: IoPlainValue) -> bool:
    """Whether two IO values are the same. Analog values are compared with a
    tolerance, and NaN counts as the same as NaN."""
    if not isinstance(first, float) and not isinstance(second, float):
        return first == second
    if math.isnan(first) or math.isnan(second):
        return math.isnan(first) and math.isnan(second)
    return math.isclose(first, second, rel_tol=1e-9, abs_tol=1e-9)


class IoNotFound(NovaSdkError):
    """The controller or the cell has no IO of that id."""


@dataclass(frozen=True)
class IoSource:
    cell: str
    # None for the bus IOs of the cell.
    controller: Optional[str] = None

    def __str__(self) -> str:
        return f"{self.cell}/{self.controller or 'bus'}"

    def begin_subscribe(
        self, service: nova_sim_sdk.IoService, ios: list[str]
    ) -> nova_sim_sdk.IoSubscription:
        if self.controller is None:
            return service.begin_subscribe_bus(self.cell, ios)
        return service.begin_subscribe_controller(self.cell, self.controller, ios)

    async def write(
        self, service: nova_sim_sdk.IoService, values: Mapping[str, IoPlainValue]
    ) -> None:
        if self.controller is None:
            await service.write_bus_async(self.cell, dict(values))
            return
        await service.write_controller_async(self.cell, self.controller, dict(values))

    async def list_ios(
        self, service: nova_sim_sdk.IoService
    ) -> list[nova_sim_sdk.IoDescription]:
        if self.controller is None:
            return await service.list_bus_ios_async(self.cell)
        return await service.list_controller_ios_async(self.cell, self.controller)


class IoWatch:
    """IOs of one source that a node watches. Close it, or let go of it, to
    stop watching.

    It keeps the last value of each IO, so a value stays readable while the
    streams pause or the service is made again.
    """

    def __init__(self, instance: "InstanceIo", source: IoSource, ios: list[str]):
        self.source = source
        self.ios = list(ios)
        self._instance = weakref.ref(instance)
        self._subscription: Optional[nova_sim_sdk.IoSubscription] = None
        self._values: dict[str, IoPlainValue] = {}
        # Differences found when a new subscription's first values came in,
        # handed out before its own changes.
        self._pending: deque[tuple[str, IoPlainValue]] = deque()
        self._subscribed = False
        self._failure: Optional[str] = None
        self._begun_at_monotonic_seconds = 0.0
        self._retry_at_monotonic_seconds: Optional[float] = None
        self._retry_delay_seconds = RETRY_FIRST_SECONDS
        self.is_closed = False

    def __del__(self):
        self.close()

    def value(self, io: str) -> Optional[IoPlainValue]:
        """The latest value of *io*, or None while none came yet."""
        if io not in self.ios:
            raise ValueError(f"{io} is not watched")
        self._poll()
        subscription = self._subscription
        if subscription is not None and self._subscribed:
            try:
                latest = subscription.value(io)
            except nova_sim_sdk.NovaError:
                # A failed subscription has no value; the last one stays and
                # the next poll reports why.
                latest = None
            if latest is not None:
                self._values[io] = latest.value
        return self._values.get(io)

    def take_change(self) -> Optional[tuple[str, IoPlainValue]]:
        """The oldest change not taken yet, as ``(io, value)``, or None."""
        self._poll()
        if self._pending:
            return self._pending.popleft()
        subscription = self._subscription
        if subscription is None or not self._subscribed:
            return None
        change = subscription.take_change()
        if change is None:
            return None
        self._values[change.io] = change.value.value
        return change.io, change.value.value

    @property
    def is_subscribed(self) -> bool:
        self._poll()
        return self._subscribed

    @property
    def failure(self) -> Optional[str]:
        """Why the IOs are not watched, such as an unknown IO or a refused
        token, or None."""
        self._poll()
        return self._failure

    def close(self) -> None:
        self.is_closed = True
        self._retry_at_monotonic_seconds = None
        self._end()

    def begin(self, service: nova_sim_sdk.IoService) -> None:
        """Subscribe on *service*, instead of a subscription made before."""
        self._end()
        if self.is_closed:
            return
        self._begun_at_monotonic_seconds = time.monotonic()
        self._retry_at_monotonic_seconds = None
        try:
            self._subscription = self.source.begin_subscribe(service, self.ios)
        except nova_sim_sdk.NovaError as error:
            self.fail_to_connect(describe(error))

    def fail_to_connect(self, message: str) -> None:
        self._fail(message)
        self._schedule_retry()

    def pause(self) -> None:
        self._subscribed = False
        if self._subscription is None:
            return
        try:
            self._subscription.pause()
        except nova_sim_sdk.NovaError:
            # A failed subscription has nothing to pause; resume makes a new one.
            pass

    def resume(self) -> None:
        # The values read on resume are newer than the changes not taken
        # before the pause.
        self._pending.clear()
        subscription = self._subscription
        if subscription is not None:
            try:
                self._drop_changes(subscription)
                subscription.resume()
                return
            except nova_sim_sdk.NovaError:
                # A failed or closed subscription cannot resume; make a new one.
                pass
        self._restart()

    def _restart(self) -> None:
        instance = self._instance()
        if instance is not None:
            instance.begin_watch(self)

    @staticmethod
    def _drop_changes(subscription: nova_sim_sdk.IoSubscription) -> None:
        while subscription.take_change() is not None:
            pass

    def _end(self) -> None:
        subscription, self._subscription = self._subscription, None
        self._subscribed = False
        if subscription is None:
            return
        try:
            subscription.close()
        except nova_sim_sdk.NovaError as error:
            # Closing must not fail a node release or a dropped watch.
            carb.log_warn(f"IOs {self.ios} of {self.source}: {describe(error)}")

    def _poll(self) -> None:
        subscription = self._subscription
        if subscription is None:
            self._retry_if_due()
            return
        try:
            status = subscription.state()
        except nova_sim_sdk.NovaError as error:
            self._on_failed(describe(error), None)
            return
        if status.state == nova_sim_sdk.SubscriptionState.SUBSCRIBED:
            self._on_subscribed()
        elif status.state == nova_sim_sdk.SubscriptionState.FAILED:
            self._on_failed(status.error or "the subscription failed", status.reason)

    def _on_subscribed(self) -> None:
        if self._subscribed:
            return
        self._subscribed = True
        self._failure = None
        self._retry_delay_seconds = RETRY_FIRST_SECONDS
        self._take_initial_values()

    def _on_failed(self, message: str, reason: Optional[object]) -> None:
        self._subscribed = False
        self._fail(message)
        if reason == nova_sim_sdk.StreamReason.AUTH:
            self._retry_refused()
            return
        self._end()
        # An IO the controller does not have is not there a second later.
        if reason != nova_sim_sdk.StreamReason.NOT_FOUND:
            self._schedule_retry()

    def _retry_refused(self) -> None:
        instance = self._instance()
        if instance is None or instance.paused:
            return
        # Measured from when the subscription began, so a refused one is
        # begun again at most that often.
        if time.monotonic() - self._begun_at_monotonic_seconds >= AUTH_RETRY_SECONDS:
            self._restart()

    def _schedule_retry(self) -> None:
        self._retry_at_monotonic_seconds = time.monotonic() + self._retry_delay_seconds
        self._retry_delay_seconds = next_retry_delay(
            self._retry_delay_seconds, RETRY_MAX_SECONDS
        )

    def _retry_if_due(self) -> None:
        due_at = self._retry_at_monotonic_seconds
        if self.is_closed or due_at is None or time.monotonic() < due_at:
            return
        instance = self._instance()
        if instance is None or instance.paused:
            return
        instance.begin_watch(self)

    def _take_initial_values(self) -> None:
        subscription = self._subscription
        if subscription is None:
            return
        for io, value in subscription.initial_values().items():
            if io in self._values and not same_value(self._values[io], value.value):
                self._pending.append((io, value.value))
            self._values[io] = value.value

    def _fail(self, message: str) -> None:
        if self._failure != message:
            carb.log_warn(f"IOs {self.ios} of {self.source}: {message}")
        self._failure = message


class InstanceIo:
    """The IOs of one NOVA instance, on one ``IoService``."""

    def __init__(self, host: str, secure: bool, session: "Session"):
        # As configured: normalize_host is for comparing hosts only.
        self.host = host
        self.secure = secure
        self.session = session
        self.paused = False
        self._service: Optional[nova_sim_sdk.IoService] = None
        self._watches: weakref.WeakSet[IoWatch] = weakref.WeakSet()
        # A node adds its watch from the thread it computes on while the
        # timeline handler and the connection go through them on the main one.
        self._watches_lock = threading.Lock()
        # A Task, or a concurrent Future when a node computes off the main thread.
        self._connecting: Optional[asyncio.Future | concurrent.futures.Future] = None
        self._no_service_reason: Optional[str] = None
        # Nodes may compute off Kit's main thread, the senders run on it.
        self._writes_lock = threading.Lock()
        self._waiting_writes: dict[tuple[IoSource, str], IoPlainValue] = {}
        self._writing: set[tuple[IoSource, str]] = set()
        self._connecting_lock = threading.Lock()
        self._closed = False

    def watch(self, source: IoSource, ios: list[str]) -> IoWatch:
        """Watch *ios* of *source*. Returns at once; values come later."""
        if not ios:
            raise ValueError("No IOs to watch")
        watch = IoWatch(self, source, ios)
        with self._watches_lock:
            self._watches.add(watch)
        if not self.paused:
            self.begin_watch(watch)
        return watch

    def _open_watches(self) -> list[IoWatch]:
        with self._watches_lock:
            return list(self._watches)

    def pause(self) -> None:
        """Stop the streams and drop the writes still waiting; the watches
        keep their IOs and last values."""
        with self._writes_lock:
            self.paused = True
            self._waiting_writes.clear()
        for watch in self._open_watches():
            watch.pause()

    def resume(self) -> None:
        self.paused = False
        for watch in self._open_watches():
            watch.resume()

    async def write(self, source: IoSource, values: Mapping[str, IoPlainValue]) -> None:
        """Write *values* to *source*. Raises NovaSdkError when it fails."""

        await self._call(lambda service: source.write(service, values))

    def write_in_background(
        self, source: IoSource, io: str, value: IoPlainValue
    ) -> None:
        """Write *value* to *io* without waiting. While a write to *io* is
        under way, the value handed over last waits and replaces any value
        waiting before it. Dropped while paused."""
        key = (source, io)
        with self._writes_lock:
            if self.paused:
                return
            self._waiting_writes[key] = value
            if key in self._writing:
                return
            self._writing.add(key)
        run_coroutine(self._send_waiting(key))

    def _take_waiting_write(self, key: tuple[IoSource, str]) -> Optional[IoPlainValue]:
        with self._writes_lock:
            value = self._waiting_writes.pop(key, None)
            if value is None:
                self._writing.discard(key)
            return value

    async def _send_waiting(self, key: tuple[IoSource, str]) -> None:
        source, io = key
        try:
            while (value := self._take_waiting_write(key)) is not None:
                # A sender that outlives a pause goes on after PLAY: a value
                # waiting then was handed over after the pause dropped the rest.
                if self.paused:
                    continue
                await self._write_logged(source, io, value)
        except BaseException:
            # A cancelled connection ends the sender too; the next value
            # handed over starts a new one.
            with self._writes_lock:
                self._writing.discard(key)
            raise

    async def _write_logged(
        self, source: IoSource, io: str, value: IoPlainValue
    ) -> None:
        try:
            await self.write(source, {io: value})
        except NovaSdkError as error:
            carb.log_error(f"Failed to write IO {io} of {source}: {error}")

    async def value_type(self, source: IoSource, io: str) -> IoValueType:
        """Raises IoNotFound for an IO *source* does not have."""

        for description in await self._call(source.list_ios):
            if description.io == io:
                return description.value_type
        raise IoNotFound(f"{source} has no IO {io}")

    def close(self) -> None:
        with self._writes_lock:
            self._waiting_writes.clear()
        for watch in self._open_watches():
            watch.close()
        with self._connecting_lock:
            self._closed = True
            if self._connecting is not None:
                self._connecting.cancel()
                self._connecting = None
        self._service = None

    async def _call(self, call: Callable[[nova_sim_sdk.IoService], Awaitable[T]]) -> T:
        await self._connected()
        if self._service is None:
            raise NovaSdkError(self._no_service_message())
        try:
            return await call(self._service)
        except nova_sim_sdk.NovaError as error:
            raise NovaSdkError(describe(error)) from error

    def _no_service_message(self) -> str:
        return f"No IO service for {self.host}"

    def _start_connecting(self) -> None:
        # The service runs on Kit's main loop, from whichever thread a node
        # computes on.
        with self._connecting_lock:
            if self._closed:
                return
            if self._connecting is None or self._connecting.done():
                self._connecting = run_coroutine(self._connect())

    async def _connected(self) -> None:
        if self._service is not None:
            return
        self._start_connecting()
        connecting = self._connecting
        if isinstance(connecting, concurrent.futures.Future):
            await asyncio.wrap_future(connecting)
        elif connecting is not None:
            await connecting

    async def _connect(self) -> None:
        # Blocks while the SDK refreshes an expiring token.
        service = await asyncio.to_thread(self._make_service)
        if self._closed:
            return
        if service is None:
            for watch in self._open_watches():
                watch.fail_to_connect(self._no_service_message())
            return
        self._service = service
        self._no_service_reason = None
        if not self.paused:
            for watch in self._open_watches():
                watch.begin(service)

    def _load_providers(self) -> None:
        """The sign-in takes the token from the resolver, which knows a
        cloud host's provider only once the portals were listed. A node may
        be the first to ask after startup or a sign-out, so list them here,
        on the worker thread, the way any other first token lookup does."""
        if not self.secure or self.session.providers.is_loaded:
            return
        # Imported here: the instances API builds on this package.
        from wandelbots.omni.instances.instances_api import get_instances_api

        get_instances_api().get_auth_config_id_from_host(self.host)

    def _make_service(self) -> Optional[nova_sim_sdk.IoService]:
        try:
            self._load_providers()
            sign_in = self.session.sign_in_for(self.host, self.secure)
            if sign_in is None:
                return nova_sim_sdk.IoService(
                    nova_sim_sdk.NovaTarget(
                        host=address_to_send(self.host), secure=False
                    )
                )
            return nova_sim_sdk.IoService.from_sign_in(sign_in)
        except nova_sim_sdk.NovaError as error:
            self._log_no_service(describe(error))
        except NovaSdkError as error:
            self._log_no_service(str(error))
        return None

    def _log_no_service(self, reason: str) -> None:
        # Tried again and again while the user is signed out; each reason once.
        if reason != self._no_service_reason:
            carb.log_error(f"No IO service for {self.host}: {reason}")
        self._no_service_reason = reason

    def begin_watch(self, watch: IoWatch) -> None:
        """Subscribe *watch* now, or once the service is made."""
        if self._service is not None:
            watch.begin(self._service)
        else:
            self._start_connecting()


_instances: dict[tuple[str, bool], InstanceIo] = {}
# Nodes compute off the main thread while the timeline handler pauses and closes.
_state_lock = threading.RLock()


@dataclass
class _TimelineState:
    # Streaming until the first pause or stop, so a node that subscribes while
    # the simulation already runs gets values.
    paused: bool = False
    # Set by close_all until the next resume_all.
    closed: bool = False
    stops: int = 0


_timeline = _TimelineState()


def instance_io(host: str, secure: bool) -> InstanceIo:
    """The IOs of the instance at *host*, made on first use. Raises
    NovaSdkError after close_all, until the timeline plays again."""
    key = (normalize_host(host), secure)
    with _state_lock:
        if _timeline.closed:
            raise NovaSdkError("The IOs are closed")
        instance = _instances.get(key)
        if instance is None:
            # Imported here: the session module builds on the instances models.
            from wandelbots.omni.nova_sdk.session import session

            instance = InstanceIo(host, secure, session())
            if _timeline.paused:
                instance.pause()
            _instances[key] = instance
        return instance


def watch(host: str, secure: bool, source: IoSource, ios: list[str]) -> IoWatch:
    return instance_io(host, secure).watch(source, ios)


async def write(
    host: str, secure: bool, source: IoSource, values: Mapping[str, IoPlainValue]
) -> None:
    await instance_io(host, secure).write(source, values)


def write_in_background(
    host: str, secure: bool, source: IoSource, io: str, value: IoPlainValue
) -> None:
    instance_io(host, secure).write_in_background(source, io, value)


async def value_type(host: str, secure: bool, source: IoSource, io: str) -> IoValueType:
    return await instance_io(host, secure).value_type(source, io)


def stop_count() -> int:
    """How often the IOs were paused or closed. Work in the background that
    started before it changed ends, so nothing is sent while stopped."""
    return _timeline.stops


def pause_all() -> None:
    """End every stream while the timeline does not play."""
    with _state_lock:
        _timeline.paused = True
        _timeline.stops += 1
        instances = list(_instances.values())
    for instance in instances:
        instance.pause()


def resume_all() -> None:
    with _state_lock:
        _timeline.paused = False
        _timeline.closed = False
        instances = list(_instances.values())
    for instance in instances:
        instance.resume()


def close_all() -> None:
    """End every watch and service, on extension shutdown."""
    with _state_lock:
        instances = list(_instances.values())
        _instances.clear()
        _timeline.paused = False
        _timeline.closed = True
        _timeline.stops += 1
    for instance in instances:
        instance.close()
