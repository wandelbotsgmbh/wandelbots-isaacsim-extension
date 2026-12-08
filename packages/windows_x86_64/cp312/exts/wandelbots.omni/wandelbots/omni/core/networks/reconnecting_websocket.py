import asyncio
import inspect
import weakref
from collections.abc import Awaitable, Callable, Coroutine
from typing import Any, Protocol

import carb
import websockets
from tenacity import RetryCallState, retry, wait_exponential
from wandelbots.omni.utils.api import get_base_headers

# How long a connection that dropped or failed waits before the next one.
RECONNECT_WAIT = wait_exponential(multiplier=1, min=1, max=10)

# A close waits this long for its connection to end. A peer that is gone
# answers no closing handshake.
CLOSE_TIMEOUT_S = 5.0


class _Connection(Protocol):
    """What this module uses of a websockets connection. Its class is named
    differently in the websockets generations this extension has to run on."""

    async def recv(self) -> websockets.Data: ...

    async def send(self, message: websockets.Data) -> None: ...


def _log_retry_state(state: RetryCallState) -> None:
    outcome = state.outcome
    error = outcome.exception() if outcome else None
    carb.log_error(
        f"Connection error #{state.attempt_number} ({error}) {outcome}. Reconnecting in {state.upcoming_sleep}s"
    )


def _reconnect_wait(state: RetryCallState) -> float:
    # Looked up on every retry, so that tests can replace the wait.
    return RECONNECT_WAIT(state)


def _to_header_params(headers):
    signature = inspect.signature(websockets.connect)
    kwargs = {}
    # newer websockets versions only accept additional_headers
    if "additional_headers" in signature.parameters:
        kwargs["additional_headers"] = headers
    elif "extra_headers" in signature.parameters:
        kwargs["extra_headers"] = headers
    return kwargs


class ReconnectingWebsocket:
    def __init__(
        self,
        uri: str,
        on_receive: Callable[[str], Awaitable[Any]],
        token: str | None = None,
        *,
        loop: asyncio.AbstractEventLoop | None = None,
        on_connect: Callable[[], Awaitable[Any]] | None = None,
        on_disconnect: Callable[[], Awaitable[Any]] | None = None,
    ):
        """With *loop*, every websocket task runs on that loop, and open(),
        close() and send() can be awaited from any other loop. *on_connect*
        runs after every connect, reconnects included, before the first
        message is received. *on_disconnect* runs when a connection ends,
        dropped or closed, before any reconnect."""
        self._stream_lifecycle_lock = asyncio.Lock()
        self.websocket_uri = uri
        self.websocket_additional_headers = get_base_headers(token)
        self.on_receive = on_receive
        self._loop = loop
        self._on_connect = on_connect
        self._on_disconnect = on_disconnect
        self._streaming_task: asyncio.Task | None = None
        self._send_task: asyncio.Task | None = None
        self._send_queue: asyncio.Queue[websockets.Data] = asyncio.Queue()

    @property
    def streaming(self):
        return self._streaming_task is not None

    async def open(self) -> None:
        await self._run_on_own_loop(self._open())

    async def close(self) -> None:
        """Returns once the connection has ended and on_disconnect has run."""
        if self._own_loop_has_stopped():
            # Its tasks ended with the loop, and a close queued there would
            # never run.
            self._streaming_task = None
            self._send_task = None
            return
        await self._run_on_own_loop(self._close())

    async def send(self, message: websockets.Data) -> None:
        await self._run_on_own_loop(self._enqueue(message))

    def _own_loop_has_stopped(self) -> bool:
        return self._loop is not None and not self._loop.is_running()

    async def _run_on_own_loop(self, coroutine: Coroutine[Any, Any, None]) -> None:
        # The lock, the queue and the tasks belong to one loop; asyncio objects
        # used from a second loop raise.
        if self._loop is None or self._loop is asyncio.get_running_loop():
            await coroutine
            return
        if not self._loop.is_running():
            # Work queued on a stopped loop never runs, and its caller would
            # wait for it for ever.
            coroutine.close()
            raise RuntimeError(f"The event loop of {self.websocket_uri} is not running")
        future = asyncio.run_coroutine_threadsafe(coroutine, self._loop)
        await asyncio.wrap_future(future, loop=asyncio.get_running_loop())

    async def _open(self) -> None:
        async with self._stream_lifecycle_lock:
            if self.streaming:
                carb.log_warn(f"{self.websocket_uri} is already open")
                return
            self._streaming_task = asyncio.create_task(self._connect())

    async def _close(self) -> None:
        async with self._stream_lifecycle_lock:
            if self._streaming_task is None:
                carb.log_warn(f"{self.websocket_uri} is already closed")
                return
            carb.log_verbose(f"Closing ws {self.websocket_uri}")
            tasks = [self._streaming_task]
            if self._send_task is not None:
                tasks.append(self._send_task)
            self._streaming_task = None
            self._send_task = None
            self._send_queue = asyncio.Queue()
            for task in tasks:
                task.cancel()
            await self._wait_for_end(tasks)

    async def _wait_for_end(self, tasks: list[asyncio.Task]) -> None:
        # A close called from on_receive runs in the streaming task, which
        # cannot wait for itself.
        others = [task for task in tasks if task is not asyncio.current_task()]
        if not others:
            return
        _, still_running = await asyncio.wait(others, timeout=CLOSE_TIMEOUT_S)
        if still_running:
            carb.log_warn(
                f"{self.websocket_uri} did not end within {CLOSE_TIMEOUT_S} s "
                "of its close"
            )

    @retry(before_sleep=_log_retry_state, wait=_reconnect_wait, reraise=False)
    async def _connect(self) -> None:
        carb.log_verbose(f"Opening websocket connection to {self.websocket_uri}")
        kwargs = _to_header_params(self.websocket_additional_headers)
        async with websockets.connect(self.websocket_uri, **kwargs) as websocket:
            carb.log_verbose(f"Start listening {self.websocket_uri}")
            self._restart_send_loop(websocket)
            try:
                await self._receive_loop(websocket)
            finally:
                await self._notify_disconnect()

    async def _receive_loop(self, websocket: _Connection) -> None:
        if self._on_connect is not None:
            await self._on_connect()
        while True:
            data = await websocket.recv()
            await self.on_receive(
                data.decode("utf-8") if isinstance(data, bytes) else data
            )

    async def _notify_disconnect(self) -> None:
        if self._on_disconnect is not None:
            await self._on_disconnect()

    def _restart_send_loop(self, websocket: _Connection) -> None:
        """One send loop per connection: the previous one would take queued
        messages and hand them to the socket that went away."""
        if self._send_task is not None:
            self._send_task.cancel()
        self._send_task = asyncio.create_task(
            self._start_send_loop(weakref.ref(websocket))
        )

    async def _start_send_loop(
        self, websocket: "weakref.ReferenceType[_Connection]"
    ) -> None:
        while True:
            message = await self._send_queue.get()
            connection = websocket()
            if connection is None:
                carb.log_info(f"Websocket closed. {message!r} will be discarded")
                return
            try:
                await connection.send(message)
            except Exception as ex:
                carb.log_error(f"Failed to send message. {ex}")

    async def _enqueue(self, message: websockets.Data) -> None:
        await self._send_queue.put(message)
