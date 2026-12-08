"""ReconnectingWebsocket on the background loop, driven from the test's loop.

websockets.connect hands out fake connections, so no network is involved.
"""

import asyncio
import contextlib
from collections.abc import AsyncIterator, Coroutine
from typing import Any
from unittest import mock

import omni.kit.test

import wandelbots.omni.core.networks.reconnecting_websocket as reconnecting_websocket
from wandelbots.omni.core.networks import (
    ReconnectingWebsocket,
    get_background_event_loop,
    stop_background_event_loop,
)

from .test_fixtures import start_patch

_SIMULATION_STATE = "simulation state"
_TOKEN = "secret"


class _FakeConnection:
    """A websocket connection without a network. Its methods run on the
    background loop: the test feeds in what NOVA sends and takes out what the
    stream sent."""

    def __init__(self):
        self._incoming: asyncio.Queue[str | Exception] = asyncio.Queue()
        self._outgoing: asyncio.Queue[str] = asyncio.Queue()

    async def recv(self) -> str:
        message = await self._incoming.get()
        if isinstance(message, Exception):
            raise message
        return message

    async def send(self, message: str) -> None:
        self._outgoing.put_nowait(message)
        # A real send waits on the socket, and other tasks run meanwhile.
        await asyncio.sleep(0)

    async def feed(self, message: str | Exception) -> None:
        """An exception drops the connection."""
        self._incoming.put_nowait(message)

    async def next_sent(self) -> str:
        return await self._outgoing.get()


async def _on_background_loop(coroutine: Coroutine[Any, Any, Any]) -> Any:
    """Run *coroutine* where the websocket lives and wait for its result."""
    future = asyncio.run_coroutine_threadsafe(coroutine, get_background_event_loop())
    return await asyncio.wait_for(asyncio.wrap_future(future), timeout=1.0)


class TestReconnectingWebsocketOnItsOwnLoop(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self.connections = [_FakeConnection(), _FakeConnection()]
        self._unused_connections = iter(self.connections)
        # Raised by the next connects and connect callbacks, one each.
        self.connect_errors: list[Exception] = []
        self.on_connect_errors: list[Exception] = []
        self.connect_headers: list[dict[str, str] | None] = []
        self.events: list[str] = []
        self.received: asyncio.Queue[str] = asyncio.Queue()
        websockets_module = start_patch(
            self, mock.patch.object(reconnecting_websocket, "websockets")
        )
        websockets_module.connect = self._fake_connect
        # A connection that drops or fails is logged as an error, and Kit
        # fails a test run on any logged error.
        self.log_error = start_patch(
            self, mock.patch.object(reconnecting_websocket.carb, "log_error")
        )
        # No second of waiting before every reconnect.
        start_patch(
            self,
            mock.patch.object(
                reconnecting_websocket, "RECONNECT_WAIT", lambda _state: 0.0
            ),
        )
        self.websocket = ReconnectingWebsocket(
            "ws://nova.invalid/external-joints-stream",
            on_receive=self._on_receive,
            token=_TOKEN,
            loop=get_background_event_loop(),
            on_connect=self._on_connect,
            on_disconnect=self._on_disconnect,
        )

    async def tearDown(self):
        if self.websocket.streaming:
            await self.websocket.close()

    @contextlib.asynccontextmanager
    async def _fake_connect(
        self, uri: str, additional_headers: dict[str, str] | None = None
    ) -> AsyncIterator[_FakeConnection]:
        self.connect_headers.append(additional_headers)
        if self.connect_errors:
            raise self.connect_errors.pop(0)
        yield next(self._unused_connections)

    async def _on_connect(self) -> None:
        self.events.append("connect")
        if self.on_connect_errors:
            raise self.on_connect_errors.pop(0)
        await self.websocket.send(_SIMULATION_STATE)

    async def _on_receive(self, message: str) -> None:
        self.events.append(f"receive {message}")
        self.received.put_nowait(message)

    async def _on_disconnect(self) -> None:
        self.events.append("disconnect")

    def _logged_errors(self) -> list[str]:
        return [call.args[0] for call in self.log_error.call_args_list]

    async def test_the_connect_callback_runs_before_anything_is_received(self):
        """NOVA sends nothing before it has the simulation's state. Here its
        command is there before the connect, and is still received after."""
        connection = self.connections[0]
        await _on_background_loop(connection.feed("command"))

        await self.websocket.open()
        await _on_background_loop(self.received.get())
        sent = await _on_background_loop(connection.next_sent())

        self.assertEqual(["connect", "receive command"], self.events)
        self.assertEqual(_SIMULATION_STATE, sent)

    async def test_the_token_is_sent_with_the_connect(self):
        await self.websocket.open()
        await _on_background_loop(self.connections[0].next_sent())

        headers = self.connect_headers[0]
        self.assertEqual(f"Bearer {_TOKEN}", headers["Authorization"])

    async def test_a_send_from_another_loop_reaches_the_connection(self):
        await self.websocket.open()
        connection = self.connections[0]
        await _on_background_loop(connection.next_sent())

        await self.websocket.send("reply")

        self.assertEqual("reply", await _on_background_loop(connection.next_sent()))

    async def test_a_reconnect_sends_the_state_again_on_the_new_connection(self):
        """The send loop of the dropped connection must not take the messages
        meant for the new one."""
        await self.websocket.open()
        dropped, replacement = self.connections
        await _on_background_loop(dropped.next_sent())

        await _on_background_loop(dropped.feed(ConnectionError("dropped")))
        sent_after_reconnect = await _on_background_loop(replacement.next_sent())
        await self.websocket.send("reply")
        sent_reply = await _on_background_loop(replacement.next_sent())

        self.assertEqual(_SIMULATION_STATE, sent_after_reconnect)
        self.assertEqual("reply", sent_reply)
        self.assertEqual(["connect", "disconnect", "connect"], self.events)

    async def test_a_dropped_connection_is_logged(self):
        await self.websocket.open()
        dropped, replacement = self.connections
        await _on_background_loop(dropped.next_sent())

        await _on_background_loop(dropped.feed(ConnectionError("dropped")))
        await _on_background_loop(replacement.next_sent())

        errors = self._logged_errors()
        self.assertEqual(1, len(errors))
        self.assertIn("dropped", errors[0])

    async def test_a_connect_that_fails_is_tried_again(self):
        self.connect_errors.append(OSError("connection refused"))

        await self.websocket.open()
        sent = await _on_background_loop(self.connections[0].next_sent())

        self.assertEqual(_SIMULATION_STATE, sent)
        self.assertEqual(2, len(self.connect_headers))
        self.assertIn("connection refused", self._logged_errors()[0])

    async def test_a_connect_callback_that_raises_ends_in_a_new_connection(self):
        """Without the state NOVA sends nothing, so the connection is of no
        use."""
        self.on_connect_errors.append(RuntimeError("no state to report"))

        await self.websocket.open()
        sent = await _on_background_loop(self.connections[1].next_sent())

        self.assertEqual(_SIMULATION_STATE, sent)
        self.assertEqual(["connect", "disconnect", "connect"], self.events)
        self.assertIn("no state to report", self._logged_errors()[0])

    async def test_the_disconnect_callback_has_run_when_close_returns(self):
        await self.websocket.open()
        await _on_background_loop(self.connections[0].next_sent())

        await self.websocket.close()

        self.assertEqual(["connect", "disconnect"], self.events)

    async def test_a_websocket_whose_loop_has_stopped_closes_at_once(self):
        """Queued on a stopped loop the close would never run, and its caller
        would wait for it for ever."""
        await self.websocket.open()
        await _on_background_loop(self.connections[0].next_sent())
        stop_background_event_loop()

        await asyncio.wait_for(self.websocket.close(), timeout=1.0)

        self.assertFalse(self.websocket.streaming)

    async def test_nothing_is_sent_on_a_loop_that_has_stopped(self):
        stop_background_event_loop()

        with self.assertRaisesRegex(RuntimeError, "not running"):
            await asyncio.wait_for(self.websocket.send("reply"), timeout=1.0)
