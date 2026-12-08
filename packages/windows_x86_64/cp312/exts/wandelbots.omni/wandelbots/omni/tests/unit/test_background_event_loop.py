import asyncio
import concurrent.futures
import importlib
import threading
from collections.abc import Coroutine
from typing import Any
from unittest import mock

import omni.kit.test

import wandelbots.omni.core.networks.background_event_loop as background_event_loop
from wandelbots.omni.core.networks import (
    get_background_event_loop,
    stop_background_event_loop,
)

_CALLERS = 8


async def _current_thread() -> threading.Thread:
    return threading.current_thread()


async def _answer() -> int:
    return 42


async def _fail() -> None:
    raise ValueError("bad message")


async def _wait_for_ever() -> None:
    await asyncio.Event().wait()


def _schedule(coroutine: Coroutine[Any, Any, Any]) -> concurrent.futures.Future:
    return asyncio.run_coroutine_threadsafe(coroutine, get_background_event_loop())


async def _on_background_loop(coroutine: Coroutine[Any, Any, Any]) -> Any:
    return await asyncio.wait_for(asyncio.wrap_future(_schedule(coroutine)), 2.0)


class TestBackgroundEventLoop(omni.kit.test.AsyncTestCase):
    async def test_every_call_returns_the_same_loop(self):
        self.assertIs(get_background_event_loop(), get_background_event_loop())

    async def test_coroutines_run_on_a_daemon_thread_of_their_own(self):
        thread = await _on_background_loop(_current_thread())

        self.assertIsNot(threading.current_thread(), thread)
        self.assertTrue(thread.daemon)
        self.assertEqual("wandelbots.omni.background_event_loop", thread.name)

    async def test_a_coroutine_scheduled_on_it_runs_to_its_result(self):
        self.assertEqual(42, await _on_background_loop(_answer()))

    async def test_a_coroutine_that_raises_does_not_end_the_loop(self):
        with self.assertRaisesRegex(ValueError, "bad message"):
            await _on_background_loop(_fail())

        self.assertEqual(42, await _on_background_loop(_answer()))

    async def test_first_calls_from_several_threads_get_one_loop(self):
        stop_background_event_loop()
        all_at_once = threading.Barrier(_CALLERS)
        loops: list[asyncio.AbstractEventLoop] = []

        def first_call() -> None:
            all_at_once.wait(timeout=2.0)
            loops.append(get_background_event_loop())

        callers = [threading.Thread(target=first_call) for _ in range(_CALLERS)]
        for caller in callers:
            caller.start()
        for caller in callers:
            caller.join(timeout=2.0)

        self.assertEqual(_CALLERS, len(loops))
        self.assertEqual(1, len({id(loop) for loop in loops}))

    async def test_a_re_imported_module_keeps_the_running_loop(self):
        """Kit re-imports the extension's modules when it reloads it."""
        loop = get_background_event_loop()

        importlib.reload(background_event_loop)

        self.assertIs(loop, background_event_loop.get_background_event_loop())

    async def test_a_stopped_loop_no_longer_runs(self):
        loop = get_background_event_loop()

        stop_background_event_loop()

        self.assertFalse(loop.is_running())

    async def test_stopping_cancels_what_still_runs_on_the_loop(self):
        """Left running, the tasks of an extension that was reloaded would
        pile up with every reload."""
        waiting = _schedule(_wait_for_ever())
        # Scheduled after it, so the one that waits has become a task by now.
        await _on_background_loop(_answer())

        stop_background_event_loop()

        self.assertTrue(waiting.cancelled())

    async def test_the_call_after_a_stop_starts_a_new_loop(self):
        """A stopped loop takes work and never runs it."""
        stopped = get_background_event_loop()
        stop_background_event_loop()

        loop = get_background_event_loop()

        self.assertIsNot(stopped, loop)
        self.assertEqual(42, await _on_background_loop(_answer()))

    async def test_a_loop_that_cannot_be_created_fails_the_start(self):
        """Instead of leaving its caller, Kit's main thread, waiting forever."""
        stop_background_event_loop()

        with (
            mock.patch.object(
                asyncio, "new_event_loop", side_effect=OSError("no socket pair")
            ),
            # The thread reports its own error as well.
            mock.patch.object(threading, "excepthook"),
            self.assertRaisesRegex(RuntimeError, "was not created"),
        ):
            get_background_event_loop()

    async def test_a_start_that_failed_does_not_keep_the_next_one_from_working(self):
        stop_background_event_loop()
        with (
            mock.patch.object(
                asyncio, "new_event_loop", side_effect=OSError("no socket pair")
            ),
            mock.patch.object(threading, "excepthook"),
            self.assertRaises(RuntimeError),
        ):
            get_background_event_loop()

        self.assertEqual(42, await _on_background_loop(_answer()))
