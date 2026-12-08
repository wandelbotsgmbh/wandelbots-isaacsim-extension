"""An asyncio event loop on its own thread, for network work that cannot wait
for Kit's frame loop."""

import asyncio
import threading

_THREAD_NAME = "wandelbots.omni.background_event_loop"

# What still runs on the loop gets this long to end when the loop is stopped.
_STOP_TIMEOUT_S = 2.0

_creation_lock = threading.Lock()
_background_event_loop: asyncio.AbstractEventLoop | None = None


class _BackgroundEventLoopThread(threading.Thread):
    def __init__(self) -> None:
        super().__init__(name=_THREAD_NAME, daemon=True)
        # An attribute, so that a re-imported module can find the loop again.
        self.loop: asyncio.AbstractEventLoop | None = None
        self._runs_or_failed = threading.Event()

    def run(self) -> None:
        try:
            # Created on this thread: a Windows loop created on the main thread
            # takes the process's signal wake-up away from Kit's own loop.
            loop = asyncio.new_event_loop()
        except Exception:
            # No loop will ever run, and the starter must not wait for one.
            self._runs_or_failed.set()
            raise
        self.loop = loop
        # Set by the loop itself: only a running loop takes work from other
        # threads.
        loop.call_soon(self._runs_or_failed.set)
        try:
            loop.run_forever()
        finally:
            loop.close()

    def start_and_wait_for_loop(self) -> asyncio.AbstractEventLoop:
        self.start()
        self._runs_or_failed.wait()
        if self.loop is None:
            raise RuntimeError("The background event loop was not created")
        return self.loop


def get_background_event_loop() -> asyncio.AbstractEventLoop:
    """The one background loop, started on first use.

    Kit runs its own loop once per rendered frame, so a message that arrives
    there waits up to a frame. Coroutines scheduled here run as soon as their
    data arrives. They must not call Kit, USD or PhysX, which belong to the
    main thread. stop_background_event_loop ends it with the extension.
    """
    global _background_event_loop
    with _creation_lock:
        loop = _background_event_loop
        # A stopped loop takes work and never runs it.
        if loop is None or not loop.is_running():
            loop = _running_loop_of_an_earlier_import()
        if loop is None:
            loop = _BackgroundEventLoopThread().start_and_wait_for_loop()
        _background_event_loop = loop
        return loop


def stop_background_event_loop() -> None:
    """Cancel what still runs on the loop and end its thread.

    Without it, the tasks of an extension that was reloaded would go on
    running against the modules of the import before. The next
    get_background_event_loop starts a new loop.
    """
    global _background_event_loop
    with _creation_lock:
        _background_event_loop = None
        for thread in threading.enumerate():
            loop = _running_loop_of(thread)
            if loop is None:
                continue
            asyncio.run_coroutine_threadsafe(_cancel_tasks_and_stop(), loop)
            thread.join(2.0 * _STOP_TIMEOUT_S)


async def _cancel_tasks_and_stop() -> None:
    tasks = [task for task in asyncio.all_tasks() if task is not asyncio.current_task()]
    for task in tasks:
        task.cancel()
    if tasks:
        # Cancelled tasks still close their connections.
        await asyncio.wait(tasks, timeout=_STOP_TIMEOUT_S)
    asyncio.get_running_loop().stop()


def _running_loop_of_an_earlier_import() -> asyncio.AbstractEventLoop | None:
    """Kit re-imports this module on every extension reload, which empties the
    global above while a thread started before may still run."""
    for thread in threading.enumerate():
        loop = _running_loop_of(thread)
        if loop is not None:
            return loop
    return None


def _running_loop_of(thread: threading.Thread) -> asyncio.AbstractEventLoop | None:
    # By name and attribute: the thread of an earlier import is an instance
    # of that import's class, not of the one above.
    loop = getattr(thread, "loop", None)
    if (
        thread.name == _THREAD_NAME
        and isinstance(loop, asyncio.AbstractEventLoop)
        and loop.is_running()
    ):
        return loop
    return None
