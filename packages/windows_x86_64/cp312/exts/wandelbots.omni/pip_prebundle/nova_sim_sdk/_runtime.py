"""What the rules (rules.py) add to the generated nova_sim_sdk, at run time.

Shipped as ``nova_sim_sdk/_runtime.py``. rules.py decides at build time
which generated class gets which of these; nothing here names a feature.

Process-wide state. The library stays loaded once imported, and what it
holds is process-wide: the one table of functions per callback interface
it calls into Python through, the exit and fork hooks, the waking thread.
So what Python keeps for it - the callbacks handed over (a handle each),
the futures awaited, those tables, the hooks - lives in one `_Process`
object the library keeps (`process_state`), which every import shares: a
second import after the package was dropped from ``sys.modules`` (a Kit
extension reloaded, a Blender add-on enabled again) and
``importlib.reload`` find the first one's. Each callback remembers the
import that handed it over and is called through that import's code, so
objects of an old and a new import both work.
"""

from __future__ import annotations

import atexit
import collections
import ctypes
import enum
import functools
import inspect
import itertools
import operator
import os
import sys
import sysconfig
import threading
import types
import typing
import weakref

# --- Where the package can't run: refused at import. ---


def refuse_unsupported() -> None:
    """ImportError on the free-threaded build and in a sub-interpreter."""
    if sysconfig.get_config_var("Py_GIL_DISABLED"):
        raise ImportError(
            "nova_sim_sdk does not support the free-threaded build of CPython (python3.13t and later "
            "'t' builds): it relies on the GIL. Use the default build of the same version."
        )
    api = ctypes.pythonapi
    current = ctypes.PYFUNCTYPE(ctypes.c_void_p)(("PyInterpreterState_Get", api))()
    main = ctypes.PYFUNCTYPE(ctypes.c_void_p)(("PyInterpreterState_Main", api))()
    if current != main:
        raise ImportError(
            "nova_sim_sdk can't be imported in a sub-interpreter: the SDK's threads call into the "
            "main interpreter only. Import it in the main interpreter."
        )


# --- The process-wide state. ---

_INCREF = ctypes.PYFUNCTYPE(None, ctypes.py_object)(("Py_IncRef", ctypes.pythonapi))
_DECREF = ctypes.PYFUNCTYPE(None, ctypes.c_void_p)(("Py_DecRef", ctypes.pythonapi))


class _HandleMap:
    """Handles to Python objects the library holds, as UniFFI's handle map
    (odd handles), each with the import that handed it over (its owner).

    No lock: a collection may run at any line of a method, and a finalizer
    it runs (an SDK object's `__del__`, a Rust drop that frees a callback)
    uses the map on the same thread - a lock held across that line would
    wait for good. Each step is one call of a C function that runs no
    Python code and frees nothing (`next()` of a count, `dict.setdefault`,
    `dict.get`, `dict.pop`), so nothing runs inside one with the GIL, and a
    re-entry draws a number of its own. On a free-threaded build (refused at
    import, rule 9) the dict calls lock the dict, and a handle drawn twice
    from a count two threads advanced at once goes to the first
    `setdefault`; the other draws again. Nothing to reset after a fork."""

    def __init__(self) -> None:
        self._map: dict[int, tuple[typing.Any, typing.Any]] = {}
        # Step 1: its next() bumps a C integer, nothing else.
        self._drawn = itertools.count()

    def _new(self, obj: typing.Any, owner: typing.Any) -> int:
        entry = (obj, owner)  # a new tuple: only this call stores it
        while True:
            handle = 2 * next(self._drawn) + 1
            if self._map.setdefault(handle, entry) is entry:
                return handle

    def _entry(self, handle: int) -> tuple[typing.Any, typing.Any]:
        entry = self._map.get(handle)
        if entry is None:
            raise LookupError(f"nova_sim_sdk: no object for handle {handle}")
        return entry

    def insert(self, obj: typing.Any, owner: typing.Any = None) -> int:
        return self._new(obj, owner)

    def get(self, handle: int) -> typing.Any:
        return self._entry(handle)[0]

    def owner(self, handle: int) -> typing.Any:
        return self._entry(handle)[1]

    def clone(self, handle: int) -> int:
        return self._new(*self._entry(handle))

    def remove(self, handle: int) -> typing.Any:
        entry = self._map.pop(handle, None)
        if entry is None:
            raise LookupError(f"nova_sim_sdk: no object for handle {handle}")
        return entry[0]

    def __len__(self) -> int:
        return len(self._map)


class _Process:
    """What every import of the package in this process shares."""

    def __init__(self) -> None:
        self.callbacks = _HandleMap()
        self.continuations = _HandleMap()
        # The table registered per callback interface (by the name of the
        # function that registers it), with what keeps it alive.
        self.vtables: dict[str, typing.Any] = {}
        self.continuation: typing.Any = None
        self.exiting = False
        self.hooked = False
        # Per thread, a stack of frames, one per call into the library under
        # way: the exceptions the callbacks it ran raised.
        self.frames = threading.local()
        # Rule 21: the weakly held callbacks whose object was collected,
        # each with what ends its subscription; the next safe call ends them.
        self.collected: collections.deque[typing.Any] = collections.deque()


def _process(module: dict[str, typing.Any]) -> _Process:
    """The process's `_Process`: the one the library keeps, else this new one."""
    state = _Process()
    _INCREF(state)  # kept by the library for good
    kept = module["process_state"](id(state))
    if kept != id(state):
        _DECREF(id(state))
        state = typing.cast(_Process, ctypes.cast(kept, ctypes.py_object).value)
    return state


def _frames(state: _Process) -> list[list[tuple[str, BaseException, typing.Any]]]:
    frames = getattr(state.frames, "stack", None)
    if frames is None:
        frames = state.frames.stack = []
    return typing.cast("list[list[tuple[str, BaseException, typing.Any]]]", frames)


def _report(raised: BaseException, function: typing.Any) -> None:
    """An exception of a callback nobody waits for: the unraisable hook."""
    sys.unraisablehook(
        types.SimpleNamespace(
            exc_type=type(raised),
            exc_value=raised,
            exc_traceback=raised.__traceback__,
            err_msg="Exception ignored in a nova_sim_sdk callback",
            object=function,
        )
    )


def _reraise(exception: BaseException) -> typing.NoReturn:
    """Raise `exception` as it was raised: its cause and context kept."""
    context = exception.__context__
    try:
        raise exception
    finally:
        exception.__context__ = context


def install(module: dict[str, typing.Any], internal: list[str]) -> None:
    """The package's hooks: exceptions a callback raised come back out of
    the call that ran it, as raised; one a signal handler raised during a
    blocking call too; futures and callbacks through the process-wide
    state; the exit and fork hooks; Ctrl+C between the slices of a blocking
    call. Then the package's own functions (`internal`) leave its
    namespace."""
    state = module["_nova_process"] = _process(module)
    error = module["NovaError"]
    call = module["_uniffi_rust_call_with_error"]
    take_interrupt = module["take_interrupt"]

    def call_with_error(error_converter: typing.Any, fn: typing.Any, *args: typing.Any) -> typing.Any:
        if error_converter is None:
            # A call that raises nothing (handles, buffers, getters, the
            # frame-rate poll()): no callback's exception could come out of
            # it, so it keeps no frame - one where a callback runs reports
            # what it raised, as on the SDK's own threads.
            return call(error_converter, fn, *args)
        frames = _frames(state)
        frame: list[tuple[str, BaseException, typing.Any]] = []
        frames.append(frame)
        try:
            return call(error_converter, fn, *args)
        except error.Callback as raised:
            replacement = _raised_by_callback(raised, frame)
        except error.Interrupted:
            replacement = _interruption(take_interrupt)
        finally:
            frames.pop()
            # Those the library let go of, or after the first.
            for _, left, function in frame:
                _report(left, function)
        _reraise(replacement)

    module["_uniffi_rust_call_with_error"] = call_with_error

    # The futures awaited: their handles and the callback that wakes them,
    # process-wide, so an await survives a reload. A loop closed meanwhile
    # is not woken: nothing awaits there any more.
    module["_UniffiContinuationHandleMap"] = state.continuations
    kind = module["_UNIFFI_RUST_FUTURE_CONTINUATION_CALLBACK"]
    if state.continuation is None:
        state.continuation = kind(_continuation(state))
    module["_uniffi_continuation_callback"] = ctypes.cast(state.continuation, kind)

    # An awaitable still pending when the interpreter finalizes is closed by
    # its garbage collection, and frees its Rust future - whose cancel calls
    # the continuation callback, which the teardown may have freed: a
    # segfault. Once the exit hook ran, the future is left. A callback run
    # while the future is polled (on the loop's thread) raises out of the
    # await.
    call_async = module["_uniffi_rust_call_async"]

    async def call_async_unless_exiting(
        rust_future: typing.Any, poll: typing.Any, complete: typing.Any, free: typing.Any, *rest: typing.Any
    ) -> typing.Any:
        errors: list[tuple[str, BaseException, typing.Any]] = []
        # The last argument is the error converter: None for a call that
        # raises nothing, whose completion keeps no frame.
        complete_raises = bool(rest) and rest[-1] is not None

        def poll_collecting(*args: typing.Any) -> typing.Any:
            frames = _frames(state)
            frame: list[tuple[str, BaseException, typing.Any]] = []
            frames.append(frame)
            try:
                return poll(*args)
            finally:
                frames.pop()
                errors.extend(frame)

        def complete_raising(*args: typing.Any) -> typing.Any:
            # Called inside call_with_error: its frame gets them - unless
            # the call raises nothing, and keeps no frame: reported.
            frames = _frames(state)
            if frames and complete_raises:
                frames[-1].extend(errors)
            else:
                for _, left, function in errors:
                    _report(left, function)
            errors.clear()
            return complete(*args)

        def free_unless_exiting(handle: typing.Any) -> None:
            if not state.exiting:
                free(handle)

        try:
            return await call_async(rust_future, poll_collecting, complete_raising, free_unless_exiting, *rest)
        finally:
            # Cancelled before it completed.
            for _, left, function in errors:
                _report(left, function)

    module["_uniffi_rust_call_async"] = call_async_unless_exiting

    if not state.hooked:
        state.hooked = True
        at_exit = module["at_exit"]
        after_fork_in_child = module["after_fork_in_child"]

        def stop_at_exit() -> None:
            state.exiting = True
            at_exit()

        atexit.register(stop_at_exit)
        if hasattr(os, "register_at_fork"):
            os.register_at_fork(after_in_child=after_fork_in_child)
        _install_interpreter_hooks(module["install_interpreter_hooks"])
    for name in internal:
        module.pop(name, None)


def _install_interpreter_hooks(install_hooks: typing.Any) -> None:
    api = ctypes.pythonapi

    def address(name: str) -> int:
        function = getattr(api, name, None)
        return ctypes.cast(function, ctypes.c_void_p).value or 0 if function is not None else 0

    is_finalizing = address("Py_IsFinalizing") or address("_Py_IsFinalizing")
    install_hooks(
        address("PyGILState_Ensure"),
        address("PyErr_CheckSignals"),
        address("PyGILState_Release"),
        address("Py_DecRef"),
        address("PyErr_GetRaisedException"),
        address("PyErr_Fetch"),
        address("PyErr_NormalizeException"),
        address("PyException_SetTraceback"),
        is_finalizing,
    )


def _interruption(take_interrupt: typing.Any) -> BaseException:
    """What a signal handler raised during the blocking call, as raised;
    a KeyboardInterrupt if the library has none."""
    address = take_interrupt()
    if not address:
        return KeyboardInterrupt()
    raised = typing.cast(BaseException, ctypes.cast(address, ctypes.py_object).value)
    _DECREF(address)  # the library's reference, handed over
    return raised


def _continuation(state: _Process) -> typing.Callable[[int, int], None]:
    def continuation(handle: int, poll_code: int) -> None:
        loop, future = state.continuations.remove(handle)
        if loop.is_closed():
            return
        try:
            loop.call_soon_threadsafe(_set_result, future, poll_code)
        except RuntimeError:
            # Closed since: nothing awaits there any more.
            if not loop.is_closed():
                raise

    return continuation


def _set_result(future: typing.Any, poll_code: int) -> None:
    if not future.cancelled():
        future.set_result(poll_code)


# --- Callbacks: one table per process, a plain function will do, and what
# it raises comes back. ---


class _Owner:
    """The import that handed a callback over: the table of the class
    `implementation` in its namespace, whose functions lift the arguments
    into its own classes. Looked up when called: after an
    `importlib.reload` the namespace's new table, whose ctypes types match
    the classes its code now finds there."""

    def __init__(self, module: dict[str, typing.Any], implementation: str) -> None:
        self._module = module
        self._implementation = implementation
        self._vtable: typing.Any = None
        self._calls: dict[str, tuple[typing.Any, typing.Any]] = {}

    def calls(self) -> dict[str, tuple[typing.Any, typing.Any]]:
        vtable = self._module[self._implementation]._uniffi_vtable
        if vtable is not self._vtable:
            calls = {}
            for name, _ in vtable._fields_:
                function = getattr(vtable, name)
                calls[name] = (function, type(function)._argtypes_)
            self._vtable, self._calls = vtable, calls
        return self._calls


def _convert(value: typing.Any, kind: typing.Any) -> typing.Any:
    """An argument the process's table got, as the owner's table takes it:
    the same memory, the owner's ctypes type."""
    if value is None or isinstance(value, (int, float, bytes, kind)):
        return value
    if isinstance(value, ctypes.Structure):
        return kind.from_buffer_copy(value)
    return ctypes.cast(value, kind)


def _forwarder(state: _Process, name: str) -> typing.Callable[..., typing.Any]:
    def forward(handle: int, *args: typing.Any) -> typing.Any:
        function, argtypes = state.callbacks.owner(handle).calls()[name]
        return function(handle, *(_convert(value, kind) for value, kind in zip(args, argtypes[1:])))

    return forward


def callback_interface(
    module: dict[str, typing.Any],
    implementation: str,
    converter: str,
    register: str,
    method: str | None,
    returns: str | None = None,
) -> None:
    """A callback interface, or a trait the foreign language may implement:
    its callbacks get process-wide handles and are called through the table
    of the import that handed them over; the process registers one table,
    the first import's. With one `method`, a plain function will do, or any
    object with that method; `returns` names the converter of what that
    method returns (None: it returns nothing)."""
    state: _Process = module["_nova_process"]
    vtable = module[implementation]._uniffi_vtable
    owner = _Owner(module, implementation)
    lowering = module[converter]
    # A callback interface's converter is an instance of a class all of
    # them share; a trait's is a class of its own.
    setattr(lowering if isinstance(lowering, type) else type(lowering), "_handle_map", state.callbacks)
    lowering._handle_map = state.callbacks
    made_in_rust = lowering.lower
    if register not in state.vtables:
        kind = type(vtable)
        functions = {name: field(_forwarder(state, name)) for name, field in kind._fields_}
        table = kind(**functions)
        state.vtables[register] = (table, functions)
        getattr(module["_UniffiLib"], register)(ctypes.byref(table))

    if method is None:

        def lower(callback: typing.Any) -> int:
            if hasattr(callback, "_uniffi_clone_handle"):
                return typing.cast(int, made_in_rust(callback))
            return state.callbacks.insert(callback, owner)

        lowering.lower = lower
        return

    returning = module[returns] if returns is not None else None

    def check_lower(callback: typing.Any) -> None:
        # Before the call clones any handle: a wrong argument leaks nothing.
        if getattr(callback, method, None) is None and not callable(callback):
            raise TypeError(f"expected a callable, or an object with {method}(), not {type(callback).__name__}")

    def lower_callback(callback: typing.Any) -> int:
        if hasattr(callback, "_uniffi_clone_handle"):
            # A trait's object the library made: its own handle.
            return typing.cast(int, made_in_rust(callback))
        if getattr(callback, method, None) is None and not callable(callback):
            # Returned by a callback (an argument was checked before):
            # raised out of the call that ran it, as raised.
            wrong = TypeError(f"expected a callable, or an object with {method}(), not {type(callback).__name__}")
            frames = _frames(state)
            if frames:
                frames[-1].append((repr(wrong), wrong, None))
            raise wrong
        return state.callbacks.insert(_Callback(callback, method, module, state, returning), owner)

    lowering.check_lower = check_lower
    lowering.lower = lower_callback


class _Callback:
    """A callback handed to the SDK: `target`'s `method`, or `target`
    itself when it is a plain callable. An exception it raises goes back to
    the SDK as `NovaError.Callback`; the call into the library that ran it,
    on this thread, raises the exception itself (the first one; later ones
    go to the unraisable hook), and on a thread where no call waits - the
    SDK's own - it goes to the unraisable hook. A value it returns of the
    wrong type is a TypeError it raised (checked by `returning`, the
    converter of what it returns), never lowered as far as it goes. One that
    answers the SDK - its method returns a value (a joint source's `next`,
    whose `NovaError` ends its stream with the reason its kind names) -
    sends a `NovaError` back as it is, unreported, on the SDK's threads too;
    one that only hears of something (a subscriber) has every exception
    reported. It refers to nothing that refers back to it, so it goes as
    soon as the SDK lets go of it (a source's `__del__` runs then, not at
    the next garbage collection)."""

    def __init__(
        self, target: typing.Any, method: str, module: dict[str, typing.Any], state: _Process, returning: typing.Any
    ) -> None:
        function = getattr(target, method, None)
        setattr(self, method, _calling(function if function is not None else target, module, state, returning))


def _calling(
    function: typing.Any, module: dict[str, typing.Any], state: _Process, returning: typing.Any = None
) -> typing.Callable[..., typing.Any]:
    check = returning.check_lower if returning is not None else None

    def call(*args: typing.Any) -> typing.Any:
        try:
            value = function(*args)
            if check is not None:
                check(value)
            return value
        except BaseException as raised:
            message = repr(raised)
            frames = _frames(state)
            # Looked up now: after a reload, the class the owner's table catches.
            error = module["NovaError"]
            if frames:
                frames[-1].append((message, raised, function))
            elif check is not None and isinstance(raised, error) and not isinstance(raised, error.Callback):
                raise
            else:
                _report(raised, function)
            raise error.Callback(message=message, interrupt=not isinstance(raised, Exception)) from None

    return call


def _raised_by_callback(raised: typing.Any, frame: list[tuple[str, BaseException, typing.Any]]) -> BaseException:
    """What the callback whose error the library returned raised, taken out
    of `frame`; else the SDK's `NovaError.Callback` itself."""
    for index, (message, original, _) in enumerate(frame):
        if message == raised.message:
            del frame[index]
            return original
    return typing.cast(BaseException, raised)


# --- Methods the rules add. ---


def error_str(self: typing.Any) -> str:
    """An error reads as its message."""
    return str(self.message)


def sized(cls: type) -> None:
    """`len(x)` is `x.len()`."""

    def __len__(self: typing.Any) -> int:
        return int(self.len())

    cls.__len__ = __len__  # type: ignore[attr-defined]


def error_value(cls: type) -> None:
    """An error of `cls` (one variant) is its fields: `args` holds them
    (the generated `__init__` put a repr string there), so `copy`,
    `deepcopy` and `pickle` make it again from them (`__reduce__`) - an
    equal error, with what else it carries (`__notes__`). Two with the same
    fields are equal, so a record that holds one (a run's outcome) compares
    by value, not by which lift made it; and they hash alike, as Python
    requires of equal objects (by their message where a field is not
    hashable: a plan's failure). `asdict()` of a record gives one as its
    fields and its `kind` (rule 19)."""
    init = vars(cls)["__init__"]
    fields = tuple(inspect.signature(init).parameters)[1:]
    setattr(cls, "_nova_fields", fields)
    setattr(cls, "_nova_kind", cls.__name__.lower())

    @functools.wraps(init)
    def __init__(self: typing.Any, *args: typing.Any, **kwargs: typing.Any) -> None:
        init(self, *args, **kwargs)
        self.args = tuple(getattr(self, field) for field in fields)

    def values(self: typing.Any) -> tuple[typing.Any, ...]:
        return tuple(getattr(self, field) for field in fields)

    def __eq__(self: typing.Any, other: object) -> bool:
        if type(other) is not type(self):
            return NotImplemented
        return bool(values(self) == values(other))

    def __hash__(self: typing.Any) -> int:
        try:
            return hash((type(self), values(self)))
        except TypeError:
            return hash((type(self), self.message))

    def __reduce__(self: typing.Any) -> tuple[typing.Any, ...]:
        return (type(self), values(self), dict(vars(self)) or None)

    setattr(cls, "__init__", __init__)
    cls.__eq__ = __eq__  # type: ignore[method-assign,assignment]
    cls.__hash__ = __hash__  # type: ignore[method-assign,assignment]
    cls.__reduce__ = __reduce__  # type: ignore[method-assign,assignment]


def context_manager(cls: type) -> None:
    """`with` and `async with` close the object at the end, and `aclose()`
    closes it from a coroutine (`contextlib.aclosing`); a `close()` that is
    async is awaited."""

    def __enter__(self: typing.Any) -> typing.Any:
        return self

    def __exit__(self: typing.Any, *_: object) -> None:
        self.close()

    async def aclose(self: typing.Any) -> None:
        closed = self.close()
        if inspect.isawaitable(closed):
            await closed

    async def __aenter__(self: typing.Any) -> typing.Any:
        return self

    async def __aexit__(self: typing.Any, *_: object) -> None:
        await aclose(self)

    for function in (__enter__, __exit__, aclose, __aenter__, __aexit__):
        if function.__name__ not in vars(cls):
            setattr(cls, function.__name__, function)


def ready_and_take(cls: type, name: str, wait: str, take: str) -> None:
    """`name()`: what `take()` gives at once, if anything (no await, so a
    value already there comes even to a wait whose timeout is shorter than
    a loop turn); else await `wait()` - it takes nothing - and call `take()`
    in the step that resumes, where no cancel can come between; again if
    another waiter took it first. None once `wait()` says there is nothing
    more (False). A cancelled one took nothing (design 3)."""

    async def next_value(self: typing.Any) -> typing.Any:
        while True:
            value = getattr(self, take)()
            if value is not None or not await getattr(self, wait)():
                return value if value is not None else getattr(self, take)()

    next_value.__name__ = next_value.__qualname__ = name
    next_value.__doc__ = getattr(cls, take).__doc__
    setattr(cls, name, next_value)

def async_iterator(cls: type, name: str) -> None:
    """`async for` over `name()` until it gives None."""

    def __aiter__(self: typing.Any) -> typing.Any:
        return self

    async def __anext__(self: typing.Any) -> typing.Any:
        value = await getattr(self, name)()
        if value is None:
            raise StopAsyncIteration
        return value

    cls.__aiter__ = __aiter__  # type: ignore[attr-defined]
    cls.__anext__ = __anext__  # type: ignore[attr-defined]


def typed_argument(converter: typing.Any, cls: type) -> None:
    """An argument of `cls`'s type that is not one: a TypeError naming both,
    before the generated check reads its fields. One of another import of
    the package (a reload) passes, as before."""
    check = converter.check_lower
    name, module = cls.__name__, cls.__module__

    def check_lower(value: typing.Any) -> None:
        if not any(c.__name__ == name and c.__module__ == module for c in type(value).__mro__):
            raise TypeError(f"expected {cls.__name__}, not {type(value).__name__}")
        check(value)

    converter.check_lower = staticmethod(check_lower)


def checked_when_made(cls: type, converter: typing.Any) -> None:
    """A record whose docs say so checks its fields as it is made
    (`NovaTarget(host=None)` is a `TypeError` naming `NovaTarget.host`), not
    only once it is passed to a call."""
    made: typing.Any = vars(cls)["__init__"]

    @functools.wraps(made)
    def __init__(self: typing.Any, *args: typing.Any, **kwargs: typing.Any) -> None:
        made(self, *args, **kwargs)
        converter.check_lower(self)

    setattr(cls, "__init__", __init__)


def stops_on_interrupt(cls: type, name: str, passed: tuple[type[BaseException], ...]) -> None:
    """`name()` - a method that starts a run - stops it (`self.stop()`)
    when anything but `passed` (the package's errors, an argument's
    `TypeError` or `ValueError`: nothing started) leaves it: Ctrl+C, or
    whatever a signal handler raised, landing as the call returns raises
    after the run came back and before the caller holds it. This frame is
    Python's: the exception comes out of the call inside its `try`."""
    call = getattr(cls, name)

    @functools.wraps(call)
    def method(self: typing.Any, *args: typing.Any, **kwargs: typing.Any) -> typing.Any:
        try:
            return call(self, *args, **kwargs)
        except passed:
            raise
        except BaseException:
            try:
                self.stop()
            except Exception:
                pass
            raise

    setattr(cls, name, method)


def named(error: BaseException, label: str) -> typing.NoReturn:
    """A generated check of an argument or a field refused it: its
    `TypeError` (or `ValueError`, `OverflowError`) names which, as the 0.11 package's
    do (`argument 'timeout': ...`, `PlannerSettings.tcp_velocity_limit:
    ...`); any other exception goes on as raised."""
    if type(error) in (TypeError, ValueError, OverflowError):
        raise type(error)(f"{label}: {error}").with_traceback(error.__traceback__) from None
    raise error


def repr_as_str(cls: type) -> None:
    """`repr` names the fields, as `str` does: a record is a dataclass whose
    fields its own `__init__` sets, so the dataclass repr shows none."""
    cls.__repr__ = cls.__str__  # type: ignore[method-assign]




def redact_token(cls: type) -> None:
    """`str` and `repr` of a record with a `token` show `token=<redacted>`
    when one is set (None stays None). Run before `repr_as_str`."""
    import copy

    named: typing.Any = cls.__str__

    def __str__(self: typing.Any) -> str:
        if getattr(self, "token", None) is None:
            return str(named(self))
        hidden = copy.copy(self)
        hidden.token = "<redacted>"
        return str(named(hidden))

    cls.__str__ = __str__  # type: ignore[method-assign, assignment]



def error_text(cls: type, field: str, message: str) -> None:
    """The property `message` of `cls`: its error `field` as text, the
    error's message (rule 1: an error reads as it), or "" without one."""

    def text(self: typing.Any) -> str:
        error = getattr(self, field)
        return "" if error is None else str(error)

    text.__name__ = message
    text.__doc__ = f"`{field}` as text: its message, or \"\" when `{field}` is None."
    setattr(cls, message, property(text))
# --- Values, names, properties, mappings and iterators (rules 16 to 20). ---


def value_enum(base: type, converter: typing.Any, variants: dict[type, type]) -> None:
    """Rule 16: each variant of `base` (one `value` each; `variants` by the
    plain type it holds, bool first) reads as its value: true, equal, ordered
    (`<`, `<=`, `>`, `>=`) and hashed as it, `int()`, `float()`, `format()`
    (`f"{v:.2f}"`), and `__index__` for a bool or an int. Two variants are
    equal when their values are (`BOOL(True) == INTEGER(1)`, as `True == 1`),
    so equality is transitive and agrees with the hash. An argument of
    `base`'s type (its `converter`) takes a plain value too, as the variant
    of its type."""

    def plain_of(other: object) -> typing.Any:
        return getattr(other, "value") if isinstance(other, base) else other

    def ordering(name: str) -> typing.Any:
        compare = getattr(operator, name)

        def order(self: typing.Any, other: object) -> typing.Any:
            try:
                return compare(self.value, plain_of(other))
            except TypeError:
                return NotImplemented

        order.__name__ = f"__{name}__"
        return order

    def __eq__(self: typing.Any, other: object) -> bool:
        return typing.cast(bool, self.value == plain_of(other))

    def __hash__(self: typing.Any) -> int:
        return hash(self.value)

    def __bool__(self: typing.Any) -> bool:
        return bool(self.value)

    def __int__(self: typing.Any) -> int:
        return int(self.value)

    def __float__(self: typing.Any) -> float:
        return float(self.value)

    def __format__(self: typing.Any, spec: str) -> str:
        return format(self.value, spec)

    def __index__(self: typing.Any) -> int:
        return operator.index(self.value)

    common = (__eq__, __hash__, __bool__, __int__, __float__, __format__, *(ordering(n) for n in ("lt", "le", "gt", "ge")))
    for kind, variant in variants.items():
        for function in common:
            setattr(variant, function.__name__, function)
        if kind in (bool, int):
            setattr(variant, "__index__", __index__)
    setattr(base, "_nova_value", True)
    names = ", ".join(kind.__name__ for kind in variants)

    def tagged(value: typing.Any) -> typing.Any:
        if isinstance(value, base):
            return value
        variant = variants.get(type(value))
        if variant is None:
            variant = next((v for kind, v in variants.items() if isinstance(value, kind)), None)
        if variant is None:
            raise TypeError(f"expected {base.__name__} or a plain {names}, not {type(value).__name__}")
        return variant(value)

    check, write = converter.check_lower, converter.write

    def check_lower(value: typing.Any) -> None:
        check(tagged(value))

    def write_tagged(value: typing.Any, buf: typing.Any) -> None:
        write(tagged(value), buf)

    converter.check_lower = staticmethod(check_lower)
    converter.write = staticmethod(write_tagged)


def named_enums(enums: list[type[enum.Enum]], converters: list[typing.Any]) -> None:
    """Rule 17: a member of each of `enums` equals its lower-case name, and
    hashes and reads (`str()`, `format()`) as it. Equal to a member as
    before: itself only. An argument of one of them (its converter in
    `converters`, in the order of `enums`) that is neither a member nor a
    name is a `ValueError` listing the names (`'nope' is not one of
    'first_pose', 'current'`; the call adds the argument's name)."""

    def __eq__(self: enum.Enum, other: object) -> bool:
        if isinstance(other, str):
            return other == self._name_.lower()
        return self is other or NotImplemented

    def __hash__(self: enum.Enum) -> int:
        return hash(self._name_.lower())

    def __str__(self: enum.Enum) -> str:
        return self._name_.lower()

    for cls in enums:
        for function in (__eq__, __hash__, __str__):
            setattr(cls, function.__name__, function)



    for cls, converter in zip(enums, converters):
        names = ", ".join(repr(member._name_.lower()) for member in cls)
        check = converter.check_lower

        def check_lower(value: typing.Any, cls: type[enum.Enum] = cls, names: str = names, check: typing.Any = check) -> None:
            if not isinstance(value, cls) and not (isinstance(value, str) and value in {m._name_.lower() for m in cls}):
                raise ValueError(f"{value!r} is not one of {names}")
            check(value)

        converter.check_lower = staticmethod(check_lower)
def properties(cls: type, names: list[str]) -> None:
    """Rule 18: each method of `names` is a property."""
    for name in names:
        setattr(cls, name, property(getattr(cls, name)))


def record(cls: type, fields: tuple[str, ...], kind: str | None, unpacks: bool) -> None:
    """Rule 19: `cls` (a record, or the variant `kind` of an enum with data)
    has `fields`; a record is a read-only mapping of them too, with
    `asdict()` and `replace(**changes)`, and one that `unpacks` iterates
    over their values."""
    setattr(cls, "_nova_fields", fields)
    if kind is not None:
        setattr(cls, "_nova_kind", kind)
        return

    def __getitem__(self: typing.Any, key: str) -> typing.Any:
        if key not in fields:
            raise KeyError(key)
        return getattr(self, key)

    def get(self: typing.Any, key: str, default: typing.Any = None) -> typing.Any:
        return getattr(self, key) if key in fields else default

    def __contains__(self: typing.Any, key: object) -> bool:
        return key in fields

    def keys(self: typing.Any) -> list[str]:
        return list(fields)

    def items(self: typing.Any) -> list[tuple[str, typing.Any]]:
        return [(name, getattr(self, name)) for name in fields]

    def values(self: typing.Any) -> list[typing.Any]:
        return [getattr(self, name) for name in fields]

    def asdict(self: typing.Any) -> dict[str, typing.Any]:
        return {name: plain(getattr(self, name)) for name in fields}

    def __iter__(self: typing.Any) -> typing.Iterator[typing.Any]:
        return iter([getattr(self, name) for name in fields])

    def replace(self: typing.Any, /, **changes: typing.Any) -> typing.Any:
        # Made by its own class's __init__ (a subclass's too), so an unknown
        # name fails as it does there; types are the checkers' to catch. A
        # shallow copy, as dataclasses.replace makes: fields left out are the
        # same objects.
        return type(self)(**{**{name: getattr(self, name) for name in fields}, **changes})

    # `help()` and the hints show its fields, each left out as it is.
    made = inspect.signature(getattr(cls, "__init__"))
    setattr(replace, "__signature__", made.replace(
        parameters=[
            p.replace(kind=p.POSITIONAL_ONLY) if p.name == "self" else p.replace(kind=p.KEYWORD_ONLY, default=...)
            for p in made.parameters.values()
        ],
        return_annotation=cls.__name__,
    ))
    setattr(cls, "__replace__", replace)
    for function in (__getitem__, get, __contains__, keys, items, values, asdict, replace):
        setattr(cls, function.__name__, function)
    # Without `__iter__`, `__getitem__` would make it iterable (by index).
    setattr(cls, "__iter__", __iter__ if unpacks else None)


def plain(value: typing.Any) -> typing.Any:
    """Rule 19: `value` as plain Python values (`asdict()`)."""
    if value is None or isinstance(value, (str, int, float)):
        return value
    kind = type(value)
    if getattr(kind, "_nova_value", False):
        return value.value
    if isinstance(value, enum.Enum):
        return value._name_.lower()
    fields = getattr(kind, "_nova_fields", None)
    if fields is not None:
        out = {name: plain(getattr(value, name)) for name in fields}
        tag = getattr(kind, "_nova_kind", None)
        return out if tag is None or "kind" in out else {"kind": tag, **out}
    if isinstance(value, dict):
        return {key: plain(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(item) for item in value]
    return value


def iterator(cls: type, name: str, closed: type[BaseException]) -> None:
    """Rule 20: `for x in obj` over `name(None)` - each step waits with no
    limit. It ends once `close()` of this object closed it (`closed` was
    raised after it), from another thread too, and raises anything else,
    `closed` without that `close()` included."""
    close = getattr(cls, "close")

    @functools.wraps(close)
    def closing(self: typing.Any, *args: typing.Any, **kwargs: typing.Any) -> typing.Any:
        self._nova_closed = True
        return close(self, *args, **kwargs)

    def __iter__(self: typing.Any) -> typing.Any:
        return self

    def __next__(self: typing.Any) -> typing.Any:
        while True:
            try:
                value = getattr(self, name)(None)
            except closed:
                if getattr(self, "_nova_closed", False):
                    raise StopIteration from None
                raise
            if value is not None:
                return value

    setattr(cls, "close", closing)
    setattr(cls, "__iter__", __iter__)
    setattr(cls, "__next__", __next__)


# --- A bound method the SDK keeps for good is held weakly. ---


class _Weakly:
    """A bound method the SDK keeps, its object held weakly: what the SDK
    holds refers to that object no more, so an object that hands over its
    own method is collected as it would be without the SDK. The function
    is held: a method made for the call (`types.MethodType(f, obj)`) lives
    as long as its object. `end` - the object that took it (weakly), the
    name of its method that ends the subscription and the id to end - is
    set once the call that took it returned."""

    __slots__ = ("function", "target", "end", "__weakref__")

    def __init__(self, bound: types.MethodType, state: _Process) -> None:
        self.end: tuple[typing.Any, str, typing.Any] | None = None
        self.function = bound.__func__
        self.target = weakref.ref(bound.__self__, functools.partial(_collected, weakref.ref(self), state))


def _collected(holder: typing.Any, state: _Process, _: typing.Any) -> None:
    # Runs inside a collection, on whatever thread, maybe while this very
    # thread is inside a callback the library runs under a lock: it calls
    # nothing of the library, it only notes the subscription to end.
    state.collected.append(holder)


def _end(holder: _Weakly) -> None:
    """Ends the subscription of `holder`, once."""
    end, holder.end = holder.end, None
    if end is None:
        return
    taker, name, handed = end
    taker = taker()
    if taker is None:
        return
    try:
        getattr(taker, name)(handed)
    except Exception as raised:
        _report(raised, getattr(taker, name, None))


def _end_collected(state: _Process) -> None:
    """Ends the subscriptions of the callbacks whose object was collected
    since: from a call of the package's (a method that keeps a callback),
    never from the collection."""
    collected = state.collected
    while collected and not state.exiting:
        try:
            holder = collected.popleft()()
        except IndexError:
            return
        if holder is not None:
            _end(holder)


def _weak_call(holder: _Weakly, answers: bool, module: dict[str, typing.Any], name: str) -> typing.Callable[..., typing.Any]:
    def call(*args: typing.Any) -> typing.Any:
        target = holder.target()
        if target is not None:
            return holder.function(target, *args)
        # Its object was collected. Inside the callback, an unsubscribe
        # never waits for another thread.
        _end(holder)
        if answers:
            raise module["NovaError"].Closed(message=f"{name}: its object was collected")
        return None

    return call


def holds_weakly(
    module: dict[str, typing.Any],
    cls: type,
    name: str,
    argument: str,
    position: int,
    answers: bool,
    ends: str | None,
) -> None:
    """`name()` holds a bound method handed to it for `argument` (at
    `position` after `self`) weakly. Once its object is collected, a call
    of it does nothing - or raises `NovaError.Closed`, for a callback that
    `answers` - and the subscription ends: `ends(id)` of this object, with
    the id `name()` returned, at the callback's next call or the next call
    of such a method. A function, a lambda or an object with the callback's
    method stays held as it is, and so does a bound method whose object
    takes no weak reference."""
    state: _Process = module["_nova_process"]
    call = getattr(cls, name)
    if ends is not None:
        _ends_collected_first(cls, state)

    @functools.wraps(call)
    def method(self: typing.Any, *args: typing.Any, **kwargs: typing.Any) -> typing.Any:
        if state.collected:
            _end_collected(state)
        positional = position < len(args)
        bound = args[position] if positional else kwargs.get(argument)
        if not isinstance(bound, types.MethodType):
            return call(self, *args, **kwargs)
        try:
            holder = _Weakly(bound, state)
        except TypeError:
            # Its object takes no weak reference (`__slots__`).
            return call(self, *args, **kwargs)
        weak = _weak_call(holder, answers, module, getattr(bound, "__qualname__", name))
        if positional:
            args = (*args[:position], weak, *args[position + 1 :])
        else:
            kwargs[argument] = weak
        handed = call(self, *args, **kwargs)
        if ends is not None:
            try:
                holder.end = (weakref.ref(self), ends, handed)
            except TypeError:
                pass
        # `bound` held the object up to here: no subscription ends before
        # `end` is set.
        del bound
        return handed

    setattr(cls, name, method)


def _ends_collected_first(cls: type, state: _Process) -> None:
    """Every other synchronous method of `cls` first ends the subscriptions
    whose object was collected, so `subscriber_count()` and `dispatch()`
    count none of them: a call of the package's is a safe place."""
    if cls.__dict__.get("_nova_ends_collected"):
        return
    cls._nova_ends_collected = True  # type: ignore[attr-defined]
    for name, call in list(vars(cls).items()):
        if name.startswith("_") or not inspect.isfunction(call) or inspect.iscoroutinefunction(call):
            continue

        def wrap(call: typing.Any) -> typing.Any:
            @functools.wraps(call)
            def method(self: typing.Any, *args: typing.Any, **kwargs: typing.Any) -> typing.Any:
                if state.collected:
                    _end_collected(state)
                return call(self, *args, **kwargs)

            return method

        setattr(cls, name, wrap(call))
# --- Arguments checked as the 0.11 package checks them (rule 12). ---


def check_sequence(value: typing.Any, expected: str) -> None:
    """A list's argument: not a str or bytes (it would be split into its
    characters), nor a dict, and something with a length."""
    if isinstance(value, (str, bytes, bytearray, dict)) or not hasattr(value, "__len__"):
        raise TypeError(f"expected {expected}, not {type(value).__name__}")


def check_map(items: typing.Any, expected: str) -> None:
    """A dict's argument: something with `items()`."""
    if not callable(getattr(items, "items", None)):
        raise TypeError(f"expected {expected}, not {type(items).__name__}")


def check_bool(value: typing.Any) -> None:
    """A bool's argument: a bool (or numpy's), not anything truthy."""
    if not isinstance(value, bool) and type(value).__name__ != "bool_":
        raise TypeError(f"expected bool, not {type(value).__name__}")


# --- The calls' plumbing (rules 13 and 14). ---


def call_status(kind: typing.Any) -> list[typing.Any]:
    """A thread's call status of `kind` (the import's class): whether a
    call runs with it (False), it, and what is passed for it."""
    status = kind(code=0)
    return [False, status, ctypes.byref(status)]


def keep_gil(module: dict[str, typing.Any], names: list[str]) -> None:
    """The library functions `names` called holding the GIL: the same
    symbols, loaded through `ctypes.PyDLL`, with the import's types."""
    library = module["_UniffiLib"]
    holding = ctypes.PyDLL(library._name, handle=library._handle)
    for name in names:
        function = getattr(library, name)
        kept = getattr(holding, name)
        kept.argtypes, kept.restype = function.argtypes, function.restype
        setattr(library, name, kept)


def array_layout(code: str, counts: list[int | None], data: bytes, offset: int) -> tuple[typing.Any, ...]:
    """How a sequence of optional number sequences laid out as `counts`
    says (None: no sequence; else how many numbers) is read: a
    `struct.Struct` of its flags and lengths alone, what they are for this
    layout (read from `data` at `offset`, which has it), one of its numbers
    alone (one flat tuple), and how to cut that up - the one length of
    every item when all have the same (more than 0), else each item's slice
    and the items that are None."""
    import struct

    size = struct.calcsize(code)
    heads, numbers, slices, nones, at = [">"], [">"], [], [], 0
    for index, count in enumerate(counts):
        if count is None:
            heads.append("B")
            numbers.append("x")
            slices.append(slice(0, 0))
            nones.append(index)
        else:
            heads.append(f"Bi{count * size}x")
            numbers.append(f"5x{count}{code}")
            slices.append(slice(at, at + count))
            at += count
    head = struct.Struct("".join(heads))
    lengths = set(counts)
    width = counts[0] if len(lengths) == 1 and counts[0] else 0
    return head, head.unpack_from(data, offset), struct.Struct("".join(numbers)), width, tuple(slices), tuple(nones)
