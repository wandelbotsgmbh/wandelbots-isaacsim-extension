import carb
import carb.input
from typing import Any, Callable, Coroutine
import asyncio
import os
import traceback
import weakref
import omni.appwindow
import omni.ext
import omni.ui as ui
from omni.kit.menu.utils import MenuItemDescription


def get_icon(icon_name: str) -> str:
    return asset_path("icons", icon_name)


def asset_path(folder: str, file_name: str) -> str:
    return f"{os.path.dirname(__file__)}/../assets/{folder}/{file_name}"


def copy_to_clipboard(text: str) -> None:
    """Put ``text`` on the system clipboard, never raising into a click handler.

    omni.kit.clipboard is imported lazily because it pulls in a Qt/platform
    backend that is absent in headless test runs.
    """
    try:
        import omni.kit.clipboard

        omni.kit.clipboard.copy(text)
    except Exception as e:
        carb.log_warn(f"Copy to clipboard failed: {e}")


# Global "UI busy" gate. Custom-handler widgets (the IconButton click, the
# CollapsibleSection toggle) consult this to ignore input while a blocking
# operation runs, because omni.ui's ``enabled`` does not reliably gate widgets
# that drive clicks via their own ``set_mouse_*_fn`` handlers or that sit deep
# inside a ScrollingFrame.
_ui_busy = False


def set_ui_busy(busy: bool) -> None:
    global _ui_busy
    _ui_busy = bool(busy)


def is_ui_busy() -> bool:
    return _ui_busy


def enter_is_down() -> bool:
    """Whether Enter is held down.

    omni.ui ends a field's edit the same way for Enter and for a click elsewhere;
    the key state is what tells them apart.
    """
    app_window = omni.appwindow.get_default_app_window()
    keyboard = app_window.get_keyboard() if app_window else None
    if keyboard is None:
        return False
    keys = (carb.input.KeyboardInput.ENTER, carb.input.KeyboardInput.NUMPAD_ENTER)
    input_interface = carb.input.acquire_input_interface()
    return any(input_interface.get_keyboard_value(keyboard, key) for key in keys)


#: The modifiers that make Enter another key combination. Anything else in the
#: modifiers, such as the flag a focused field adds or a lock key, leaves it Enter.
_COMBINING_MODIFIERS = (
    int(carb.input.KEYBOARD_MODIFIER_FLAG_CONTROL)
    | int(carb.input.KEYBOARD_MODIFIER_FLAG_SHIFT)
    | int(carb.input.KEYBOARD_MODIFIER_FLAG_ALT)
    | int(carb.input.KEYBOARD_MODIFIER_FLAG_SUPER)
)
_ENTER_KEYS = (
    int(carb.input.KeyboardInput.ENTER),
    int(carb.input.KeyboardInput.NUMPAD_ENTER),
)


class EnterKey:
    """Calls *on_enter* when Enter is pressed in *window*, until close().

    Listens on the window, as Kit's own dialogs do: while a window has the keyboard,
    Kit hands the key to the window and not to an input subscription. The call
    comes one frame later, so a field the user is typing in has stored its value.
    """

    def __init__(self, window: ui.Window, on_enter: Callable[[], Any]) -> None:
        self._on_enter: Callable[[], Any] | None = on_enter
        window.set_key_pressed_fn(self.handle)

    def handle(self, key: int, modifiers: int, pressed: bool) -> None:
        plain = not modifiers & _COMBINING_MODIFIERS
        if pressed and plain and key in _ENTER_KEYS:
            defer_call(self._call_unless_closed)

    def _call_unless_closed(self) -> None:
        if self._on_enter is not None:
            self._on_enter()

    def close(self) -> None:
        self._on_enter = None


class ConfirmOnEnter:
    """Enter in a dialog's *window* calls *on_confirm*, as its Apply button does,
    and hiding the window, as its X does, calls *on_hidden*. Both stop with close(),
    so a dialog that hides its own window after close() is not told about it."""

    def __init__(
        self,
        window: ui.Window,
        on_confirm: Callable[[], Any],
        on_hidden: Callable[[], Any],
    ) -> None:
        self._enter_key = EnterKey(window, on_confirm)
        self._on_hidden: Callable[[], Any] | None = on_hidden
        window.set_visibility_changed_fn(self._on_visibility_changed)

    def _on_visibility_changed(self, visible: bool) -> None:
        if not visible and self._on_hidden is not None:
            self._on_hidden()

    def close(self) -> None:
        self._enter_key.close()
        self._on_hidden = None


def weak_cb(owner: object, method_name: str, *bound_args: Any) -> Callable:
    """Build a widget callback that holds only a weak reference to ``owner``.

    Callbacks stored on widgets inside a window frame must not strongly
    reference the window's builder, or the window can never be GC'd across
    extension reloads. Returns a callable that resolves the weakref, no-ops if
    the owner is gone, and forwards both ``bound_args`` and any args omni.ui
    passes at call time to ``owner.method_name``.
    """
    ref = weakref.ref(owner)

    def _invoke(*call_args):
        target = ref()
        if target is None:
            return None
        return getattr(target, method_name)(*bound_args, *call_args)

    return _invoke


def spawn(coro: Coroutine[Any, Any, Any], *, what: str = "Task") -> "asyncio.Task[Any]":
    """Run a coroutine and log what it raised, which asyncio would swallow.

    A cancelled task is routine - the selection changed while a request was in
    flight - and ``fut.exception()`` re-raises CancelledError, which derives
    from BaseException and so escapes an ``except Exception``. Ask whether the
    task was cancelled first.
    """
    from omni.kit.async_engine import run_coroutine

    task: asyncio.Task[Any] = run_coroutine(coro)

    def _done(fut):
        if fut.cancelled():
            return
        exc = fut.exception()
        if exc is not None:
            carb.log_error(
                f"{what} failed: " + "".join(traceback.format_exception(exc))
            )

    task.add_done_callback(_done)
    return task


def defer_call(callback: Callable[[], Any]) -> None:
    """
    Defer a function call to be executed in the next UI frame.

    This function schedules a callback to be executed in the next frame,
    which is useful for UI updates that need to happen after the current
    frame processing is complete.

    Args:
        callback: The function to call in the next frame

    Example:
        def update_ui():
            # Update UI elements
            pass

        defer_call(update_ui)  # Execute in next frame
    """
    if not callable(callback):
        carb.log_error("defer_call: callback must be callable")
        return

    try:
        # Use asyncio to defer to next frame
        async def _deferred_execution():
            await asyncio.sleep(0)  # Yield control to allow frame to complete
            try:
                callback()
            except Exception as e:
                carb.log_error(f"Error in deferred callback: {e}")

        # Schedule the deferred execution
        asyncio.ensure_future(_deferred_execution())

    except Exception as e:
        carb.log_error(f"Failed to defer call: {e}")
        # Fallback: execute immediately if deferring fails
        try:
            callback()
        except Exception as callback_error:
            carb.log_error(f"Error in fallback callback execution: {callback_error}")


def make_menu_item_description(
    ext_id: str,
    name: str,
    onclick_fun: Callable[..., Any],
    action_name: str = "",
    header: str | None = None,
    glyph: str = "",
    on_ticked_fn: Callable[..., bool] | None = None,
) -> MenuItemDescription:
    action_unique = f"{ext_id.replace(' ', '_')}{name.replace(' ', '_')}{action_name.replace(' ', '_')}"
    action_registry = omni.kit.actions.core.get_action_registry()
    action_registry.deregister_action(ext_id, action_unique)
    action_registry.register_action(ext_id, action_unique, onclick_fun)
    return MenuItemDescription(
        name=name,
        header=header,
        glyph=glyph,
        onclick_action=(ext_id, action_unique),
        ticked_fn=on_ticked_fn,
    )
