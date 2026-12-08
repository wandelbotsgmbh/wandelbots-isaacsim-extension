"""The command dialog's content fits its window."""

import importlib
from unittest.mock import patch

import carb.input
import omni.kit.app
import omni.kit.test
import omni.ui as ui
from wandelbots_api_client.v2.models import IOOrigin

from wandelbots.omni.io import IOEntry, IOValueType
from wandelbots.omni.tests.unit.test_fixtures import RecordedEnterKey
import wandelbots.omni.ui.utils as ui_utils
from wandelbots.omni.ui.tool.command_routine_planner.widgets.command_settings_dialog import (
    CommandSettingsDialog,
    IOCatalog,
)


def _catalog(signal_count: int) -> IOCatalog:
    """A controller that answers at once with *signal_count* outputs."""
    entries = [
        IOEntry(
            io=f"OUT#{index}",
            name=f"OUT#{index}",
            group=None,
            is_output=True,
            value_type=IOValueType.BOOL,
        )
        for index in range(signal_count)
    ]
    return IOCatalog(
        load_controllers=lambda done: done(["kuka"]),
        load_ios=lambda _origin, _controller, done: done(entries),
    )


def _widgets(widget: ui.Widget):
    yield widget
    for child in ui.Inspector.get_children(widget):
        yield from _widgets(child)


def _describe(widget: ui.Widget) -> str:
    text = getattr(widget, "text", "")
    right = widget.screen_position_x + widget.computed_width
    return f"{type(widget).__name__} '{text[:30]}' ends at {right:.0f}"


async def _settle() -> None:
    for _ in range(3):
        await omni.kit.app.get_app().next_update_async()


def _labels(dialog: CommandSettingsDialog) -> list[str]:
    return [
        widget.text
        for widget in _widgets(dialog.window.frame)
        if isinstance(widget, ui.Label) and widget.visible
    ]


class TestOriginChange(omni.kit.test.AsyncTestCase):
    """Switching the origin of a stored signal lists the new source's signals."""

    async def test_the_new_origin_lists_its_signals_and_drops_the_old_signal(self):
        applied: list[dict] = []
        dialog = CommandSettingsDialog(
            "set_io",
            {"io_origin": IOOrigin.CONTROLLER.value, "io": "OUT#1", "value": False},
            applied.append,
            io_catalog=IOCatalog(
                load_controllers=lambda done: done(["kuka"]),
                load_ios=lambda origin, _controller, done: done(
                    [
                        IOEntry(
                            io="gripper_close",
                            name="gripper_close",
                            group=None,
                            is_output=True,
                            value_type=IOValueType.BOOL,
                        )
                    ]
                    if origin == IOOrigin.BUS_IO
                    else []
                ),
            ),
        )
        try:
            await _settle()
            origin_combo = next(
                widget
                for widget in _widgets(dialog.window.frame)
                if isinstance(widget, ui.ComboBox)
            )

            origin_combo.model.get_item_value_model().set_value(1)
            await _settle()

            self.assertIn("1 signals", _labels(dialog))
            apply_button = next(
                widget
                for widget in _widgets(dialog.window.frame)
                if isinstance(widget, ui.Button) and widget.text == "Apply"
            )
            apply_button.call_clicked_fn()
            self.assertEqual(IOOrigin.BUS_IO.value, applied[0]["io_origin"])
            self.assertEqual("", applied[0]["io"])
        finally:
            if dialog.window is not None:
                dialog.window.visible = False


class TestCommandSettingsDialogLayout(omni.kit.test.AsyncTestCase):
    async def test_the_signal_count_note_keeps_the_rows_inside_the_window(self):
        dialog = CommandSettingsDialog(
            "set_io", {}, lambda _config: None, io_catalog=_catalog(1066)
        )
        try:
            for _ in range(3):
                await omni.kit.app.get_app().next_update_async()
            window = dialog.window
            # The window, not its frame: the frame stretches to whatever the
            # content asks for, the window clips it.
            frame = window.frame
            self.assertLessEqual(frame.computed_width, window.width)
            right_edge = window.position_x + window.width
            overflowing = [
                _describe(widget)
                for widget in _widgets(frame)
                if widget.visible
                and widget.computed_width > 0
                and widget.screen_position_x + widget.computed_width > right_edge + 0.5
            ]
            self.assertEqual(overflowing, [])
        finally:
            dialog.window.visible = False


class TestCommandSettingsDialogEnter(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        RecordedEnterKey.made = []
        self._patch = patch.object(ui_utils, "EnterKey", RecordedEnterKey)
        self._patch.start()

    async def tearDown(self):
        self._patch.stop()

    async def test_enter_applies_like_the_apply_button(self):
        applied: list[dict] = []
        dialog = CommandSettingsDialog(
            "wait_for_time", {"duration_ms": 750}, applied.append
        )

        RecordedEnterKey.made[0].press()

        self.assertEqual(750, applied[0]["duration_ms"])
        self.assertIsNone(dialog.window)
        self.assertTrue(RecordedEnterKey.made[0].closed)

    async def test_closing_the_window_stops_listening(self):
        applied: list[dict] = []
        dialog = CommandSettingsDialog("marker", {"name": "here"}, applied.append)

        dialog.window.visible = False
        RecordedEnterKey.made[0].press()

        self.assertEqual([], applied)
        self.assertTrue(RecordedEnterKey.made[0].closed)


class TestCommandSettingsDialogKeys(omni.kit.test.AsyncTestCase):
    """Enter is pressed for real: Kit hands it to the focused window, not to a
    keyboard subscription, and only a real key shows that it arrives."""

    async def setUp(self):
        # Enabled here rather than under [[test]], as in the planner window tests.
        omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate(
            "omni.kit.ui_test", True
        )
        self._ui_test = importlib.import_module("omni.kit.ui_test")
        self._applied: list[dict] = []
        self._dialog = CommandSettingsDialog(
            "marker", {"name": "start"}, self._applied.append
        )
        await self._ui_test.wait_n_updates(5)

    async def tearDown(self):
        if self._dialog.window is not None:
            self._dialog.window.visible = False

    async def test_enter_in_a_field_applies_what_was_typed(self):
        field = self._ui_test.find_all(
            "Command Settings - Marker//Frame/**/StringField[*]"
        )[0]

        await field.input("arrived")
        await self._ui_test.wait_n_updates(5)

        self.assertEqual(["arrived"], [config["name"] for config in self._applied])
        self.assertIsNone(self._dialog.window)

    async def test_enter_in_the_window_applies(self):
        window = self._ui_test.find("Command Settings - Marker")
        await window.focus()

        await self._ui_test.emulate_keyboard_press(carb.input.KeyboardInput.ENTER)
        await self._ui_test.wait_n_updates(5)

        self.assertEqual(["start"], [config["name"] for config in self._applied])
