"""The notification box the Dataset Exchange and the Command Routine Planner show."""

import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.widgets.status_line import STATUS_LOOK, status_line

from .widget_tree import find_label, label_texts

_KINDS = ("warning", "info", "success", "error")


class TestStatusLine(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._window = ui.Window("TestStatusLine", width=400, height=300)

    async def tearDown(self):
        self._window.destroy()

    async def _settle(self, updates: int = 1) -> None:
        for _ in range(updates):
            await omni.kit.app.get_app().next_update_async()

    async def test_every_kind_builds_inset_and_on_one_line(self):
        with self._window.frame:
            with ui.VStack():
                for kind in _KINDS:
                    status_line(f"{kind} wraps", kind)
                    status_line(f"{kind} on one line", kind, inset=False, tooltip=kind)
        await self._settle()

        texts = label_texts(self._window.frame)
        self.assertIn("warning wraps", texts)
        self.assertIn("error on one line", texts)

    async def test_each_kind_has_its_own_colour(self):
        self.assertEqual(
            {
                "warning": NOVAColor.WARNING_MAIN,
                "info": NOVAColor.INFO_LIGHT,
                "success": NOVAColor.SUCCESS_MAIN,
                "error": NOVAColor.ERROR_MAIN,
            },
            {kind: STATUS_LOOK[kind][1] for kind in _KINDS},
        )

    async def test_the_returned_label_shows_a_changed_status(self):
        with self._window.frame:
            label = status_line("Planning", "info")

        label.text = "Planned"
        await self._settle()

        self.assertEqual("Planned", find_label(self._window.frame, "Planned").text)

    async def test_only_an_inset_box_wraps_its_text(self):
        with self._window.frame:
            with ui.VStack():
                inset_label = status_line("inset", "info")
                plain_label = status_line("plain", "info", inset=False)

        self.assertTrue(inset_label.word_wrap)
        self.assertFalse(plain_label.word_wrap)

    async def test_the_tooltip_is_set_only_when_given(self):
        with self._window.frame:
            with ui.VStack():
                with_tooltip = status_line("a", "info", tooltip="Why")
                without_tooltip = status_line("b", "info")

        self.assertTrue(with_tooltip.has_tooltip_fn())
        self.assertFalse(without_tooltip.has_tooltip_fn())

    async def test_a_long_message_wraps_inside_the_window(self):
        message = (
            "Execution failed: Motion group '0@kuka-kr120-r2700' is busy: trajectory "
            "'75c8fa2f-ced0-490a-8912-3ab81bafadbe' is being executed."
        )
        with self._window.frame:
            with ui.VStack(height=0):
                status_line(message, "warning", margin=4)
        await self._settle(3)

        label = find_label(self._window.frame, message)
        self.assertLessEqual(label.computed_width, self._window.frame.computed_width)
        # More than one line of the small font.
        self.assertGreater(label.computed_height, 20)

    async def test_an_unknown_kind_is_refused_naming_the_valid_ones(self):
        with self._window.frame:
            with self.assertRaises(ValueError) as refused:
                status_line("text", "alarm")  # type: ignore[arg-type]
        for kind in _KINDS:
            self.assertIn(kind, str(refused.exception))
