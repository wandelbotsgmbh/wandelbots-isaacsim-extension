import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.ui.widgets.progress_status_bar import ProgressStatusBar

from .widget_tree import find_label

_LONG_ERROR = (
    "Planning failed: " + "no collision-free path between pose_01 and pose_02 " * 6
)


class TestProgressStatusBar(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._window = ui.Window("TestProgressStatusBar", width=240, height=120)

    async def tearDown(self):
        self._window.destroy()
        self._window = None

    async def _build(self, name: str = "") -> ProgressStatusBar:
        with self._window.frame:
            with ui.VStack(height=0):
                bar = ProgressStatusBar(name=name)
                bar.build()
        # Widgets are laid out on the next app update; a build error surfaces here.
        await omni.kit.app.get_app().next_update_async()
        return bar

    async def test_builds_hidden(self):
        bar = await self._build()
        self.assertFalse(bar.visible)
        self.assertFalse(bar.hint_visible)
        self.assertEqual(bar.hint_text, "")

    async def test_long_hint_is_shown_with_the_name_prefix(self):
        bar = await self._build(name="ur10e")
        bar.show(0.5)
        bar.set_hint(_LONG_ERROR)
        await omni.kit.app.get_app().next_update_async()

        self.assertTrue(bar.visible)
        self.assertTrue(bar.hint_visible)
        self.assertEqual(bar.hint_text, f"[ur10e] {_LONG_ERROR}")

    async def test_a_long_hint_wraps_instead_of_widening_the_window(self):
        bar = await self._build()
        bar.set_hint("Short")
        await omni.kit.app.get_app().next_update_async()
        one_line_height = find_label(self._window.frame, "Short").computed_height

        bar.set_hint(_LONG_ERROR)
        for _ in range(3):
            await omni.kit.app.get_app().next_update_async()

        label = find_label(self._window.frame, _LONG_ERROR)
        self.assertGreater(label.computed_height, 2 * one_line_height)
        self.assertLessEqual(label.computed_width, self._window.frame.computed_width)

    async def test_hide_clears_the_hint(self):
        bar = await self._build()
        bar.show()
        bar.set_hint(_LONG_ERROR)
        bar.hide()
        await omni.kit.app.get_app().next_update_async()

        self.assertFalse(bar.visible)
        self.assertFalse(bar.hint_visible)
        self.assertEqual(bar.hint_text, "")
