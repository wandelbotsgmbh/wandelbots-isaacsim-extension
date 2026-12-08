import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.ui.widgets.override_row import (
    NO_ROBOT_DEFAULT_HINT,
    OverrideRow,
)

from .widget_tree import find_label


class TestOverrideRow(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._window = ui.Window("TestOverrideRow", width=400, height=200)
        self._changes: list[float | None] = []

    async def tearDown(self):
        self._window.destroy()
        self._window = None

    async def _build(
        self, value: float | None, default: float | None, integer: bool = False
    ) -> OverrideRow:
        row = OverrideRow(
            label="Velocity",
            tooltip="Limit of the joint",
            value=value,
            default=default,
            on_changed=self._changes.append,
            step=0.1,
            integer=integer,
        )
        with self._window.frame:
            with ui.VStack(height=0):
                row.build()
        await omni.kit.app.get_app().next_update_async()
        return row

    def _hint_visible_in_window(self) -> bool:
        return find_label(self._window.frame, NO_ROBOT_DEFAULT_HINT).visible

    async def test_without_value_or_default_the_row_shows_the_hint(self):
        row = await self._build(value=None, default=None)

        self.assertTrue(row.hint_visible)
        self.assertTrue(self._hint_visible_in_window())
        self.assertIsNone(row.value)

    async def test_with_a_default_the_field_shows_it_and_no_override_is_set(self):
        row = await self._build(value=None, default=2.5)

        self.assertFalse(row.hint_visible)
        self.assertFalse(self._hint_visible_in_window())
        self.assertFalse(row.enabled_model.get_value_as_bool())
        self.assertAlmostEqual(2.5, row.value_model.get_value_as_float())
        self.assertIsNone(row.value)

    async def test_an_existing_override_is_shown_ticked(self):
        row = await self._build(value=4.0, default=2.5)

        self.assertTrue(row.enabled_model.get_value_as_bool())
        self.assertAlmostEqual(4.0, row.value)

    async def test_ticking_the_box_sets_the_override_to_the_shown_default(self):
        row = await self._build(value=None, default=2.5)

        row.enabled_model.set_value(True)

        self.assertAlmostEqual(2.5, row.value)
        self.assertEqual([row.value], self._changes)

    async def test_editing_the_field_reports_the_new_override(self):
        row = await self._build(value=1.0, default=2.5)

        row.value_model.set_value(3.0)

        self.assertAlmostEqual(3.0, row.value)
        self.assertEqual(1, len(self._changes))
        self.assertAlmostEqual(3.0, self._changes[0])

    async def test_unticking_resets_to_the_default(self):
        row = await self._build(value=1.0, default=2.5)

        row.enabled_model.set_value(False)

        self.assertIsNone(row.value)
        self.assertEqual([None], self._changes)
        self.assertAlmostEqual(2.5, row.value_model.get_value_as_float())

    async def test_showing_the_default_again_is_not_an_edit(self):
        row = await self._build(value=1.0, default=2.5)

        row.enabled_model.set_value(False)
        self._changes.clear()
        row.set_default(3.5)

        self.assertEqual([], self._changes)
        self.assertAlmostEqual(3.5, row.value_model.get_value_as_float())

    async def test_a_default_that_arrives_later_replaces_the_hint(self):
        row = await self._build(value=None, default=None)

        row.set_default(1.5)

        self.assertFalse(row.hint_visible)
        self.assertFalse(self._hint_visible_in_window())

    async def test_an_integer_row_keeps_whole_numbers(self):
        row = await self._build(value=None, default=3, integer=True)

        row.enabled_model.set_value(True)

        self.assertEqual(3.0, row.value)
