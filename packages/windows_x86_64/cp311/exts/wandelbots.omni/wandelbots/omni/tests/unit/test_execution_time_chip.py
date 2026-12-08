"""The routine's expected execution time on a chip in the Commands header."""

from __future__ import annotations

import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.widgets.execution_time_chip import (
    ExecutionTimeChip,
    execution_time_text,
)


def _label_texts(widget: ui.Widget) -> list[str]:
    texts = [widget.text] if isinstance(widget, ui.Label) else []
    for child in ui.Inspector.get_children(widget):
        texts.extend(_label_texts(child))
    return texts


def _first_label(widget: ui.Widget) -> ui.Label | None:
    if isinstance(widget, ui.Label):
        return widget
    for child in ui.Inspector.get_children(widget):
        found = _first_label(child)
        if found is not None:
            return found
    return None


class TestExecutionTimeChip(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._chip = ExecutionTimeChip()
        self._window = ui.Window("TestExecutionTimeChip", width=300, height=80)
        with self._window.frame:
            with ui.HStack():
                self._chip.build()

    async def tearDown(self):
        self._window.destroy()

    async def _shown(self) -> list[str]:
        for _ in range(2):
            await omni.kit.app.get_app().next_update_async()
        return _label_texts(self._window.frame)

    async def test_the_chip_is_empty_before_a_plan(self):
        self.assertEqual([], await self._shown())

    async def test_a_plan_shows_its_time(self):
        self._chip.show(3.216)

        self.assertEqual(["3.22 sec"], await self._shown())

    async def test_dropping_the_plan_empties_the_chip(self):
        self._chip.show(3.216)
        await self._shown()

        self._chip.show(None)

        self.assertEqual([], await self._shown())

    async def test_waits_for_io_are_named_not_counted(self):
        self.assertEqual("1.50 sec + I/O waits", execution_time_text(1.5, True))
        self.assertEqual("1.50 sec", execution_time_text(1.5, False))

    async def test_a_signal_wait_changes_the_label(self):
        self._chip.show(1.5)
        self.assertEqual(["1.50 sec"], await self._shown())

        self._chip.show(1.5, True)

        self.assertEqual(["1.50 sec + I/O waits"], await self._shown())

    async def test_showing_the_same_values_twice_does_not_rebuild(self):
        self._chip.show(1.5, True)
        await self._shown()
        label = _first_label(self._window.frame)

        self._chip.show(1.5, True)
        self._chip.show(1.5 + 1e-9, True)
        await self._shown()

        self.assertEqual(label, _first_label(self._window.frame))
