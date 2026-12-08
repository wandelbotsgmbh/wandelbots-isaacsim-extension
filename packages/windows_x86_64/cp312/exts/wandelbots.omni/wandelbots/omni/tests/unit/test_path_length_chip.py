"""The length of the tool's planned path on a chip in the Commands header."""

from __future__ import annotations

import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.widgets.path_length_chip import (
    PathLengthChip,
    path_length_text,
)


def _shown(widget: ui.Widget) -> list[str]:
    found = []
    if isinstance(widget, ui.Label):
        found.append(widget.text)
    if isinstance(widget, ui.Image):
        found.append(widget.source_url.rsplit("/", 1)[-1])
    for child in ui.Inspector.get_children(widget):
        found.extend(_shown(child))
    return found


def _first_label(widget: ui.Widget) -> ui.Label | None:
    if isinstance(widget, ui.Label):
        return widget
    for child in ui.Inspector.get_children(widget):
        found = _first_label(child)
        if found is not None:
            return found
    return None


class TestPathLengthChip(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._chip = PathLengthChip()
        self._window = ui.Window("TestPathLengthChip", width=300, height=80)
        with self._window.frame:
            with ui.HStack():
                self._chip.build()

    async def tearDown(self):
        self._window.destroy()

    async def _settled(self) -> list[str]:
        for _ in range(2):
            await omni.kit.app.get_app().next_update_async()
        return _shown(self._window.frame)

    async def test_the_chip_is_empty_before_a_plan(self):
        self.assertEqual([], await self._settled())

    async def test_a_plan_shows_its_length_beside_the_path_icon(self):
        self._chip.show(2345.6)

        self.assertEqual(["path.svg", "2.35 m"], await self._settled())

    async def test_dropping_the_plan_empties_the_chip(self):
        self._chip.show(2345.6)
        await self._settled()

        self._chip.show(None)

        self.assertEqual([], await self._settled())

    async def test_short_paths_read_in_millimetres(self):
        self.assertEqual("640 mm", path_length_text(640.2))
        self.assertEqual("1.00 m", path_length_text(1000.0))

    async def test_showing_the_same_length_twice_does_not_rebuild(self):
        self._chip.show(2345.6)
        await self._settled()
        label = _first_label(self._window.frame)

        self._chip.show(2345.6)
        self._chip.show(2345.6 + 1e-9)
        await self._settled()

        self.assertEqual(label, _first_label(self._window.frame))
