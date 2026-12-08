"""The placement settings of the planner's rendering section tell the planner each
edit, so the drawn curve follows it, and keep quiet while a routine is loaded."""

from __future__ import annotations

import omni.kit.app
import omni.kit.test
import omni.ui as ui
import omni.usd
from pxr import UsdGeom

from wandelbots.omni.ui.tool.command_routine_planner.widgets.rendering_settings_section import (
    RenderingSettingsSection,
)


def _widgets(widget: ui.Widget):
    yield widget
    for child in ui.Inspector.get_children(widget):
        yield from _widgets(child)


def _only_change(changes: list[tuple[str, object]]) -> tuple[str, list[float]]:
    assert len(changes) == 1, changes
    return changes[0]


class TestPlacementSettings(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        # The fields show the stage unit; these tests read them in metres.
        await omni.usd.get_context().new_stage_async()
        UsdGeom.SetStageMetersPerUnit(omni.usd.get_context().get_stage(), 1.0)
        self.changes: list[tuple[str, object]] = []
        self.section = RenderingSettingsSection(
            on_setting_changed=lambda key, value: self.changes.append((key, value))
        )
        self.window = ui.Window("TestPlacementSettings", width=600, height=400)
        with self.window.frame:
            self.section.build()
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self):
        self.window.destroy()
        await omni.usd.get_context().new_stage_async()

    def _drags(self) -> list[ui.FloatDrag]:
        """The offset X/Y/Z fields, then the rotation X/Y/Z fields."""
        return [w for w in _widgets(self.window.frame) if isinstance(w, ui.FloatDrag)]

    def _assert_announced(self, expected: list[float]) -> None:
        key, values = _only_change(self.changes)
        self.assertEqual("mounting", key)
        self.assertEqual(len(expected), len(values))
        for want, got in zip(expected, values):
            self.assertAlmostEqual(want, got, places=6)

    async def test_an_offset_edit_is_announced_in_millimetres(self):
        self._drags()[0].model.set_value(0.25)

        self._assert_announced([250.0, 0.0, 0.0])

    async def test_the_offset_is_shown_in_the_unit_of_the_stage(self):
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)
        self.section.set_mounting_offset([100.0, 0.0, 0.0])

        # 100 mm on a centimetre stage.
        self.assertAlmostEqual(10.0, self._drags()[0].model.get_value_as_float())
        self._drags()[0].model.set_value(25.0)
        self._assert_announced([250.0, 0.0, 0.0])

    async def test_a_rotation_edit_is_announced(self):
        self._drags()[5].model.set_value(90.0)

        self._assert_announced([0.0, 0.0, 90.0])

    async def test_loading_a_routine_announces_nothing(self):
        self.section.set_mounting_offset([100.0, 0.0, 0.0])
        self.section.set_mounting_rotation([0.0, 45.0, 0.0])

        self.assertEqual([], self.changes)
        self.assertAlmostEqual(0.1, self._drags()[0].model.get_value_as_float())
