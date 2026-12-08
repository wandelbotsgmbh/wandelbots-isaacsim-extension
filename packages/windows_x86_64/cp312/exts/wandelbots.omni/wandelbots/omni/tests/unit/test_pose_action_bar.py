"""Tests for the action bar under the pose list."""

import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.widgets.pose_action_bar import (
    PoseActionBar,
)


def _find_button(widget: ui.Widget, text: str) -> ui.Button | None:
    if isinstance(widget, ui.Button) and widget.text == text:
        return widget
    for child in ui.Inspector.get_children(widget):
        found = _find_button(child, text)
        if found is not None:
            return found
    return None


class TestPoseActionBar(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._window = ui.Window("TestPoseActionBar", width=360, height=80)
        self._clicks: list[str] = []

    async def tearDown(self):
        self._window.destroy()
        self._window = None

    def _click(self, text: str) -> None:
        """Fire the button's handler as a click does; a disabled button gets none."""
        button = _find_button(self._window.frame, text)
        self.assertIsNotNone(button)
        if button.enabled:
            button.call_clicked_fn()

    async def _build(self, on_bake=None) -> PoseActionBar:
        bar = PoseActionBar(
            on_add=lambda: self._clicks.append("add"),
            on_edit=lambda: self._clicks.append("edit"),
            on_move_to=lambda: self._clicks.append("move"),
            on_bake=on_bake,
        )
        with self._window.frame:
            with ui.VStack(height=0):
                bar.build()
        # Widgets are laid out on the next app update; a build error surfaces here.
        await omni.kit.app.get_app().next_update_async()
        return bar

    async def test_the_selection_actions_start_disabled(self):
        bar = await self._build()
        self.assertFalse(bar.edit_enabled)
        self.assertFalse(bar.move_to_enabled)

    async def test_update_enables_each_action_on_its_own(self):
        bar = await self._build()
        bar.update(can_edit=True, can_move_to=False)
        self.assertTrue(bar.edit_enabled)
        self.assertFalse(bar.move_to_enabled)

        bar.update(can_edit=False, can_move_to=True)
        self.assertFalse(bar.edit_enabled)
        self.assertTrue(bar.move_to_enabled)

    async def test_update_before_build_is_harmless(self):
        bar = PoseActionBar(
            on_add=lambda: None,
            on_edit=lambda: None,
            on_move_to=lambda: None,
        )
        bar.update(can_edit=True, can_move_to=True)
        self.assertFalse(bar.edit_enabled)
        self.assertFalse(bar.move_to_enabled)

    async def test_each_button_calls_its_own_handler(self):
        bar = await self._build(on_bake=lambda: self._clicks.append("bake"))
        bar.update(can_edit=True, can_move_to=True, can_bake=True)

        for text in ("Add Command", "Edit", "Bake Path", "Move to"):
            self._click(text)

        self.assertEqual(["add", "edit", "bake", "move"], self._clicks)

    async def test_a_disabled_button_does_not_fire(self):
        bar = await self._build()
        bar.update(can_edit=False, can_move_to=False)

        self._click("Edit")
        self._click("Move to")

        self.assertEqual([], self._clicks)

    async def test_bake_starts_disabled_and_follows_update(self):
        bar = await self._build(on_bake=lambda: self._clicks.append("bake"))
        self.assertFalse(bar.bake_enabled)

        bar.update(can_edit=False, can_move_to=False, can_bake=True)
        self.assertTrue(bar.bake_enabled)

        bar.update(can_edit=False, can_move_to=False)
        self.assertFalse(bar.bake_enabled)

    async def test_without_a_bake_handler_the_bar_has_no_bake_button(self):
        bar = await self._build()

        bar.update(can_edit=True, can_move_to=True, can_bake=True)

        self.assertFalse(bar.bake_enabled)
        self.assertIsNone(_find_button(self._window.frame, "Bake Path"))
