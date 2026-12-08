import omni.kit.actions.core
import omni.kit.app
import omni.kit.menu.utils
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.constants import EXTENSION_ID
from wandelbots.omni.ui.menu_layout import MENU_ROOT
from wandelbots.omni.ui.tool.tabbed_tool_window import (
    add_toggle_menu_item,
    paint_tool_window_ground,
    toggle_action_id,
)


class TestToolWindowGround(omni.kit.test.AsyncTestCase):
    async def test_the_ground_is_styled_through_the_root_frame_type(self):
        window = ui.Window("TestToolWindowGround", width=200, height=100)
        try:
            paint_tool_window_ground(window.frame)

            self.assertEqual("RootFrame", window.frame.style_type_name_override)
        finally:
            window.destroy()


class TestToggleAction(omni.kit.test.AsyncTestCase):
    async def test_the_menu_item_runs_the_action_under_the_published_id(self):
        calls: list[str] = []
        name = "Tabbed Window Test"
        subscriptions = add_toggle_menu_item(
            name, "toggle", lambda: calls.append("toggled"), lambda: False
        )
        action_id = toggle_action_id(name, "toggle")
        try:
            omni.kit.actions.core.execute_action(EXTENSION_ID, action_id)

            self.assertEqual(["toggled"], calls)
        finally:
            omni.kit.menu.utils.remove_menu_items(subscriptions, MENU_ROOT)
            omni.kit.actions.core.get_action_registry().deregister_action(
                EXTENSION_ID, action_id
            )

    async def test_the_id_differs_per_window_and_action(self):
        self.assertNotEqual(
            toggle_action_id("Poses", "toggle"), toggle_action_id("Routines", "toggle")
        )
        self.assertNotEqual(
            toggle_action_id("Poses", "toggle"), toggle_action_id("Poses", "focus")
        )
