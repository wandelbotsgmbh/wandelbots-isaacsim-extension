import omni.kit.app
import omni.kit.menu.utils
import omni.kit.test
from omni.kit.menu.utils import MenuItemDescription, MenuLayout, get_action_path

from wandelbots.omni.ui.menu_layout import (
    GESSBOT_CONTROL_LABEL,
    GESSBOT_EXTENSION,
    HELP_LABEL,
    MENU_GROUPS,
    MENU_ROOT,
    MOBILE_ROBOTS_HEADER,
    build_menu_layout,
    menu_order,
)
from wandelbots.omni.utils.base import get_extension_version

GESSBOT_MENU_ROOT = "Tools"
GESSBOT_MENU_GROUP = "Wandelbots NOVA"
TEST_MENU_ROOT = "Menu Layout Test"


def _sorted_items(menus: dict, root: str, submenu: str | None = None) -> list:
    items = menus.get(get_action_path(root, submenu), {}).get("items", [])
    return sorted(items, key=lambda item: item.user["prebuilt_order"])


def _layout_headers(layout: list) -> list:
    return [
        item.name for item in layout[0].items if isinstance(item, MenuLayout.Seperator)
    ]


class TestMenuGroups(omni.kit.test.AsyncTestCase):
    async def test_groups_keep_the_agreed_order(self):
        self.assertEqual(
            [
                None,
                "Setup",
                "Teaching & Motion",
                "Analysis",
                "Import/Export",
                MOBILE_ROBOTS_HEADER,
                "",
            ],
            [header for header, _ in MENU_GROUPS],
        )
        self.assertEqual(["Preferences", HELP_LABEL], menu_order()[-2:])

    async def test_mobile_robots_needs_the_gessbot_extension(self):
        self.assertNotIn(MOBILE_ROBOTS_HEADER, _layout_headers(build_menu_layout()))
        self.assertNotIn(GESSBOT_CONTROL_LABEL, menu_order())
        with_gessbot = build_menu_layout({GESSBOT_EXTENSION})
        self.assertIn(MOBILE_ROBOTS_HEADER, _layout_headers(with_gessbot))
        self.assertIn(GESSBOT_CONTROL_LABEL, menu_order({GESSBOT_EXTENSION}))


class TestWandelbotsMenu(omni.kit.test.AsyncTestCase):
    async def test_items_follow_the_layout(self):
        # wandelbots.gbnavigator is not loaded in the test run.
        items = _sorted_items(omni.kit.menu.utils.get_merged_menus(), MENU_ROOT)
        self.assertEqual(menu_order(), [item.name for item in items if item.name])
        headers = [item.header for item in items if not item.name]
        self.assertNotIn(MOBILE_ROBOTS_HEADER, headers)

    async def test_help_ends_with_the_disabled_version(self):
        menus = omni.kit.menu.utils.get_merged_menus()
        help_items = _sorted_items(menus, MENU_ROOT, HELP_LABEL)
        version_item = help_items[-1]
        manager = omni.kit.app.get_app().get_extension_manager()
        extension_id = manager.get_enabled_extension_id("wandelbots.omni")
        self.assertEqual(
            f"Version {get_extension_version(extension_id)}", version_item.name
        )
        self.assertFalse(version_item.enabled)


class TestGessbotControlMove(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        # Stands in for wandelbots.gbnavigator, which registers its window here.
        self._gessbot_items = omni.kit.menu.utils.add_menu_items(
            [
                MenuItemDescription(
                    name=GESSBOT_MENU_GROUP,
                    sub_menu=[
                        MenuItemDescription(
                            name=GESSBOT_CONTROL_LABEL, onclick_fn=lambda: None
                        )
                    ],
                )
            ],
            GESSBOT_MENU_ROOT,
        )
        self._placeholder = omni.kit.menu.utils.add_menu_items(
            [MenuItemDescription(name="placeholder", show_fn=lambda: False)],
            TEST_MENU_ROOT,
        )

    async def tearDown(self):
        omni.kit.menu.utils.remove_menu_items(self._gessbot_items, GESSBOT_MENU_ROOT)
        omni.kit.menu.utils.remove_menu_items(self._placeholder, TEST_MENU_ROOT)

    async def test_layout_moves_it_out_of_the_tools_menu(self):
        # A separate menu, so the extension's own layout does not apply twice.
        menus = omni.kit.menu.utils.get_merged_menus()
        layout = MenuLayout()
        layout.add_layout(build_menu_layout({GESSBOT_EXTENSION}, TEST_MENU_ROOT))
        layout.menus_created()
        layout.apply_layout(menus)
        moved = [item.name for item in _sorted_items(menus, TEST_MENU_ROOT)]
        self.assertIn(GESSBOT_CONTROL_LABEL, moved)
        left_in_tools = _sorted_items(menus, GESSBOT_MENU_ROOT, GESSBOT_MENU_GROUP)
        self.assertEqual([], [item.name for item in left_in_tools])
