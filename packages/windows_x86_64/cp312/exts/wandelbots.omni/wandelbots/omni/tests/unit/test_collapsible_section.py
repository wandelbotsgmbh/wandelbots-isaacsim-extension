import gc

import omni.kit.app
import omni.kit.test
import omni.ui as ui

from wandelbots.omni.tests.unit.widget_tree import find_label
from wandelbots.omni.ui.widgets.collapsible_section import CollapsibleSection


class TestCollapsibleSection(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._window = ui.Window("TestCollapsibleSection", width=400, height=300)

    async def tearDown(self):
        self._window.destroy()
        self._window = None

    async def _build(self, **kwargs) -> CollapsibleSection:
        with self._window.frame:
            section = CollapsibleSection(title="UR10e", **kwargs)
        # Widgets are laid out on the next app update; a build error surfaces here.
        await omni.kit.app.get_app().next_update_async()
        return section

    async def test_builds_with_subtitle(self):
        section = await self._build(subtitle="/World/Robots/ur10e_01")
        self.assertEqual("UR10e", section.title)
        self.assertTrue(section.collapsed)
        section.collapsed = False
        self.assertFalse(section.collapsed)

    async def test_builds_without_subtitle(self):
        section = await self._build()
        self.assertEqual("UR10e", section.title)
        self.assertTrue(section.collapsed)

    async def test_builds_with_title_icon(self):
        section = await self._build(title_icon="warning.svg")
        self.assertTrue(section.collapsed)

    async def test_a_section_nobody_keeps_still_toggles(self):
        # Most windows drop the section after building it; omni.ui keeps
        # drawing it, so a click on its title must still toggle it.
        collapsed_states: list[bool] = []
        await self._build(on_collapsed_changed=collapsed_states.append)
        gc.collect()
        title = find_label(self._window.frame, "UR10e")

        title.call_mouse_pressed_fn(0, 0, 0, 0)
        title.call_mouse_pressed_fn(0, 0, 0, 0)

        self.assertEqual([False, True], collapsed_states)


class TestCollapsibleSectionCard(omni.kit.test.AsyncTestCase):
    """The card look a window opts into with card_padding."""

    async def setUp(self):
        self._window = ui.Window("TestCollapsibleSectionCard", width=400, height=300)

    async def tearDown(self):
        self._window.destroy()
        self._window = None

    async def _build(self, **kwargs) -> CollapsibleSection:
        with self._window.frame:
            section = CollapsibleSection(
                title="Poses", card_padding=8, margin=0, **kwargs
            )
            with section.body:
                ui.Label("row")
        await omni.kit.app.get_app().next_update_async()
        return section

    async def test_a_card_builds_and_toggles(self):
        section = await self._build(collapsed=False)

        section.collapsed = True
        await omni.kit.app.get_app().next_update_async()

        self.assertTrue(section.collapsed)

    async def test_the_subtitle_of_a_card_can_change(self):
        section = await self._build(subtitle="Command lines: 1")

        section.subtitle = "Command lines: 2"

        self.assertEqual("Command lines: 2", section.subtitle)

    async def test_a_card_header_takes_leading_and_trailing_widgets(self):
        built = []
        section = await self._build(
            build_leading_fn=lambda _section: built.append("leading"),
            build_header_fn=lambda _section: built.append("trailing"),
            arrow_size=20,
        )

        self.assertEqual(["leading", "trailing"], built)
        self.assertEqual("Poses", section.title)
