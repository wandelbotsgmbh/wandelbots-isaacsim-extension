import omni.kit.app
import omni.kit.context_menu
import omni.kit.test
import omni.ui as ui
from omni.kit.window.quicksearch import QuickSearchDelegate, QuickSearchRegistry
from omni.kit.window.quicksearch.quicksearch_window import QuickSearchWindow

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.quick_access.delegate import QuickAccessDelegate
from wandelbots.omni.ui.quick_access.entries import (
    QuickAccessEntry,
    collect_context_menu_entries,
    collect_menu_bar_entries,
)
from wandelbots.omni.ui.quick_access.model import QuickAccessIndex, QuickAccessModel
from wandelbots.omni.ui.quick_access.quick_access import HIGHLIGHT_COLOR, QuickAccess
from wandelbots.omni.ui.quick_access.search import SearchText, normalize, score
from wandelbots.omni.ui.wb_theme import TOOLTIP_FONT_SIZE, build_tooltip

TEST_PROVIDER_NAME = "Quick Access Test"


def _entries(*path_texts: str) -> list[QuickAccessEntry]:
    return [
        QuickAccessEntry(tuple(path_text.split(" > ")), lambda: None)
        for path_text in path_texts
    ]


def _names(model: QuickAccessModel, item=None) -> list[str]:
    return [child.name for child in model.get_item_children(item)]


class TestQuickAccessSearch(omni.kit.test.AsyncTestCase):
    async def test_normalize_drops_case_and_punctuation(self):
        self.assertEqual("save as", normalize("Save As..."))

    async def test_name_match_beats_path_match(self):
        in_name = SearchText.build("Trajectory Planner", "Tools > Trajectory Planner")
        in_path = SearchText.build("Settings", "Tools > Trajectory Planner > Settings")
        self.assertGreater(score(in_name, "trajectory"), score(in_path, "trajectory"))

    async def test_initials_match_as_subsequence(self):
        text = SearchText.build("Connect to NOVA", "Wandelbots NOVA > Connect to NOVA")
        self.assertGreater(score(text, "ctn"), 0)

    async def test_no_match_scores_zero(self):
        text = SearchText.build("Save As", "File > Save As")
        self.assertEqual(0, score(text, "xyz"))


class TestQuickAccessModel(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._index = QuickAccessIndex(
            lambda: _entries(
                "File > Save As",
                "File > Open",
                "Tools > Wandelbots NOVA > Trajectory Planner",
                "Wandelbots NOVA > Connect to NOVA",
            )
        )
        self._index.refresh()
        self._model = QuickAccessModel(self._index)

    async def test_without_query_lists_nothing(self):
        self.assertEqual([], _names(self._model))
        self._model.filter_by_text("save")
        self._model.filter_by_text("")
        self.assertEqual([], _names(self._model))

    async def test_query_ranks_a_flat_list(self):
        self._model.filter_by_text("nova")
        self.assertEqual(["Connect to NOVA", "Trajectory Planner"], _names(self._model))
        first = self._model.get_item_children(None)[0]
        self.assertEqual([], self._model.get_item_children(first))

    async def test_refresh_reranks_the_current_query(self):
        entries = _entries("File > Save As")
        index = QuickAccessIndex(lambda: list(entries))
        index.refresh()
        model = QuickAccessModel(index)
        model.filter_by_text("save")
        self.assertEqual(["Save As"], _names(model))
        entries.append(QuickAccessEntry(("Edit", "Save Layout"), lambda: None))
        index.refresh()
        self.assertEqual(["Save As", "Save Layout"], _names(model))

    async def test_execute_runs_the_entry(self):
        calls = []
        index = QuickAccessIndex(
            lambda: [QuickAccessEntry(("File", "Save"), lambda: calls.append("save"))]
        )
        index.refresh()
        model = QuickAccessModel(index)
        model.filter_by_text("save")
        model.execute(model.get_item_children(None)[0])
        self.assertEqual(["save"], calls)

    async def test_complete_fills_in_the_name(self):
        self._model.filter_by_text("traj")
        item = self._model.get_item_children(None)[0]
        self.assertEqual("Trajectory Planner", self._model.complete("traj", item))
        self.assertEqual("traj", self._model.complete("traj", None))

    async def test_wandelbots_entries_are_marked(self):
        self._model.filter_by_text("a")
        marked = {
            item.name: item.is_wandelbots_entry
            for item in self._model.get_item_children(None)
        }
        self.assertTrue(marked["Trajectory Planner"])
        self.assertTrue(marked["Connect to NOVA"])
        self.assertFalse(marked["Save As"])


def _labels(widget: ui.Widget) -> list[ui.Label]:
    found = [widget] if isinstance(widget, ui.Label) else []
    for child in ui.Inspector.get_children(widget):
        found.extend(_labels(child))
    return found


class TestQuickAccessDelegate(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        index = QuickAccessIndex(
            lambda: _entries(
                "Wandelbots NOVA > Collider List",
                "Tools > Robotics > Asset Editors > Robot Self-Collision Detector",
            )
        )
        index.refresh()
        self._model = QuickAccessModel(index)
        self._model.filter_by_text("coll")
        self._window = ui.Window("TestQuickAccessDelegate", width=350, height=300)
        # Kit wraps the provider's delegate like this in its window. The rows
        # are built straight into the frame because ui.Inspector does not
        # list what a TreeView draws.
        delegate = QuickSearchDelegate(
            item_delegate=QuickAccessDelegate(flat=True), flat=True
        )
        with self._window.frame:
            with ui.VStack():
                for item in self._model.get_item_children(None):
                    delegate.build_widget(self._model, item, 0, 0, False)
        await omni.kit.app.get_app().next_update_async()
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self):
        self._window.destroy()
        self._window = None

    def _label(self, text: str) -> ui.Label:
        labels = [label for label in _labels(self._window.frame) if label.text == text]
        self.assertEqual(1, len(labels), text)
        return labels[0]

    async def test_titles_are_purple_for_nova_and_bright_for_the_rest(self):
        self.assertEqual(
            NOVAColor.PRIMARY_LIGHT.color,
            self._label("Collider List").style.get("color"),
        )
        self.assertEqual(
            NOVAColor.TEXT_PRIMARY.color,
            self._label("Robot Self-Collision Detector").style.get("color"),
        )

    async def test_long_paths_wrap(self):
        path = "Tools > Robotics > Asset Editors > Robot Self-Collision Detector"
        self.assertTrue(self._label(path).word_wrap)

    async def test_tooltip_follows_the_design_system(self):
        window = ui.Window("TestQuickAccessTooltip", width=300, height=100)
        try:
            with window.frame:
                build_tooltip("Wandelbots NOVA > Collider List")
            await omni.kit.app.get_app().next_update_async()
            (label,) = _labels(window.frame)
            self.assertEqual(TOOLTIP_FONT_SIZE, label.style["font_size"])
            self.assertEqual(NOVAColor.TEXT_SECONDARY.color, label.style["color"])
        finally:
            window.destroy()


class TestMenuBarEntries(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._clicks = []
        self._window = ui.Window(
            "TestMenuBarEntries", width=300, height=200, flags=ui.WINDOW_FLAGS_MENU_BAR
        )
        with self._window.menu_bar:
            with ui.Menu("File"):
                ui.MenuItem("Save As", triggered_fn=lambda: self._clicks.append("save"))
                ui.Separator()
                with ui.Menu("Recent"):
                    ui.MenuItem(
                        "scene.usd", triggered_fn=lambda: self._clicks.append("recent")
                    )
                ui.MenuItem(
                    "Disabled",
                    enabled=False,
                    triggered_fn=lambda: self._clicks.append("disabled"),
                )
                ui.MenuItem("No Trigger")
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self):
        self._window.destroy()
        self._window = None

    async def test_collects_enabled_items_with_a_trigger(self):
        entries = collect_menu_bar_entries(self._window.menu_bar)
        self.assertEqual(
            [("File", "Save As"), ("File", "Recent", "scene.usd")],
            [entry.path for entry in entries],
        )

    async def test_running_an_entry_triggers_the_menu_item(self):
        entries = {
            entry.path: entry
            for entry in collect_menu_bar_entries(self._window.menu_bar)
        }
        entries[("File", "Recent", "scene.usd")].run()
        self.assertEqual(["recent"], self._clicks)


class TestContextMenuEntries(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._payloads = []
        self._menu = omni.kit.context_menu.add_menu(
            {
                "name": {
                    TEST_PROVIDER_NAME: [
                        {"name": "Record Payload", "onclick_fn": self._payloads.append},
                        {"name": "Group/Item", "onclick_fn": self._payloads.append},
                        {
                            "name": "Hidden",
                            "show_fn": lambda payload: False,
                            "onclick_fn": self._payloads.append,
                        },
                    ]
                }
            },
            "CREATE",
        )

    async def tearDown(self):
        self._menu = None

    def _entries(self) -> dict:
        return {entry.path: entry for entry in collect_context_menu_entries()}

    async def test_registered_create_entries_are_collected(self):
        entries = self._entries()
        self.assertIn(("Create", TEST_PROVIDER_NAME, "Record Payload"), entries)
        self.assertIn(("Create", TEST_PROVIDER_NAME, "Hidden"), entries)

    async def test_inline_submenu_names_split_into_the_path(self):
        self.assertIn(("Create", TEST_PROVIDER_NAME, "Group", "Item"), self._entries())

    async def test_running_an_entry_passes_the_selection_payload(self):
        self._entries()[("Create", TEST_PROVIDER_NAME, "Record Payload")].run()
        self.assertEqual(1, len(self._payloads))
        self.assertIn("stage", self._payloads[0])
        self.assertIn("usd_context_name", self._payloads[0])

    async def test_an_entry_hidden_for_the_selection_does_not_run(self):
        self._entries()[("Create", TEST_PROVIDER_NAME, "Hidden")].run()
        self.assertEqual([], self._payloads)


class TestQuickAccessWindow(omni.kit.test.AsyncTestCase):
    async def setUp(self):
        self._entries = _entries("File > Save As", "File > Open")
        self._quick_access = QuickAccess(
            collect=lambda: list(self._entries),
            provider_name=TEST_PROVIDER_NAME,
        )

    async def tearDown(self):
        self._quick_access.destroy()
        self._quick_access = None

    def _provider(self):
        return QuickSearchRegistry().get_quick_search(TEST_PROVIDER_NAME)

    async def test_provider_shows_in_every_window_ahead_of_kit(self):
        provider = self._provider()
        self.assertTrue(provider.accept_fn())
        self.assertIsNone(provider.exclusive_fn)
        self.assertLess(provider.priority, 100)

    async def test_highlighted_row_uses_the_nova_purple(self):
        style = self._provider().style
        self.assertEqual(
            HIGHLIGHT_COLOR, style["TreeView"]["background_selected_color"]
        )
        self.assertEqual(
            HIGHLIGHT_COLOR, style["TreeView:selected"]["background_color"]
        )

    async def test_each_open_rebuilds_the_entries(self):
        provider = self._provider()
        model = provider.model_type()
        provider.accept_fn()
        model.filter_by_text("save")
        self.assertEqual(["Save As"], _names(model))
        self._entries.append(QuickAccessEntry(("Edit", "Save Layout"), lambda: None))
        provider.accept_fn()
        self.assertEqual(["Save As", "Save Layout"], _names(model))

    async def test_kit_window_opens_with_our_provider(self):
        window = QuickSearchWindow()
        # Kit makes the window a popup, and a popup closes by itself without
        # a focused app window; a plain window keeps it observable.
        window.flags = ui.WINDOW_FLAGS_NO_TITLE_BAR | ui.WINDOW_FLAGS_NO_RESIZE
        try:
            window.show()
            await omni.kit.app.get_app().next_update_async()
            self.assertTrue(window.visible)
            window.search_text("save")
            await omni.kit.app.get_app().next_update_async()
        finally:
            window.destroy()

    async def test_destroy_removes_the_provider(self):
        self._quick_access.destroy()
        self.assertIsNone(self._provider())
