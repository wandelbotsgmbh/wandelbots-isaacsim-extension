"""The quick-search provider: menu entries ranked against the typed query."""

from __future__ import annotations

from collections.abc import Callable

import omni.ui as ui

from wandelbots.omni.constants import EXTENSION_WINDOW_MENU_ROOT
from wandelbots.omni.ui.quick_access.entries import QuickAccessEntry
from wandelbots.omni.ui.quick_access.search import SearchText, normalize, score


class QuickAccessItem(ui.AbstractItem):
    def __init__(self, entry: QuickAccessEntry):
        super().__init__()
        self.name = entry.name
        self.entry = entry
        self.name_model = ui.SimpleStringModel(entry.name)
        self.description_model = ui.SimpleStringModel(entry.path_text)
        self.icon_model = ui.SimpleStringModel("")
        self.tooltip_model = ui.SimpleStringModel(entry.path_text)
        self.search_text = SearchText.build(entry.name, entry.path_text)
        # Our own menu, and our entries in the Create and Add context menus.
        self.is_wandelbots_entry = EXTENSION_WINDOW_MENU_ROOT in entry.path


class QuickAccessIndex:
    """The entries on offer.

    Rebuilt right before the window opens, so the menus are read in the
    state the user sees them in.
    """

    def __init__(self, collect: Callable[[], list[QuickAccessEntry]]):
        self._collect = collect
        self.version = 0
        self.items: list[QuickAccessItem] = []

    def refresh(self) -> None:
        self.items = []
        seen: set[str] = set()
        for entry in self._collect():
            if entry.path_text in seen:
                continue
            seen.add(entry.path_text)
            self.items.append(QuickAccessItem(entry))
        self.version += 1


class QuickAccessModel(ui.AbstractItemModel):
    """Empty until the user types; then the matching entries, best first.

    Kit's Quick Search window creates one instance per view it needs, so
    the entries live in the shared index and the model only ranks them.
    """

    def __init__(self, index: QuickAccessIndex):
        super().__init__()
        self._index = index
        self._query = ""
        self._ranked: list[QuickAccessItem] | None = None
        self._ranked_version = -1

    def get_item_children(self, item: QuickAccessItem | None) -> list[QuickAccessItem]:
        if not self._query or item is not None:
            return []
        return self._ranked_items()

    def filter_by_text(self, text: str) -> None:
        query = normalize(text)
        if query == self._query:
            return
        self._query = query
        self._ranked = None
        self._item_changed(None)

    def _ranked_items(self) -> list[QuickAccessItem]:
        if self._ranked is None or self._ranked_version != self._index.version:
            self._ranked = rank(self._index.items, self._query)
            self._ranked_version = self._index.version
        return self._ranked

    def get_item_value_model_count(self, item: QuickAccessItem | None) -> int:
        return 4

    def get_item_value_model(
        self, item: QuickAccessItem | None, column_id: int
    ) -> ui.SimpleStringModel | None:
        if item is None:
            return None
        return (
            item.name_model,
            item.description_model,
            item.icon_model,
            item.tooltip_model,
        )[column_id]

    def execute(self, item: QuickAccessItem | None) -> None:
        if item is not None:
            item.entry.run()

    def complete(self, current_value: str, item: QuickAccessItem | None) -> str:
        return item.name if item is not None else current_value


def rank(items: list[QuickAccessItem], query: str) -> list[QuickAccessItem]:
    scored = [(score(item.search_text, query), item) for item in items]
    matching = [(item_score, item) for item_score, item in scored if item_score > 0]
    matching.sort(key=lambda pair: (-pair[0], len(pair[1].name), pair[1].name.lower()))
    return [item for _, item in matching]
