"""Our menu entries in Kit's Quick Search window, which opens on Tab."""

from __future__ import annotations

from collections.abc import Callable

import carb
from omni.kit.mainwindow import get_main_window
from omni.kit.window.quicksearch import QuickSearchRegistry

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.quick_access.delegate import QuickAccessDelegate
from wandelbots.omni.ui.quick_access.entries import (
    QuickAccessEntry,
    collect_context_menu_entries,
    collect_menu_bar_entries,
)
from wandelbots.omni.ui.quick_access.model import QuickAccessIndex, QuickAccessModel

PROVIDER_NAME = "Commands"
# Kit sorts providers by priority, lowest first; its own default is 100.
PROVIDER_PRIORITY = 0
# Replaces Kit's blue highlight of the row under the mouse or the arrow keys,
# for this section only.
HIGHLIGHT_COLOR = NOVAColor.PRIMARY_SELECTED.color
PROVIDER_STYLE = {
    "TreeView": {"background_selected_color": HIGHLIGHT_COLOR},
    "TreeView:selected": {"background_color": HIGHLIGHT_COLOR},
}


def collect_entries() -> list[QuickAccessEntry]:
    entries: list[QuickAccessEntry] = []
    main_window = get_main_window()
    if main_window is not None:
        entries.extend(collect_menu_bar_entries(main_window.get_main_menu_bar()))
    entries.extend(collect_context_menu_entries())
    return entries


class QuickAccess:
    """Registers the search provider for as long as the extension runs."""

    def __init__(
        self,
        collect: Callable[[], list[QuickAccessEntry]] = collect_entries,
        provider_name: str = PROVIDER_NAME,
    ):
        self._index = QuickAccessIndex(collect)
        index = self._index
        self._provider = QuickSearchRegistry().register_quick_search_model(
            provider_name,
            lambda: QuickAccessModel(index),
            QuickAccessDelegate,
            accept_fn=self.accept,
            priority=PROVIDER_PRIORITY,
            flat_search=True,
            style=PROVIDER_STYLE,
        )
        if self._provider is None:
            carb.log_warn(f"Quick search provider '{provider_name}' already exists")

    def destroy(self) -> None:
        self._provider = None

    def accept(self) -> bool:
        """Kit calls this each time the window opens, so the index is rebuilt here.

        Menu items are captured as bound methods that stop working when the
        menu bar is rebuilt, so an index from an earlier open can be stale.
        """
        self._index.refresh()
        return True
