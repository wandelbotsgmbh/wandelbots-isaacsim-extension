"""Rows of the Commands section in Kit's Quick Search window."""

from __future__ import annotations

import omni.ui as ui
from omni.kit.window.quicksearch import QuickSearchDelegate
from omni.kit.window.quicksearch.quicksearch_delegate import ITEM_SIZE

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.quick_access.model import QuickAccessItem
from wandelbots.omni.ui.wb_theme import TOOLTIP_RESET, build_tooltip

ICON_SIZE = ITEM_SIZE - 10
ROW_PADDING = 4


class QuickAccessDelegate(QuickSearchDelegate):
    """Kit's row, with the path wrapped instead of cut off.

    The window is a fixed 350 px wide, so a long path would otherwise end in
    the middle of a word. Titles are brighter than Kit's grey so they stand
    out from the path below them; entries of this extension are purple.
    """

    def build_item_widget(
        self,
        model: ui.AbstractItemModel,
        item: QuickAccessItem,
        column_id: int,
        level: int,
        expanded: bool,
    ) -> None:
        title_color = (
            NOVAColor.PRIMARY_LIGHT
            if item.is_wandelbots_entry
            else NOVAColor.TEXT_PRIMARY
        )
        path_text = item.entry.path_text
        with ui.HStack(
            height=0,
            tooltip_fn=lambda: build_tooltip(path_text),
            style=TOOLTIP_RESET,
        ):
            ui.Spacer(width=5)
            with ui.VStack(width=0):
                ui.Spacer()
                ui.ImageWithProvider(
                    f"{self._get_item_icon_path(model, item)}",
                    width=ICON_SIZE,
                    height=ICON_SIZE,
                    style_type_name_override="TreeView.Section.Icon",
                    name="Icon",
                )
                ui.Spacer()
            ui.Spacer(width=5)
            with ui.VStack(height=0, spacing=2):
                ui.Spacer(height=ROW_PADDING)
                ui.Label(
                    item.name,
                    style_type_name_override="TreeView.Item",
                    name="Title",
                    style={"color": title_color.color},
                    elided_text=True,
                )
                ui.Label(
                    path_text,
                    word_wrap=True,
                    height=0,
                    style_type_name_override="TreeView.Item",
                    name="Description",
                )
                ui.Spacer(height=ROW_PADDING)
