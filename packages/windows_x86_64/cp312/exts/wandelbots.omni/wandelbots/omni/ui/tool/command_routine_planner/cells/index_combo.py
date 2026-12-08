"""A combo box in a table cell that reports the picked index."""

from __future__ import annotations

from typing import Callable

import omni.ui as ui

from wandelbots.omni.ui.tool.command_routine_planner.planner_style import (
    COMBO_STYLE,
    CONTROL_HEIGHT,
)


def build_index_combo(
    index: int,
    labels: list[str],
    on_index: Callable[[int], None] | None,
    widgets_out: list,
    subs_out: list,
) -> None:
    """The cell's owner keeps the combo and its subscription alive through
    *widgets_out* and *subs_out*; the table rebuilds its rows often."""
    combo = ui.ComboBox(index, *labels, height=CONTROL_HEIGHT, style=COMBO_STYLE)
    widgets_out.append(combo)
    if on_index is None:
        return
    subs_out.append(
        combo.model.subscribe_item_changed_fn(
            lambda model, _item: on_index(
                model.get_item_value_model().get_value_as_int()
            )
        )
    )
