"""A ComboBox whose first entry is a placeholder."""

from __future__ import annotations

from typing import Callable, Optional

import omni.ui as ui


def fill_placeholder_combo(
    frame: Optional[ui.Frame],
    placeholder: str,
    items: list[str],
    on_change: Callable[[int], None],
    *,
    selected: int = 0,
    style: Optional[dict] = None,
    height: int = 22,
) -> None:
    """(Re)build a ComboBox inside *frame* with *placeholder* at index 0.

    Index 0 being the placeholder is the whole rule: a real item is ``index + 1``,
    and an empty list still draws a row, so the layout does not jump while the
    items are still loading. The combo is disabled until there are real items.

    Built through ``set_build_fn`` so the combo comes back if omni.ui rebuilds
    the frame; a one-shot ``clear()`` would leave an empty row behind.
    """
    if frame is None:
        return

    def _build(items=items, selected=selected):
        combo = ui.ComboBox(selected, placeholder, *items, height=height, style=style)
        combo.enabled = bool(items)

        def _on_item_changed(model, _item, callback=on_change):
            callback(model.get_item_value_model().as_int)

        combo.model.add_item_changed_fn(_on_item_changed)

    frame.set_build_fn(_build)
    frame.rebuild()
