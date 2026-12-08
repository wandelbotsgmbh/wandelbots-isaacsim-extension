"""Helpers to find widgets in a built omni.ui tree."""

from collections.abc import Iterator

import omni.ui as ui


def walk_widgets(widget: ui.Widget) -> Iterator[ui.Widget]:
    yield widget
    for child in ui.Inspector.get_children(widget):
        yield from walk_widgets(child)


def find_label(root: ui.Widget, text: str) -> ui.Label:
    """The label under *root* showing *text*; raises LookupError when none does."""
    for widget in walk_widgets(root):
        if isinstance(widget, ui.Label) and widget.text == text:
            return widget
    raise LookupError(f"No label shows {text!r}")


def label_texts(root: ui.Widget) -> list[str]:
    return [
        widget.text for widget in walk_widgets(root) if isinstance(widget, ui.Label)
    ]
