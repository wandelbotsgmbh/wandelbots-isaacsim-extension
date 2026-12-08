"""Segmented tab bar: a row of equally sized buttons with exactly one active.

Built from real buttons, because transparent click catchers do not reliably
receive click and hover events in this Kit build (see icon_button.py).
"""

from typing import Callable, Optional, Sequence

import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.utils import get_icon
from wandelbots.omni.ui.wb_theme import CORNER_RADIUS, SPACING_MD

_TAB_ACTIVE = {
    "Button": {
        "background_color": NOVAColor.SURFACE_OVERLAY.color,
        "border_radius": CORNER_RADIUS,
        "padding": 6,
        "margin": 0,
        # Icon left of the label rather than above it.
        "stack_direction": ui.Direction.LEFT_TO_RIGHT,
    },
    "Button.Label": {"color": NOVAColor.TEXT_PRIMARY_CONTRAST.color},
}
_TAB_INACTIVE = {
    "Button": {
        "background_color": NOVAColor.SURFACE_TRANSPARENT.color,
        # Outline so the unselected tab still reads as a clickable segment.
        "border_color": NOVAColor.DIVIDER.color,
        "border_width": 1,
        "border_radius": CORNER_RADIUS,
        "padding": 6,
        "margin": 0,
        # Icon left of the label rather than above it.
        "stack_direction": ui.Direction.LEFT_TO_RIGHT,
    },
    "Button:hovered": {
        "background_color": NOVAColor.SURFACE_OVERLAY_HOVER.color,
    },
    "Button.Label": {"color": NOVAColor.TEXT_SECONDARY.color},
}
# Buttons sized to their labels sit apart on their own, so the inactive one needs
# no outline to read as a separate choice.
_TAB_INACTIVE_PLAIN = {
    **_TAB_INACTIVE,
    "Button": {**_TAB_INACTIVE["Button"], "border_width": 0},
}
_ICON_SIZE = 16


class SegmentedTabBar:
    def __init__(
        self,
        labels: Sequence[str],
        on_changed_fn: Callable[[int], None] | None = None,
        selected: int = 0,
        height: int = 28,
        icons: Optional[Sequence[str]] = None,
        fill: bool = True,
    ):
        """*fill* stretches the tabs across the row; off, each hugs its label."""
        self._on_changed_fn = on_changed_fn
        self._selected = selected
        self._inactive_style = _TAB_INACTIVE if fill else _TAB_INACTIVE_PLAIN
        self._buttons: list[ui.Button] = []
        with ui.HStack(height=height, spacing=4 if fill else SPACING_MD):
            for index, label in enumerate(labels):
                icon = icons[index] if icons else None
                button = ui.Button(
                    label,
                    width=ui.Fraction(1) if fill else 0,
                    image_url=get_icon(icon) if icon else "",
                    image_width=_ICON_SIZE if icon else 0,
                    image_height=_ICON_SIZE if icon else 0,
                    clicked_fn=lambda i=index: self.select(i),
                )
                self._buttons.append(button)
            if not fill:
                ui.Spacer()
        self._apply_styles()

    @property
    def selected(self) -> int:
        return self._selected

    def select(self, index: int) -> None:
        if index == self._selected or not 0 <= index < len(self._buttons):
            return
        self._selected = index
        self._apply_styles()
        if self._on_changed_fn:
            self._on_changed_fn(index)

    def _apply_styles(self) -> None:
        for index, button in enumerate(self._buttons):
            button.set_style(
                _TAB_ACTIVE if index == self._selected else self._inactive_style
            )
