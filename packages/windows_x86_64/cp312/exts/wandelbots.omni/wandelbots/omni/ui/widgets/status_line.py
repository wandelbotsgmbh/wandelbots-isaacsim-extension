"""A notification: an icon and a message, framed in the colour of their kind."""

from typing import Literal

import omni.ui as ui

from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.utils import get_icon
from wandelbots.omni.ui.wb_theme import (
    FONT_SIZE_SM,
    STATUS_BOX_CORNER_RADIUS,
    SPACING_LG,
    SPACING_MD,
    SPACING_SM,
    build_tooltip,
)

_ICON_SIZE = 18
#: Icon and colour of each kind of notification.
STATUS_LOOK = {
    "warning": ("warning_filled.svg", NOVAColor.WARNING_MAIN),
    "info": ("info_filled.svg", NOVAColor.INFO_LIGHT),
    "success": ("check_circle_filled.svg", NOVAColor.SUCCESS_MAIN),
    "error": ("error_filled.svg", NOVAColor.ERROR_MAIN),
}
StatusKind = Literal["warning", "info", "success", "error"]


def status_line(
    text: str,
    kind: StatusKind,
    *,
    inset: bool = True,
    tooltip: str = "",
    margin: int = SPACING_LG,
) -> ui.Label:
    """A box with an icon and *text*, both in the colour of *kind*, and a border in it.

    An inset box spans the width less *margin* on each side, by default a card's
    indent, and its text wraps; any other one stays on one line as wide as its text.
    *tooltip* shows on the text. Returns the text's label, so a status that changes
    within one kind is shown without building the box, and reloading its icon, anew.
    Raises ValueError for a *kind* that is not one of the four.
    """
    if kind not in STATUS_LOOK:
        raise ValueError(
            f"Unknown status kind {kind!r}, use one of {sorted(STATUS_LOOK)}"
        )
    icon, color = STATUS_LOOK[kind]
    with ui.HStack(height=0):
        if inset:
            ui.Spacer(width=margin)
        with ui.ZStack(width=ui.Fraction(1) if inset else 0, height=0):
            ui.Rectangle(
                style={
                    "background_color": NOVAColor.SURFACE_TRANSPARENT.color,
                    "border_color": color.color,
                    "border_width": 1,
                    "border_radius": STATUS_BOX_CORNER_RADIUS,
                }
            )
            with ui.VStack(height=0):
                ui.Spacer(height=SPACING_SM)
                with ui.HStack(height=0, spacing=SPACING_MD):
                    ui.Spacer(width=0)
                    with ui.VStack(width=_ICON_SIZE):
                        ui.Spacer()
                        ui.Image(
                            get_icon(icon),
                            width=_ICON_SIZE,
                            height=_ICON_SIZE,
                            style={"color": color.color},
                        )
                        ui.Spacer()
                    label = ui.Label(
                        text,
                        word_wrap=inset,
                        width=ui.Fraction(1) if inset else 0,
                        style={"font_size": FONT_SIZE_SM, "color": color.color},
                    )
                    if tooltip:
                        label.set_tooltip_fn(lambda: build_tooltip(tooltip))
                    ui.Spacer(width=0)
                ui.Spacer(height=SPACING_SM)
        if inset:
            ui.Spacer(width=margin)
    return label
